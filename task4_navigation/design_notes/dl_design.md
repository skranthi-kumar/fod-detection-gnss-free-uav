# Deep-Learning Design: The Map-Fix Network (Task 4, the DL-engineer part) + Zoid Antenna Tie-in

Prepared 2026-11-21. This is analysis to support the candidate's decisions, not submission text. It expands round 1 D5 / round 4 §3.5 from a list of component names into a full design.

**Tags:**
- **[S:x]** sourced (§8)
- **[P]** physics/math (`calcs/calcs_dl.py`)
- **[E]** engineering judgment
- **NV** = NOT VERIFIED

**Why this is the centrepiece:** map-fix availability is the system's single point of failure, and a *confidently wrong* fix is its most dangerous failure (rounds 1 and 3). The DL job is therefore **not** "best accuracy on a benchmark". It is **an accurate fix with an honest covariance and a calibrated "this might be wrong" flag, within ≤2 s on an Orin NX.**

---

## 1. What the network must output (the contract with the estimator)

| Output | Consumer | Requirement (from earlier rounds) |
|---|---|---|
| z = (x, y, ψ) in the map frame | Hypothesis manager → ES-EKF | Median error ≤ **20 m** (σ_fix assumption, round 1) |
| Σ (3×3) | T1 χ² gate, NIS̄ band, PL₉₅ | 95 % ellipse coverage in **[93, 97] %**; mean NIS ≈ 3 (round 3) |
| p_wrong (probability of a gross error) | T2/T15 support, false-fix filter | AUROC high enough that ≤1 % of *accepted* fixes are false (round 5 stage 2) |
| ρ (ratio of the best to second-best location score) | T2 (≤0.7), T15 (≤0.5 distinctive) | Computed from retrieval/matching scores |
| Latency | OOSM buffer | p99 ≤ **2 s**; target about 0.25 s (§4) |

---

## 2. Training data without an Indian UAV dataset

### 2.1 Sources

| Source | What it gives | Limits | Tag |
|---|---|---|---|
| **Indian high-resolution orthophotos** (NRSC/Bhoonidhi, Cartosat class), **multiple dates per area** | Reference tiles and season variation in the real target domain | Procurement lead time and number of archive dates per tile are NV. Data finer than 1 m must stay with Indian entities and be stored in India | [S-summ:R68], [S:R67] |
| **Copernicus DEM (GLO-30)** | 2.5-D geometry for rendering parallax and shading | 30 m DSM; canopy and buildings in the surface | [S:R69] |
| **Real aerial datasets** (non-Indian): **VPAIR** (>300 m AGL, downward camera, urban/farmland/forest); **ALTO** (helicopter, about 150 km + 260 km trajectories, GPS-INS truth); **UAV-VisLoc** (160–2 500 m, 30 trajectories, RGB + IR) | Real camera physics at our altitude; pre-training and sanity validation | Domain gap: Europe, US, China, not Indian crops | [S:D1, D2, D3] |
| **Own truth flights** (round 5 stages 6–7) | The only real Indian UAV data | Small; **held out as the final test set** before any fine-tuning | [E] |

### 2.2 Render pipeline (synthetic drone views from ortho + DEM)

For each training sample [E]:
1. **Pose:** sample h ∈ [200, 500] m AGL, (x, y) inside the corridor, yaw ∈ [0, 360°), roll and pitch residual ∈ ±5°. This is the rectification error left after IMU de-tilting; it covers the 20–40° pre-tilt plus wind (sensor plan C20).
2. **Geometry:** drape the date-A ortho on the DEM (2.5-D mesh), then project with the *real* camera model: 60° HFOV, 1440×1080 px, measured lens distortion (IMX296 class [S:R18]). This produces relief parallax that a flat warp misses.
3. **Photometry:**
   - sun elevation and azimuth re-shading from DEM normals;
   - **haze** with the Koschmieder model I = J·t + A·(1 − t), t = e^(−β·d), with β covering clear to smoke-season visibility;
   - exposure, vignetting and sensor noise;
   - motion blur ≤0.6 px (sensor plan C6b/c);
   - JPEG artefacts;
   - cloud shadows.
4. **Label:** the exact pose, plus dense ground-truth correspondences to any reference tile (via geo-projection).

### 2.3 Cross-season pairs (the key to robustness)

- Query rendered from **date A**, reference tile from **date B** at the same place.
- Indian crop calendar: kharif (monsoon) vs rabi (winter) vs summer fallow, plus monsoon-flooded paddy [E].
- **Label-noise control:** each satellite date has its own georeference offset (the round 2 m problem). Before pairing, co-register dates per scene with GCPs or robust global alignment. The residual misregistration σ_label (a few m, NV) is fed to the loss as a known noise floor, so the covariance head isn't trained to be overconfident [E].
- **Season augmentation:** histogram and colour transfer between dates. Generative (diffusion) season translation is **only** used for retrieval training, **never** for covariance calibration, because it can invent structure [E].

### 2.4 Hard negatives (periodic farmland)

For every positive pair, mine the **nearest wrong** tiles:
- same texture class, offset by one or two field periods (the aliasing failure, round 3 FM1);
- the highest-scoring wrong retrieval results.

These train both the retrieval contrastive loss and the p_wrong head [E].

---

## 3. Architecture and losses

```
 rectified nadir image (MEASURED attitude, LRF scale)
        │
        ├─► [A] Retrieval: DINOv2 ViT-S/14 backbone → aggregation (VLAD/GeM) → 384-d descriptor
        │        (used only when σ_h > 120 m or lost; else a 3σ local window)
        │
        ├─► [B] Local features (SuperPoint/ALIKED class) on query + K candidate tiles
        │    └─► LightGlue matcher → correspondences + per-match confidence
        │         (classical ORB/SIFT matcher as the bounded-time fallback)
        │
        ├─► [C] RANSAC homography → (x, y, ψ), inliers, residuals, inlier spatial spread
        │
        └─► [D] Covariance + gross-error head (set encoder over inliers + global stats)
                 → Cholesky L (Σ = L Lᵀ)  and  p_wrong
```

### [A] Retrieval
- **Backbone:** DINOv2 **ViT-S/14** (21 M parameters, 384-d embedding) [S:D4]. ViT-B/14 (86 M) [S:D4] is an offline benchmark only.
- **Why DINOv2:** AnyLoc showed that frozen DINOv2 features with unsupervised aggregation work for "universal" place recognition across domains, including aerial [S:A7 round 1]. Season robustness is the property we need most.
- **Training:**
  1. Stage 1: frozen backbone, train only the aggregation.
  2. Stage 2: fine-tune the last 2–4 blocks (or LoRA adapters) with **InfoNCE**, a contrastive loss that pulls (query, true tile) together and pushes hard negatives apart, using temperature τ.
- **Loss:** L_ret = −log[ exp(s(q,t⁺)/τ) / Σⱼ exp(s(q,tⱼ)/τ) ], where the tⱼ include the §2.4 hard negatives [E].
- **Index:** tile descriptors precomputed offline: 49 MB per corridor (round 2 §4.10).

### [B] Matching
- Start from public SuperPoint/ALIKED + LightGlue weights. LightGlue is the efficient successor to SuperGlue, with "accuracy closer to LoFTR at 8× higher speed" [S:A10 round 1].
- Fine-tune LightGlue on rendered cross-season pairs, with dense ground-truth correspondences from §2.2.
- RoMa (DINOv2 + ConvNet dense matcher [S:A8]) is an **offline teacher/benchmark only**: too heavy for the per-fix budget (NV).

### [D] Covariance + gross-error head (the part to own)

**Inputs:**
- **Per inlier:** query and reference coordinates (normalised), LightGlue match confidence, reprojection residual.
- **Global:** inlier count, inlier spatial covariance (spread across the image), RANSAC residual statistics, homography condition number, DINOv2 query–tile cosine similarity, ratio ρ, tile texture class, season gap (date difference), altitude, GSD.

**Network:**
- 2-layer attention-pooling set encoder (d = 64) over ≤512 inliers.
- MLP (128 → 64) on [pooled ⊕ global].
- Outputs: **6 Cholesky parameters** (3 log-diagonal + 3 off-diagonal, so Σ is always positive-definite) and **1 logit** for p_wrong.
- About **0.12 M parameters** [P]. Cheap enough to run as a **5-member ensemble**.

**Loss** (for sample i with fix error eᵢ = z_true − ẑ, 3-vector):

L = 𝟙[‖e‖ < τ_g] · NLL_t(e; Σ, ν = 4) + λ · BCE(p_wrong, 𝟙[‖e‖ ≥ τ_g]) + μ · ‖floor violation‖

| Term | Meaning |
|---|---|
| NLL_t | Multivariate Student-t negative log-likelihood (heavy tails tolerate residual label noise) [E]. Its Gaussian limit is ½·eᵀΣ⁻¹e + ½·log det Σ |
| τ_g | Gross-error threshold = max(50 m, one field period). **Gross errors are excluded from the covariance loss and taught to p_wrong instead.** Otherwise a few aliasing failures would inflate Σ for every fix and make the gate useless |
| σ_label | Added to Σ during training only, so the head doesn't learn to explain map misregistration [E] |
| Floors | σ_xy ≥ 5 m, σ_ψ ≥ 0.3° (round 4 noise table) |

**Calibration** (on a held-out-season calibration split, never the test split):
1. **Scale calibration:** a single scalar s, Σ' = s²·Σ, chosen to minimise NLL on the calibration split [E].
2. **Split conformal on the Mahalanobis radius:** choose q as the 95 % quantile of d² = eᵀΣ'⁻¹e on the calibration set. If q > χ²₃(0.95) = 7.81, inflate Σ' by q/7.81. Conformal prediction gives a finite-sample coverage guarantee **under exchangeability** [S:U2].
   - The guarantee breaks under distribution shift (a new season or region). That is exactly why the **online NIS̄ monitor** (round 3 T10) re-inflates in flight.
3. **Ensemble:** Σ_total = mean(Σₖ) + Cov(ẑₖ) over the 5 heads. Deep ensembles are a strong, simple predictive-uncertainty baseline [S:U1]. The between-member spread captures *epistemic* uncertainty (an unfamiliar scene) that a single NLL head misses [E].

---

## 4. Model size and latency on the Orin NX

| Component | Size | Latency per call (Orin NX, TensorRT FP16) | Basis |
|---|---|---|---|
| DINOv2 ViT-S/14 @ 448² | 21 M params; about 63 GFLOP [P] | **13–31 ms** at 5–2 TFLOPS effective [P, NV] | [S:D4] size; compute estimate |
| Local features (query + tiles) | ~1–5 M (NV) | ~15 ms per image (NV) | [E] |
| LightGlue @1024 keypoints | NV | **21.6 ms** per pair | **Measured on an Orin Nano** (TRT 10.3 FP16, LightGlue+ / ALIKED) [S:D5]. The Orin NX has more compute, so this is a conservative proxy |
| LightGlue @512 / @3072 keypoints | | 7.9 / 126.5 ms per pair | [S:D5] |
| RANSAC | — | ~1 ms per pair | [E] |
| Covariance head ×5 | 0.12 M each | <1 ms total | [P] |

**Per-fix budget** [P]:
- **Retrieval mode** (5 tiles): 5 + 20 + 15 + 75 + 108 + 5 + 2 ≈ **230 ms**, which supports up to 4 Hz.
- **Local-window mode** (3 tiles, no retrieval): ≈ **135 ms**.
- Both are far inside the 2 s OOSM buffer, leaving thermal headroom: at 45 °C a 2× slowdown still fits the 0.1–1 Hz requirement (NV, round 5 stage 1).

**Precision:** FP16 throughout. INT8 for the ViT is allowed only if retrieval Recall@1 drops by <1 point on the validation split [E].

---

## 5. Evaluation: splits and metrics

### 5.1 Splits (no leakage)

| Split | Rule | Why |
|---|---|---|
| **Geographic block** | 5×5 km blocks; train/val/test blocks separated by a ≥1 km buffer, so footprints never overlap | Prevents memorising places |
| **Season holdout** | Leave-one-season-out (kharif / rabi / summer / flooded) cross-validation | The real-world shift we must survive |
| **Altitude bands** | Report 200 / 300 / 400 / 500 m separately | GSD and footprint change the difficulty |
| **Terrain class** | Periodic farmland, mixed farmland, village, road, canal and water edge | Aliasing concentrates in periodic farmland |
| **Real-flight test** | Own Indian flights, **never used for tuning or calibration** | The final, honest number |
| **Calibration split** | Separate held-out-season split used only for s and the conformal q | Coverage claims are invalid if calibrated on test |

### 5.2 Metrics and targets

| Metric | Target | Derived from |
|---|---|---|
| Retrieval Recall@1 / @5 within 50 m | Report; R@5 ≥ 90 % in corridor mode [E] | Retrieval only runs when lost |
| Fix error CDF: median / p90 / p95 | **median ≤ 20 m** | σ_fix budget assumption |
| Fix rate per km (accepted after T1–T4) | **≥ 1 per 2 km** on planned corridors | Nominal budget |
| **False-fix rate** (accepted and error > max(3σ, 50 m)) | **≤ 1 %**. E.g. 5 in 1 000 gives a 95 % upper bound of 1.05 %; 10 in 2 000 gives 0.85 % [P] | Integrity (round 5) |
| Calibration: NLL, mean NEES (target 3), coverage at 68 / 95 / 99 % | **95 % coverage in [93, 97] %** (±1.4 % with 1 000 fixes [P]) | T1, T10, PL₉₅ |
| p_wrong: AUROC, AUPRC, FPR at 95 % TPR | Report, and choose the operating point so that the false-fix rate ≤1 % | Gross-error filter |
| Ratio-test ROC (aliased vs true pairs) | ≤5 % of aliased pairs pass at ρ ≤ 0.7 | T2 |
| Latency p50 / p99, energy per fix | p99 ≤ 2 s at 45 °C | OOSM buffer |
| **Downstream:** end-to-end replay error and PL₉₅ coverage | Round 5 stage 3 | The metric that matters |

---

## 6. Failure analysis

**Process [E]:**
1. After each evaluation, bucket **confident-wrong** fixes: accepted fixes with NEES > χ²₃(0.999) = 16.27, or error > 50 m.
2. Root-cause each one with the taxonomy below, using inlier overlays, attention maps and the season gap.
3. Add the cases to the hard-negative set.
4. Add a regression test so the case can't silently return.

The **confident-wrong rate** is the safety KPI; average error is secondary.

| Failure | Symptom | Slice that reveals it | Mitigation |
|---|---|---|---|
| **Periodic fields (aliasing)** | Tight Σ, error = one field period | Terrain = periodic; ρ near 1 | Hard negatives (§2.4); p_wrong; T2/T3/T15 (system) |
| **Crop-phase change** (green ↔ harvested ↔ flooded) | Few inliers, scattered | Season gap | Cross-season pairs; stable-feature emphasis (roads, canals) |
| **Monsoon-flooded paddy** | Specular, texture-less | Season = flooded | Expect no fix; route planning around it; never force a match |
| **Stubble-burning smoke / haze** | Low contrast, inflated Σ | Haze β | Haze augmentation; thermal (Suite C) as a second modality |
| **Low sun / long shadows** | Shadows matched as structure | Sun elevation | Re-shading augmentation; match on edges and roads |
| **New construction or roads since the map date** | Locally wrong inliers | Map age | Multi-date stack; prefer the newest date; RANSAC robustness |
| **Clouds and cloud shadows** | Partial occlusion | Cloud fraction | Shadow augmentation; inlier-spread input to the head |
| **Map misregistration (scene offset m)** | Consistent bias, NIS̄ drift | Per-scene residual mean | Per-scene m state (round 2); GCP QC (round 5) |
| **Oblique backup camera** (20–40°) | Error up, fewer inliers | Camera = backup | Train with ±40° renders; SatFix-style oblique evidence is weak (benchmark only) [S:R83b] |
| **Motion blur / exposure** | Few keypoints | Blur and exposure metadata | Exposure ≤1 ms; blur augmentation |
| **Out-of-distribution region** | Ensemble disagreement | Ensemble spread | Σ_total includes the spread; NIS̄ online inflation |

**What can be claimed vs what is future work:**
- **Claimable:** the pipeline, the data strategy, the calibration method, the leakage-free evaluation protocol, and the latency budget.
- **Future work:** proven season robustness on Indian flights. That needs the round 5 flight data, and Indian fine-tuning with a fresh hold-out.

---

## 7. Zoid anti-jam antenna tie-in

**What we know:**
- The brief says Zoid builds GNSS anti-jamming antennas.
- Third-party listings describe it as a Delhi-NCR defence firm (EW, decoys, AI software for unmanned systems); the company's own product specifications have not been read (**NV**).
- Anti-jam antennas in general are often **CRPAs** (controlled reception pattern antennas): multi-element arrays that steer nulls toward interferers [S:Z1].

The tie-in is generic CRPA physics plus our architecture. Product-specific features are marked NV.

| # | Tie-in | How it works | Value | Caveat |
|---|---|---|---|---|
| 1 | **Layered "assured PNT"** | The anti-jam antenna keeps GNSS usable under moderate jamming. Our GNSS-free navigation takes over when the antenna is overwhelmed | The customer gets one resilience story across all jamming levels | In *this test* GNSS never returns after take-off, so this is a **product** argument, not part of the 1 % budget |
| 2 | **Our estimate as the GNSS integrity monitor** | Whenever GNSS is received through the antenna, round 3's T9 compares it with our independent estimate (residual and carry-off trend) | Turns "jam-resistant" into "jam-resistant **and** spoof-checked". A CRPA alone does not prove a position is authentic | GNSS is still never fused in this design; the product could allow gated fusion later |
| 3 | **Pad initialisation** | Pad GNSS through the anti-jam antenna is accepted only if it agrees within 20 m with the survey and/or map-matched home anchors (rev-2 rule) | A better first fix; less survey burden | Anti-jam ≠ anti-spoof, hence the independent check |
| 4 | **Antenna health as navigation context** (if the antenna exposes jammer state, e.g. AGC or interference indicators: **NV**) | A rising jamming indication pre-emptively raises the matcher rate and stores extra keyframes before GNSS is lost | Prepares the vision system before denial | Needs a data interface from the antenna electronics (NV) |
| 5 | **Spoofer detection by angle of arrival** (if the array exposes per-signal direction: **NV**) | Genuine satellites arrive from diverse directions; a single-source spoofer arrives from one. Cross-checked with our T9 residual | A two-sided spoof detector: geometry (antenna) + kinematics (our navigation) | Capability depends on Zoid's product (NV). Using jammer bearings *as a navigation aid* would be an "external signal", excluded by this task |
| 6 | **Co-site EMI** | The Orin NX, cameras and their cables must not desensitise the antenna | Qualify together (MIL-STD-461G-referenced, round 3 B3). Place the companion and its cables away from the antenna; shield | A joint integration test with Zoid hardware (round 5 stage 1/10) |
| 7 | **Joint RF trials** | Round 5 stage 10: authorised range trials with Zoid antennas and our navigation together | Shared evidence for both products | Jammers are restricted to government and defence bodies in India [S:T4 round 5] |

**Interview one-liner:** "Zoid's antennas push back the point where GNSS fails. Our system makes the aircraft independent of GNSS beyond that point, and while GNSS is still present, our independent estimate checks it for spoofing, which a CRPA alone cannot. That's an assured-PNT stack: resist, verify, then go independent."

---

## 8. Likely interviewer questions (DL focus)

1. *"There's no Indian drone dataset. How do you train?"*
   - Render synthetic nadir views from Indian multi-date orthophotos plus DEM, with real camera physics, haze, shading and blur, so labels are exact.
   - Pair cross-season dates for robustness, with co-registration so label noise doesn't teach overconfidence.
   - Pre-train on real aerial datasets at our altitude (VPAIR, ALTO, UAV-VisLoc).
   - Keep our own flights as the untouched test set.
2. *"How exactly does your covariance head work?"*
   - An attention-pooling set encoder over RANSAC inliers plus global match statistics outputs a Cholesky factor (so Σ is always valid) and a gross-error probability.
   - Training uses Student-t NLL on non-gross errors and BCE for gross errors. They're separated so a few aliasing failures don't inflate every covariance.
   - Calibration: a scalar scale, then split conformal on the Mahalanobis radius, then a 5-member ensemble for epistemic spread.
3. *"Does it run on an Orin?"*
   - The ViT-S/14 retrieval model is 21 M parameters, roughly 13–31 ms at 448 px (estimate).
   - LightGlue measured 21.6 ms per pair at 1024 keypoints on an Orin *Nano* with TensorRT FP16.
   - The whole fix is about 230 ms with retrieval and 135 ms in local mode, against a 2 s budget. Everything except the LightGlue proxy must be benchmarked.
4. *"How do you know you're not leaking test data?"*
   Geographic blocks with a 1 km buffer, leave-one-season-out, a separate calibration split, and real flights never used for tuning.
5. *"What's your most important metric?"*
   The confident-wrong rate: accepted fixes outside their own uncertainty. We target ≤1 % (that needs about 1 000–2 000 accepted fixes to show at 95 %), alongside 93–97 % coverage of the 95 % ellipse. Median error comes second.
6. *"What fails, and what do you do about it?"*
   Periodic fields, crop phase, flooded paddy, smoke, low sun, new construction, map misregistration. Each is a tracked slice. Confident-wrong cases go into hard negatives and regression tests, and the system-level gates (T2/T3/T15) backstop what the model misses.
7. *"Why not a bigger model, like RoMa or ViT-L?"*
   Determinism and power. The fielded path needs bounded latency on the Orin, so heavy models act as offline teachers and benchmarks, not the flight path.

---

## 9. Sources

| Tag | Title | URL |
|---|---|---|
| D1 | "VPAIR: Aerial Visual Place Recognition and Localization in Large-scale Outdoor Environments", arXiv:2205.11567 | https://arxiv.org/abs/2205.11567 |
| D2 | "ALTO: A Large-Scale Dataset for UAV Visual Place Recognition and Localization", arXiv:2207.12317 | https://arxiv.org/abs/2207.12317 |
| D3 | "UAV-VisLoc: A Large-scale Dataset for UAV Visual Localization", arXiv:2405.11936; extended release on Zenodo | https://arxiv.org/abs/2405.11936 ; https://zenodo.org/records/19603534 |
| D4 | "DINOv2: Learning Robust Visual Features without Supervision", arXiv:2304.07193 (ViT-S/14 21 M, 384-d; ViT-B/14 86 M) | https://arxiv.org/abs/2304.07193 |
| D5 | Kornia LightGlue model card (TensorRT FP16 timings on a Jetson Orin Nano: 7.9 / 21.6 / 126.5 ms at 512 / 1024 / 3072 keypoints, LightGlue+ / ALIKED) | https://huggingface.co/kornia/lightglue |
| U1 | Lakshminarayanan, Pritzel, Blundell, "Simple and Scalable Predictive Uncertainty Estimation using Deep Ensembles", arXiv:1612.01474 | https://arxiv.org/abs/1612.01474 |
| U2 | Angelopoulos & Bates, "A Gentle Introduction to Conformal Prediction and Distribution-Free Uncertainty Quantification", arXiv:2107.07511 | https://arxiv.org/abs/2107.07511 |
| Z1 | eeNews Europe, "Advancements in anti-jamming GNSS antennas" (CRPAs null interferers) | https://www.eenewseurope.com/en/advancements-in-anti-jamming-gnss-antennas/ |
| A7, A8, A10 | AnyLoc, RoMa, LightGlue: see `round1_architecture.md` §8 | |
| R18, R67, R68, R69, R83b | See `sensor_plan.md` §9 | |
| T4 | Jammer policy: see `round5_test_plan.md` | |

**Not verified:**
- Orin NX timings (except the Orin Nano LightGlue proxy).
- Parameter counts for SuperPoint, ALIKED and LightGlue.
- Availability and dates of Cartosat archive imagery.
- σ_label after co-registration.
- Zoid's product interfaces (jammer state, angle of arrival).
- The Kendall & Gal aleatoric/epistemic paper (not found in search, so not cited).
