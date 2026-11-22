# Round 1: Architecture Decisions (Task 4, GNSS-independent navigation)

Prepared 2026-11-21. This is analysis to support the candidate's decisions, not submission text.

**Tags:**
- **[S]** sourced (title + URL in §8)
- **[P]** physics/math (computed in `calcs/calcs_round1.py` unless stated)
- **[E]** engineering judgment
- **NV** = NOT VERIFIED

Sensor-plan references (R-numbers) are listed in `sensor_plan.md` §9; the ones used here are repeated in §8.

---

## 1. How the team's candidates map onto my list (#1–#25)

| Candidate | Maps to | Real decision? | Framing | Missing options and points |
|---|---|---|---|---|
| **C1 Flight controller** | #14, with interface detail from #8, #15, #17, #25 | Yes | Good, but it mixes the *choice* (round 1) with *interface design* (round 2) | (i) An FC-agnostic companion with a thin adapter. (ii) GNSS emulation through `GPS_INPUT`, which ArduPilot lists as "not recommended" [S:A6]. (iii) ArduPilot EKF3's `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` absolute-position path [S:A6]. (iv) **Covariance handling differs:** ArduPilot collapses the pose covariance to one position error and one angle error and clamps them [S:A6]. PX4 `AuxGlobalPosition` takes scalar `eph`/`epv` [S:A1]. |
| **C2 Where fusion happens** | #1, #2, plus parts of #3, #7, #18 | Yes, the most important structural one | Good. (a)/(b)/(c) are the right axes | (d) The companion only *audits* the FC estimate. (e) Two independent estimators that vote. (f) Send velocity + yaw continuously and absolute position only as rare resets. **Missing risk:** the same rangefinder or barometer feeding both filters (z-axis double fusion), not only "estimates fused twice". |
| **C3 DL centrepiece** | #9, #10, #11, #13 | Yes | **(a) vs (b) is a false dichotomy.** Calibrated uncertainty and season robustness are properties of *one* matching pipeline, not alternative products | A retrieval stage (global search, #6). Semantic or stable-feature matching (roads, canals, buildings). Synthetic training views rendered from orthophoto + DEM. **The outbound keyframes as a same-day map for the return,** which sidesteps the season problem on the way back. A classical baseline (SIFT/ORB + RANSAC) to show what the DL adds. Defining what will be *claimed* vs left as future work |
| **C4 Operating scope** | #23, part of #22 | Yes | Fine | (d) Day plus twilight. (e) Day navigation with a *degraded night safe-return mode* (no night budget claim). The wind and sun-elevation envelope belong in the same decision. That the company's FOD task covers night is from the brief, NV by me |
| Side: return path | #21 | Yes, a round-1 mission-architecture decision | — | Teach-and-repeat (retrace the outbound path), a free return route, or a hybrid (retrace near home only) |
| Side: take-off heading | #20 | Yes, and critical | — | Surveyed azimuth, dual-antenna GNSS cross-check, optical sighting, a pre-departure circuit over home |
| Side: contingency philosophy | #19 | Philosophy now; the ladder in round 3 | — | "Continue / retrace / climb / loiter / land" ordering |
| Side: wind limit | #23 | It is an operating-envelope *assumption*, not a free choice | — | Must be stated: a 10 m/s headwind is probably infeasible [S:R84] |

**Not covered by any candidate:**
- #4 state vector
- #5 what a fix measures
- #6 search strategy
- #8 latency
- #12 map product and georeference
- #16 GNSS receiver
- #17 FC heading config
- #18 integrity
- #24 test ladder
- #25 redundancy arbitration

Of these, **#5, #6 and #12** must be decided now because they shape every later round.

---

## 2. Consolidation: 8 architecture decisions for round 1

| ID | Decision | Merges |
|---|---|---|
| **D1** | Flight controller | C1, #14 |
| **D2** | Fusion topology: where the navigation estimate lives and what crosses to the FC | C2(a/b/c), #1, double-fusion, which IMU propagates, where integrity lives |
| **D3** | Estimator family and multi-modality handling | C2 sub-questions, #2, #3, #7 |
| **D4** | Absolute-fix definition and search strategy | #5, #6 |
| **D5** | Deep-learning centrepiece | C3, #9, #10, #11, #13 |
| **D6** | Reference map product and georeference strategy | #12, plus the new map-offset error term |
| **D7** | Operating envelope | C4, #22, #23, wind limit |
| **D8** | Mission procedure: initialisation, route, return policy, contingency philosophy | #20, #21, #19 philosophy, side issues |

### Items assigned to later rounds

| Round | Items |
|---|---|
| **Round 2: FC integration** | #8 fix latency and delay compensation; #15 exact messages, frames, rates, `reset_counter` handling; #16 GNSS receiver policy; #17 FC heading-source configuration; C1 sub-points (source-switching parameters, EKF origin setting [S:A6]); #13 compute scheduling on the Orin NX |
| **Round 3: Integrity and response** | #18 detection logic and thresholds; #19 the full response ladder; #25 redundancy arbitration (two cameras, two rangefinders); innovation gating; fix-acceptance rules (the D3 hypothesis-manager details) |
| **Round 4: Estimator pseudocode** | #4 state vector and frames; error-state equations; g-sensitivity and bias states; process noise; hypothesis-manager pseudocode |
| **Round 5: Testing** | #24 test ladder and ground truth; the DL evaluation protocol (D5 data splits, season holdout, calibration metrics); building a replay harness |

---

## 3. Corrections carried forward

### 3.1 Map georeference error as a budget term
**Model:** e = RSS(σ_fix, s·L, L·sin δψ, r·L, **m**), where m is the map's georeference offset relative to WGS84 [P].

| m | Suite B nominal (fix 2 km before the waypoint) | No-fix |
|---|---|---|
| 0 m | 33.4–52.8 m | 115–157 m |
| 10 m | 34.9–53.8 m | unchanged |
| 25 m | **41.7–58.4 m** | unchanged |

[P: `calcs_round1.py`] In the no-fix case m doesn't enter: there are no map fixes, and initial position comes from the surveyed pad.

**Does it cancel at home?** It depends on how "home" and the waypoints are defined [E]:
- **Waypoints given in WGS84** (true coordinates): m does **not** cancel at the waypoint. It adds in full, as above.
- **Home defined visually in the map frame** (home-anchor images matched to the same map): the vehicle returns to the *physical* home seen in the imagery, so m **cancels at home**.
- **Home defined by ground GNSS or survey (WGS84) while fixes are in the map frame:** m **does not cancel**. The vehicle lands about m away from home.
- **m is not constant if the route crosses several map scenes or strips:** it becomes a piecewise or random term and only partly cancels.

**Consequence:** estimate m before departure. Map-match at the surveyed pad during climb and compare with the surveyed coordinates. Carry m as a constant state (D6) [E]. The Cartosat-3 "<25 m RMSE" figure is NV [S-summ:R68].

### 3.2 The residual VIO drift r: no adequate source
I searched again and **found no peer-reviewed VIO-with-IMU drift figure at 200–500 m altitude over km-scale routes.** The brackets I can source:

| Source | Figure | Relevance |
|---|---|---|
| Range-VIO, JPL [S:R60] | <0.6 % of distance outdoors | Low altitude; same sensor *concept* (VIO + 1D LRF) |
| Ingenuity MAVeN (EKF with feature tracking) [S:A9] | ≤1 m position and ≤40 cm/s velocity drift after 200 s in tests | Low altitude, Mars; flight distance not given in the source, so no % derivable |
| Spagnolo et al. 2026 [S:R61] | 0.53–18 % | **Monocular SLAM without an IMU**, 80–800 m altitude; an upper bracket |
| OpenVINS on ALTO (GitHub project) | 452 m → 314 m with satellite fixes | Not peer-reviewed; flight length unknown; unusable as a % |
| Brief's vendor figure | 2 % | Vendor claim, NV |

**Honest statement for the interview:** "r = 1–2 % is an engineering assumption bracketed by range-VIO at low altitude (<0.6 %) and camera-only SLAM at high altitude (0.5–18 %). It is the first thing our replay tests measure."

**Sensitivity** (Suite B, σ_fix 20 m, s 0.17 %, δψ 0.5°) [P]:

| r | Nominal (L = 2 km) | No-fix at 10 km | Max fix spacing for ≤100 m |
|---|---|---|---|
| 0.5 % | 28.6 m | 108 m | 9.6 km |
| 1 % | 33.4 m | 138 m | 7.3 km |
| 2 % | 48.1 m | 222 m | 4.5 km |
| 3 % | 65.7 m | 315 m | 3.1 km |
| 5 % | 103.5 m | 509 m | 1.9 km |

**Reading:** the architecture tolerates r up to about 3 %, provided fixes arrive at least every 3 km. Above about 5 %, even a fix every 2 km fails. **r is a test-plan item (round 5), not a design input to fake.**

### 3.3 PX4 "auxiliary global position" path: verified, with caveats
- **It exists.** The uORB message `AuxGlobalPosition` carries global position "from an external source, such as … visual navigation". Fields include `lat`, `lon`, `alt`, `eph` and `epv` (horizontal and vertical standard deviations), `id`, `source`, and `lat_lon_reset_counter` [S:A1].
- **Enabling:** the PX4 ROS 2 navigation interface exposes a `GlobalPositionMeasurementInterface`, enabled with `EKF2_AGPn_CTRL` (bit 0 horizontal, bit 1 vertical). `EKF2_AGPn_ID` must match the source ID [S:A3, partly summary].
- **"Experimental":** **not found** on the message page. The navigation-interface page says "parts of the PX4 ROS 2 Interface Library are experimental" (from a summary, not verbatim; NV).
- **Not verified:**
  - The parameter-reference entries for `EKF2_AGP*` (the page truncated before the EKF2 section).
  - Whether `AuxGlobalPosition` can be sent over MAVLink, or only through uORB/ROS 2.
- **Verdict:** a real, documented path, but **scalar** horizontal uncertainty only, and the parameter details still need checking against the release you build on.

### 3.4 The calibration–heading link: confirmed weak, not circular
- During static calibration, an assumed heading error δψ mis-projects the horizontal Earth rate Ω_h = Ω_E·cos φ. The resulting bias error on the **horizontal** gyro axes is Ω_h·sin δψ [P]:
  - Hyderabad (17.4 °N): 14.35 °/h × sin 0.5° = **0.125 °/h**
  - Delhi (28.6 °N): 0.115 °/h
- **Confirmed:** ≈0.13 °/h, as the team said.
- That bias error produces only 0.04° of heading error over 20 min [P].
- **Stronger point, with its limit:** the bias that drives yaw in level flight is on the **vertical** gyro axis. Its Earth-rate component, Ω_E·sin φ (4.50 °/h at 17.4 °N), **does not depend on heading**, so the yaw-relevant bias is calibratable without heading knowledge [P]. **The horizontal axes are different:** they see the horizontal Earth rate projected by heading, so their biases cannot be separated from heading without a known azimuth (that is the gyrocompassing problem). **They rely on the surveyed azimuth.** A 0.5° azimuth error costs 0.125 °/h on those axes, as computed above [P].
- At 20–40° pitch, horizontal-axis bias leaks into yaw by about sin θ: 0.125 × sin 40° = 0.08 °/h [P]. Still negligible.
- **Conclusion:** the vertical axis needs no heading; the horizontal axes use the surveyed azimuth, and the link is *weak* (0.5° gives 0.125 °/h, about 0.04° over the flight), not circular. Heading itself still needs an independent source (D8).

---

## 4. Decision analyses

### D1: Flight controller (PX4 or ArduPilot)

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **ArduPilot 4.7 (Copter)** | Companion sends `ODOMETRY` (≥4 Hz) into EKF3 as ExternalNav; absolute fixes via the same stream with `reset_counter`, or via `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` (EKF3 only) | `ODOMETRY` is "the preferred method" and has a `quality` field (−1 = failed), which helps integrity; documented source sets and in-flight switching (`EK3_SRCn_*`); native GRF-500 driver (4.7) | Covariance collapsed to one position and one angle error, clamped to [`VISO_POS_M_NSE`, 100] and [`VISO_YAW_M_NSE`, 1.5]; the EKF origin must be set manually without GPS | [S:A6], [S:R72], [S:R73] |
| **PX4 (current main)** | `VehicleOdometry` (local) via uXRCE-DDS/ROS 2, plus `AuxGlobalPosition` for absolute fixes (`EKF2_AGPn_CTRL`) | Native ROS 2; a *separate* global-fix channel (no need to fake jumps in local odometry); matches the Kempf prior work (NV) | GRF-500 needs a custom build; parts of the ROS 2 interface library are labelled experimental (summary, NV); `AGP` parameter details unverified; EV fusion needs 30–50 Hz | [S:A1], [S:A3], [S:A4], [S:R73] |
| **FC-agnostic companion + thin adapter** | Companion owns navigation; a small adapter emits either `ODOMETRY` (ArduPilot) or ROS 2 topics (PX4) | Keeps the FC choice reversible; testable on both | Two integration paths to maintain | [E] |
| **GNSS emulation (`GPS_INPUT`)** | Companion pretends to be a GPS receiver | Uses the most mature EKF path; trivial integration | ArduPilot marks it "not recommended"; it hides the fact that nav is vision-based; yaw handling uncertain; it fights spoof-detection logic | [S:A6], [S:A5] |

**Recommendation: ArduPilot 4.7 as the target, with the companion written FC-agnostic (adapter layer). PX4 stays a supported second target.**

**Rationale.** Three verified features fit this mission directly:
- the external-nav message has a built-in **quality field and reset counter** [S:A6];
- **documented in-flight source switching** [S:R72], which round 3's response ladder will need;
- a **native driver for the chosen rangefinder** [S:R73].

ArduPilot's main weakness, the collapsed scalar covariance, matters less if fusion happens on the companion (D2), because the FC then only needs an honest *scalar* trust level. PX4's separate global-fix channel is elegant, but parts of that path are less verified (NV items in §3.3). Keeping the companion FC-agnostic removes most of the risk of choosing wrong.

**What would change it:**
- The company standardises on PX4.
- The person reuses Kempf's PX4/ROS 2 code.
- A verified PX4 release documents `EKF2_AGP*` with anisotropic covariance or yaw.
- ArduPilot's ExternalNav handling of large position resets proves poor in SITL (round 5).

**Likely interviewer questions:**
1. *"Why not PX4, since the prior work used it?"*
   ArduPilot gives a documented `quality` field, `reset_counter`, and source-set switching for degraded navigation. The companion is FC-agnostic, so the PX4 port is an adapter, not a redesign.
2. *"ArduPilot throws away your covariance. Doesn't that waste your calibrated DL uncertainty?"*
   The calibrated covariance is used *on the companion*, where fusion happens. The FC only needs a scalar trust level and a quality flag. We map our covariance to that scalar conservatively.
3. *"Why not just fake a GPS?"*
   ArduPilot itself says it is not recommended. It would also blur our spoof monitoring, because a real GNSS feeding the same path is exactly what a spoofer exploits.

---

### D2: Fusion topology

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **(a) Companion filter only** | Companion ES-EKF (error-state EKF: estimates small errors around a nominal state, which is numerically robust) fuses everything; sends one odometry stream | Full control: anisotropic covariance, multi-hypothesis, map-offset state | The FC still needs an IMU-rate estimate for control, so the companion's stream becomes a single point of failure | [E] |
| **(b) Separate inputs into FC EKF** | VIO velocity and map fixes sent separately into EKF2/EKF3 | Least custom code | ArduPilot takes one ExternalNav position source at a time and collapses covariance [S:A6]; no multi-hypothesis; absolute fixes appear as jumps | [S:A6], [E] |
| **(c) Hybrid** | Companion runs the navigation filter (tactical IMU + VIO + rangefinder + map fixes + integrity) and sends **one** `ODOMETRY` stream. The FC's EKF fuses it with its own IMU and barometer for *control* | Control stays on the FC; the navigation filter has all information; integrity lives where the information is | Risk of double fusion if the FC also fuses the same rangefinder/baro *and* the companion's z; two filters to tune | [E] |
| **(d) Companion audits only** | The FC estimates using VIO velocity; the companion only checks it with map fixes and raises alarms | Minimal intrusion | Never *corrects* drift, so it cannot meet the 1 % budget | [E] |
| **(e) Two independent estimators voting** | Companion and FC each produce a full solution; disagreement means an alarm | Strong integrity story | Needs real independence (different sensors), which we don't have | [E] |

**Recommendation: (c) Hybrid,** with these rules:
1. The companion's navigation filter is propagated by the **Epson tactical IMU** (time-synced to the camera through the IMU's external trigger input [S:R3]). The FC's consumer IMU is used only for control.
2. The companion sends **one** `ODOMETRY` stream (position, velocity, yaw, covariance, `reset_counter`, `quality`).
3. **To avoid double fusion:**
   - The FC takes horizontal position, velocity and yaw from ExternalNav.
   - It takes vertical position from its own barometer, and does *not* take z from the companion.
   - The FC estimate is **never fed back** into the companion's filter.
   - Each rangefinder is fused in exactly one filter, the companion's. The FC only gets the forwarded rangefinder for terrain-following and landing.
4. Integrity monitoring lives primarily on the companion. The FC's own innovation checks act as a second, independent layer (round 3).

**Rationale.** The test asks how the estimate "reaches the flight controller and is used". The hybrid answers cleanly:
- The navigation intelligence (multi-hypothesis fixes, calibrated DL covariance, map-offset and bias states) lives where it can be expressed. It cannot be expressed in EKF3's scalar ExternalNav interface [S:A6].
- Flight control stays on certified, battle-tested FC code.
- The double-fusion rules are explicit, which an interviewer will probe.

Option (b) loses multi-hypothesis handling, and the main failure mode is a confidently wrong fix. Option (d) can't meet the budget.

**What would change it:**
- The companion's compute or reliability is insufficient. Then fall back to (b) with pre-gated fixes.
- PX4 `AuxGlobalPosition` proves good enough that sending local VIO + global fixes separately (b) is clean. Even then, multi-hypothesis gating stays on the companion.

**Likely interviewer questions:**
1. *"Aren't you fusing the same information twice?"*
   No. Horizontal and yaw come only from the companion; vertical comes only from the FC barometer. The rangefinder is fused once, on the companion. Nothing flows back from FC to companion except attitude for monitoring.
2. *"What if the companion crashes?"*
   The FC times out on ExternalNav and switches source sets [S:R72]: it holds on its IMU/baro and enters the round-3 contingency. That is exactly why control isn't on the companion.
3. *"Why propagate with the Epson IMU instead of the FC IMU?"*
   About 0.8 °/h bias instability and calibrated g-sensitivity versus an unpublished consumer bias [S:R3, R1]. Heading is the second budget driver. It is also hardware-synced to the camera.

---

### D3: Estimator family and multi-modality

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **ES-EKF core + fix hypothesis manager** | Loosely coupled error-state EKF (VIO relative motion, rangefinder, map fixes). A front-end holds candidate fixes and only releases one when ≥2 are consistent with the VIO displacement and pass a χ² gate (a statistical test on the innovation) | Simple, explainable, pseudocode-friendly (part 4); handles aliasing without full particle-filter cost | Rejects good fixes in very repetitive areas (lower availability); a hand-designed manager | [E] |
| **Particle filter** (weighted position hypotheses) | Many hypotheses weighted by match scores | Naturally multi-modal; proven with zero-shot matchers (5.02 m average) [S:R64] | Cost scales with particles × matches; hard to give a covariance to the FC; tuning | [S:R64] |
| **Sliding-window factor graph** (joint optimisation over recent poses, e.g. GTSAM) | VIO factors, rangefinder factors, map-fix factors with robust losses | Re-linearises; handles delayed fixes elegantly; robust kernels down-weight outliers | Unimodal at heart; heavier; harder to explain in pseudocode | [E] |
| **Tightly coupled VIO + map features** | Map correspondences enter the VIO back-end directly | Uses weak matches; best accuracy | Complex; a wrong match corrupts the VIO itself | [E] |
| **VIO front-end choice** (inside any option) | MSCKF-class filter VIO with a range update vs optimisation VIO vs learned odometry | MSCKF + range has the closest evidence (<0.6 %) [S:R60] | High-altitude IMU-VIO evidence is absent (§3.2) | [S:R60], [S:R61] |

**Recommendation:**
- An **ES-EKF core (loosely coupled)** with a **fix hypothesis manager**.
- An MSCKF-class VIO with a rangefinder range update as the relative-motion source.
- A **particle-filter re-acquisition mode** that runs only when the filter is "lost": position σ above a threshold or N rejected fixes.

**Rationale.**
- The dangerous failure is a confident wrong fix in repetitive farmland [S:R61].
- A loosely coupled ES-EKF is the most explainable estimator for part 4 and keeps VIO independent of the map (a bad match can't poison the odometry).
- The hypothesis manager supplies the multi-modality where it matters, at fix *acceptance*.
- Running a particle filter all the time costs compute for little gain while tracking is healthy. As a re-acquisition mode it adds global recovery, which Kempf lacks.
- Range-aided MSCKF has the only directly relevant drift evidence [S:R60].

**What would change it:**
- Replay tests show fix availability too low because the manager is too strict. Then move to a full particle filter.
- Latency (D4/round 2) makes delayed-fix handling painful. Then a sliding-window factor graph.

**Likely interviewer questions:**
1. *"Your EKF is unimodal; farmland is repetitive. How do you avoid locking onto the wrong field?"*
   The EKF never sees a single unconfirmed fix. The hypothesis manager needs two or more matches whose *relative* displacement agrees with VIO, plus a χ² gate. When lost, a particle filter does global re-acquisition.
2. *"Why loosely coupled when tight is more accurate?"*
   Isolation. A wrong map match must not corrupt VIO. The accuracy we give up is small, because fixes are infrequent anyway (0.1–1 Hz).
3. *"Where does the rangefinder enter?"*
   In VIO as a range constraint, which makes scale observable without acceleration [S:R60]. It is not separately in the FC.

---

### D4: Absolute-fix definition and search strategy

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **2D position only** | Matcher outputs (x, y) and covariance | Simplest | Throws away the yaw information (0.3–0.8° [P:C13]); heading is the #2 driver | [P] |
| **2D position + yaw (homography)** | Rectify the image to nadir with IMU attitude and the rangefinder, register to the ortho tile, decompose the similarity/homography into x, y, ψ and covariance | Observes exactly VIO's unobservable directions (x, y, yaw); cheap | Assumes locally flat ground (fine at 200–500 m over plains [E]) | [E] |
| **Full 6-DoF PnP vs ortho + DEM** | 2D–3D correspondences give full pose | Also estimates height and tilt | DEM is a DSM with canopy [S:R69]; height is already better from the rangefinder; more failure modes | [E] |
| **Offset regression (Kempf-style)** | A CNN regresses a small offset inside a ±10 m window | Fast; calibrated | Window ≪ expected drift (40–65 m between fixes) [P]; no global search | brief (NV) |
| **Search: fixed local window** | Match only near the predicted position | Cheap | Can't recover after a gap | [E] |
| **Search: covariance-driven window + retrieval fallback** | Search radius = 3σ of the predicted position; if σ > threshold or N failures, global retrieval over the corridor, then fine match | Scales with need; recovers | Retrieval adds compute and false positives (hence D3's manager) | [E], retrieval: AnyLoc [S:A7] |

**Recommendation:**
- A fix = **(x, y, ψ) with a 3×3 covariance**, from nadir-rectified homography registration.
- The search window is **3σ of the predicted position**.
- **Corridor retrieval** (global descriptors over pre-tiled route corridors) takes over when σ grows or matches fail.

**Rationale.**
- Map registration observes x, y and yaw, which are precisely the directions VIO cannot [S:R60].
- Dropping yaw would waste the only absolute heading available over most of the route.
- A covariance-driven search makes compute proportional to uncertainty.
- The retrieval fallback directly fixes Kempf's "no global search" gap.
- Rangefinder + IMU rectification turns the problem into near-planar 2D registration, which keeps it fast enough for 0.1–1 Hz on the Orin NX (rate NV).

**What would change it:**
- Hilly segments where the flat-ground assumption breaks. Then PnP against the DEM for those tiles only.
- Retrieval false positives dominate. Then constrain retrieval to the planned corridor ± 3σ only.

**Likely interviewer questions:**
1. *"Why include yaw in the fix?"*
   VIO can't observe yaw, and 0.57° is the heading tolerance. One registration gives about 0.66° in-image [P:C13], and fixes 5 km apart give 0.32°.
2. *"What happens after a 2 km water crossing?"*
   σ has grown to about 60 m, so the window widens to about 180 m. If that fails twice, corridor retrieval runs and the hypothesis manager confirms before fusing.
3. *"Flat-earth assumption at 300 m?"*
   Terrain relief within a 350 m footprint over Indian plains is small next to the height [E]. Where it isn't, we switch to PnP with the DEM.

---

### D5: Deep-learning centrepiece

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **(a) Calibrated-uncertainty matcher** | Any matcher + calibrated covariance (ensembles, NLL heads, conformal) | Directly serves the estimator and integrity; demonstrable | Calibration is only as good as the data distribution | Kempf (NV) |
| **(b) Season/crop-robust matcher** | Foundation-model features (DINOv2-based: AnyLoc for retrieval [S:A7]; RoMa for dense matching, which pairs DINOv2 features with ConvNet fine features [S:A8]) or LightGlue (fast sparse matching, "accuracy closer to LoFTR at 8× higher speed" [S:A10]), fine-tuned on multi-date pairs | Attacks the real single point of failure (fix availability) | No Indian dataset; data access is restricted under the DST 2021 rules [S:R67]; hard to prove in an interview | [S:A7, A8, A10] |
| **(c) One pipeline doing both** | Retrieval → fine matching → geometric verification (RANSAC) → **learned + geometric covariance, calibrated** | Uncertainty and robustness are both properties of one product; one clean story | More to build; must scope the claims | [E] |
| **Offset regression CNN** (Kempf) | Direct offset regression | Fast, calibrated | Small window, no global search | brief (NV) |
| **Semantic or stable-feature matching** | Match road, canal and building masks rather than appearance | Season-invariant by construction | Sparse in open farmland; needs segmentation training | [E] |

**Recommendation: (c), scoped.**
- **Pipeline:**
  1. DINOv2-based corridor retrieval (AnyLoc-style) for global search.
  2. Fine matching with LightGlue (fast baseline) or RoMa (robust, heavier).
  3. RANSAC homography for (x, y, ψ).
  4. A **covariance head trained with NLL**.
  5. Post-hoc calibration (ensembles or conformal) checked with NEES on held-out seasons.
- **What the candidate claims:**
  - The pipeline design.
  - The calibration method and its validation protocol.
  - Season robustness *as a tested hypothesis*: train on multi-date satellite pairs plus synthetic views rendered from orthophoto + DEM, and evaluate on held-out seasons.
- **What is future work:** Indian-specific fine-tuning on owned flight data.

**Rationale.**
- Map-fix availability is the single point of failure, and the dangerous failure is overconfidence. A matcher that is robust but overconfident is unsafe; one that is calibrated but rarely matches is useless. So the deep-learning contribution must deliver *both*, and they share one pipeline.
- Foundation-model features are the most credible route to season robustness without an Indian dataset [S:A7, A8].
- Calibrated covariance is what lets D3's χ² gates and round 3's integrity checks work.
- For a Deep Learning (Vision) role this is the natural centrepiece. It also shows judgment about what can be claimed.

**What would change it:**
- Orin NX rates for RoMa or DINOv2 are too slow (NV). Then use LightGlue plus a lighter retrieval backbone.
- Access to Indian multi-season imagery or flights. Then fine-tune on it, which strengthens the season claim.

**Likely interviewer questions:**
1. *"There's no Indian dataset. How do you train?"*
   - Multi-date satellite–satellite pairs for appearance change.
   - Synthetic nadir views rendered from orthophoto + DEM with simulated attitude, blur and haze.
   - Public UAV-to-satellite data for pre-training.
   - Customer survey flights (GNSS-truth) for fine-tuning when available.
   - Data handling follows DST 2021 [S:R67].
2. *"How do you know your covariance is honest?"*
   NEES and calibration curves on held-out seasons. Conformal calibration gives a coverage guarantee under exchangeability. Online, innovation statistics monitor drift and inflate covariance (round 3).
3. *"Why not Kempf's offset regressor?"*
   Its ±10 m window is smaller than our 40–65 m inter-fix drift and it has no global search. We keep it as a baseline.

---

### D6: Reference map product and georeference strategy

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **Single-date high-resolution ortho (Cartosat-3 class) + COP-DEM** | One ortho mosaic plus DSM | Simple | Season mismatch; georeference offset up to about 25 m (NV) | [S-summ:R68], [S:R69] |
| **Multi-date ortho stack** | Several seasons per tile; the matcher tries the nearest season | Directly attacks crop-cycle mismatch | Storage ×N; procurement | [E] |
| **Precomputed descriptors and retrieval index** | Ship features, not pixels | Fast onboard | Locks in the model version; must re-ship on model updates | [E] |
| **Stable-feature masks** (roads, canals, buildings) | Weight matches to stable structure | Season-robust | Needs segmentation | [E] |
| **Georeference correction** | Estimate the map offset m from GCPs or a pre-departure match at the surveyed pad; carry m as a constant state | Removes up to 25 m from σ_fix; makes the "cancel at home" condition explicit | Needs a survey or GCPs | §3.1 [P] |
| **Outbound keyframe map** | Store outbound keyframes (images + estimated poses) for the return leg | Same-day appearance, no season gap | Carries the outbound estimation error; memory | [E] |

**Recommendation:**
- A **multi-date ortho stack over a route corridor** (planned route ± a search margin), plus COP-DEM.
- A precomputed retrieval index.
- **Georeference offset estimated before departure** (match at the surveyed pad) and carried as a constant state.
- **Outbound keyframes stored** for the return leg (see D8).

**Rationale.**
- The map's own geolocation error can equal the whole σ_fix budget (§3.1), and season mismatch is common in practice: about 40 % of SatLoc trajectories [S:R65].
- A corridor stack keeps storage bounded while addressing both.
- Estimating m at the pad is cheap and turns an unknown bias into a measured one.
- The outbound keyframe map makes the return leg season-independent.

**What would change it:**
- Recent single-season imagery with a verified georeference of a few metres. Then a single-date map suffices.
- Storage limits. Then descriptors only.

**Likely interviewer questions:**
1. *"Your map could be 25 m off. Doesn't that eat your budget?"*
   Up to 42–58 m nominal [P]. But we measure the offset at the pad before departure and carry it as a state. And if home is defined visually, it cancels at home.
2. *"How much data do you carry?"*
   Corridor only. Exact storage depends on resolution and the number of seasons (NV; round 2).

---

### D7: Operating envelope

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **(a) Day primary, night extension** | Suite B for day; Suite C (thermal on an encoder mount) as an extension with its own budget | Matches the evidence: day budget 33–58 m; thermal geo-localization shown on real night flights (7 m) [S:R66] | Two configurations | [S:R66] |
| **(b) Day and night from the start** | Suite C baseline | Matches the FOD-task signal (NV) | +0.15 kg; thermal-to-day-ortho matching is less mature; night budget 53–80 m | [E] |
| **(c) Day only** | Suite B | Simplest | Ignores a likely customer need | [E] |
| **(d) Day + twilight** | Day plus low-sun periods | Polarization compass works best at low sun [S:R31] | Narrow window | [S:R31] |
| **(e) Day nav + night safe-return only** | No night budget claim; degraded return | Honest, cheap | Not a full night capability | [E] |
| **Wind and altitude limits** (applies to all) | State a wind limit and a nominal altitude | Makes the budget conditional and honest | Restricts operations | [S:R84] |

**Recommendation: (a) day primary with a night extension.** Explicit assumptions:
- **Wind ≤ about 5 m/s** for an 18 m/s ground speed. At 5 m/s the upwind airspeed is 23 m/s, which needs about 36° of pitch for the better test airframe and more than 45° for the other [P, scaled from S:R84; NV for the real airframe].
- **Nominal altitude 300 m:** GRF-500 margin, 346 m footprint, 0.24 m ground resolution [P:C6].
- **Daylight with sun elevation above X°** for camera contrast (X set in round 5).

**Rationale.**
- The day budget is supported by the sensor evidence. The night budget rests on less mature cross-modal matching.
- Presenting night as a scoped extension, with its own budget and the encoder-mount design, shows awareness of the company's night interest without over-claiming.
- The wind limit is a physics consequence (a 10 m/s headwind is probably infeasible [S:R84]), so it must be stated, not hidden.

**What would change it:**
- The company confirms night is mandatory. Then (b).
- Measured airframe pitch is lower than the test-quad data. Then raise the wind limit.

**Likely interviewer questions:**
1. *"Why not night?"*
   Night is designed (Suite C, encoder-mounted thermal) and budgeted (53–80 m), but thermal-to-daytime-ortho matching is less proven. So we claim day and scope night as a validated extension.
2. *"What wind can you handle?"*
   It's a ground-speed problem before it's a navigation problem. Holding 18 m/s into 10 m/s of wind needs 28 m/s airspeed, beyond what comparable quads reach at 45° of pitch [S:R84]. We state about 5 m/s and re-plan speed above that.

---

### D8: Mission procedure (initialisation, route, return, contingency philosophy)

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **Init A: trust ground GNSS** | Take position and heading from GNSS at the pad | Easy | Spoofing is in scope, so it may already be wrong | brief |
| **Init B: surveyed pad + surveyed azimuth**, with GNSS only as a cross-check | Known coordinates; heading from an alignment mark or optical sighting; the 5-min static gyro calibration (independent of heading, §3.4) | Spoof-proof; heading ≤0.3–0.5° achievable [E] | Needs a survey and procedure | [E], [P §3.4] |
| **Init C: + pre-departure circuit over home** | Climb, fly a small loop, collect map fixes and the map offset m before departing | Measures m and refines heading (0.3° over long baselines [P:C13]) | Costs about 1–2 min of a 20-min mission | [E] |
| **Route: fixed vs fixability-optimised** | Plan the route over texture, roads and villages; minimise water; put a fix opportunity before each waypoint | Raises fix availability, the single point of failure | Constrains the route; needs a fixability map (a by-product of D5/D6) | [E] |
| **Return: free route vs retrace outbound (teach-and-repeat)** | Retrace: store outbound keyframes and match against them on return | Same-day map, no season gap; known-good fix locations | Inherits outbound errors; no new coverage | [E] |
| **Contingency philosophy** | "Degrade toward the known": continue on VIO → retrace known keyframes → climb to widen the footprint → loiter → land safely; *never* RTL on an untrusted position | Prevents a confident flight to a wrong "home" | Mission may abort | [E] (ladder in round 3) |

**Recommendation:**
- **Init:** B + C.
  - Surveyed pad and azimuth; ground GNSS used only as a spoof cross-check (a mismatch is an alarm).
  - 5-min static gyro calibration.
  - A short pre-departure circuit over home to measure the map offset and confirm heading.
  - Home-anchor images taken by the level camera.
- **Route:** fixability-optimised, with a fix opportunity at or just before each waypoint.
- **Return:** retrace the outbound path (teach-and-repeat against outbound keyframes), plus home-anchor matching for the final approach.
- **Philosophy:** "degrade toward the known."

**Rationale.**
- Take-off heading is the #2 budget driver, and ground GNSS can't be trusted under spoofing. A surveyed procedure removes both problems and costs only setup time. The calibration doesn't depend on heading (§3.4), so the procedure isn't circular.
- The pre-departure circuit measures the map offset and heading before the vehicle commits to the route.
- A route planned for fixability attacks the single point of failure directly.
- Retracing outbound converts the return into same-day matching, and makes home cancellation of constant errors explicit.
- "Never RTL on an untrusted position" is the key safety principle for round 3.

**What would change it:**
- No survey is possible. Then use dual-antenna GNSS cross-checked by a pre-departure circuit (C) as primary.
- The mission requires a different return route. Then the full corridor map is needed for both legs.

**Likely interviewer questions:**
1. *"How do you know heading at take-off if GNSS might be spoofed?"*
   A surveyed azimuth or optical sighting, confirmed by a short circuit of map fixes over home. GNSS is only a cross-check, and disagreement means a spoof alarm.
2. *"Isn't the 5-min calibration circular, if it needs heading?"*
   No. The yaw-relevant bias uses the vertical Earth-rate component, which doesn't depend on heading. A 0.5° heading error costs only 0.125 °/h on the horizontal axes, about 0.04° over the flight [P].
3. *"Why retrace the outbound path?"*
   The return then matches same-day imagery, with no season gap, at locations already shown to give good fixes. Constant errors also cancel at home by construction.

---

## 5. One-page summary of recommendations

| # | Decision | Recommendation | Key reason |
|---|---|---|---|
| D1 | Flight controller | **ArduPilot 4.7** target; FC-agnostic companion adapter; PX4 as second target | Verified `ODOMETRY` quality and `reset_counter`, source-set switching, native GRF-500 [S:A6, R72, R73] |
| D2 | Fusion topology | **Hybrid:** companion navigation filter (Epson IMU) → one `ODOMETRY` stream; FC fuses it with its own IMU and baro for control; explicit no-double-fusion rules | Navigation intelligence where it can be expressed; control on proven code |
| D3 | Estimator | **Loosely coupled ES-EKF + fix hypothesis manager**; MSCKF + range VIO; particle filter only for re-acquisition | Explainable; a bad match can't poison VIO; multi-modality where it matters |
| D4 | Fix and search | **(x, y, ψ) + covariance** via nadir-rectified homography; 3σ window; corridor retrieval fallback | Observes VIO's unobservable directions; recovers after gaps |
| D5 | DL centrepiece | **One pipeline:** DINOv2 retrieval → LightGlue/RoMa → RANSAC → NLL covariance → conformal/ensemble calibration | Robustness and honesty together; claims scoped |
| D6 | Map | **Multi-date corridor stack** + COP-DEM + retrieval index; map offset measured at the pad as a state; outbound keyframes | The map offset can equal σ_fix; seasons |
| D7 | Envelope | **Day primary + night extension;** wind ≤ about 5 m/s; 300 m nominal | Evidence-backed day budget; physics-limited wind |
| D8 | Procedure | **Surveyed pad and azimuth + 5-min calibration + pre-departure circuit;** fixability-optimised route; **retrace outbound;** "degrade toward the known" | Spoof-proof initialisation; attacks the single point of failure |

**Budget after corrections (Suite B):**
- Nominal: 33–53 m (m = 0), up to 42–58 m (m = 25 m).
- No-fix: 115–157 m, unaffected by m.
- Sensitivity to r: tolerable up to about 3 % with fixes every ≤3 km.

---

## 6. Block diagram (rates are design targets [E] unless tagged)

```mermaid
flowchart LR
  subgraph Sensors
    CAM1["Main GS camera (pre-tilted)\n~20 Hz, HW-triggered [E]"]
    CAM2["Backup GS camera (level)\n~5–10 Hz [E]"]
    IMU["Epson M-G370 tactical IMU\nup to 2 kSps, ext. trigger [S:R3]\nused ~200–400 Hz [E]"]
    LRF1["GRF-500 LRF\n0.5–10 Hz, UART/I2C [S:R23]"]
    LRF2["1535 nm LRF\n1–10 Hz, UART [S:R25]"]
    MAP[("Preloaded corridor map:\nmulti-date ortho + COP-DEM\n+ retrieval index + outbound keyframes")]
  end

  subgraph Companion["Jetson Orin NX (companion)"]
    VIO["MSCKF-class VIO + range update\n20 Hz [E]"]
    DL["DL map matcher: retrieval → LightGlue/RoMa\n→ RANSAC (x,y,ψ) + calibrated cov\n0.1–1 Hz [E, NV on Orin]"]
    HM["Fix hypothesis manager\n(≥2 consistent fixes + χ² gate)"]
    PF["Particle-filter re-acquisition\n(only when lost)"]
    EKF["Navigation ES-EKF\nIMU propagation 200 Hz [E]\nstates incl. gyro bias, g-sens, map offset m"]
    INT["Integrity monitor (round 3)"]
    ADP["FC adapter (ArduPilot / PX4)"]
  end

  subgraph FC["Flight controller (ArduPilot 4.7 EKF3)"]
    EKF3["EKF3: source set 1 =\nPOSXY/VELXY/YAW: ExternalNav\nPOSZ: Baro [S:R72]"]
    FCS["FC IMU, baro, mag (mag: monitor only)"]
    CTRL["Position / attitude control"]
  end

  GNSS["GNSS receiver\n(NOT in any source set; spoof monitor only)"]

  CAM1 --> VIO
  CAM1 --> DL
  CAM2 --> DL
  IMU --> VIO
  IMU --> EKF
  LRF1 --> VIO
  LRF2 --> VIO
  MAP --> DL
  VIO -->|"relative pose + cov, 20 Hz"| EKF
  DL --> HM
  HM -->|"accepted (x,y,ψ)+cov"| EKF
  HM -->|"lost / repeated rejects"| PF
  PF --> HM
  EKF --> INT
  INT --> ADP
  ADP -->|"MAVLink ODOMETRY ≥4 Hz req. [S:A6];\ndesign 30 Hz, pose_covariance,\nreset_counter, quality [S:A5, A6]"| EKF3
  ADP -->|"DISTANCE_SENSOR (forwarded LRF) [S:A5]"| EKF3
  FCS --> EKF3
  EKF3 --> CTRL
  EKF3 -->|"attitude/status for monitoring (msg names NV)"| INT
  GNSS -.->|"raw fix, monitor only"| INT
```

**PX4 variant (round 2):** the adapter sends `VehicleOdometry` (local; 30–50 Hz recommended [S:A4]) plus `AuxGlobalPosition` for accepted fixes (`EKF2_AGPn_CTRL` [S:A3]), via uXRCE-DDS.

---

## 7. Left for later rounds

| Round | Items |
|---|---|
| **2: FC integration** | Exact message mapping and frames; `reset_counter` vs separate global channel; EKF origin setting without GPS (required by ArduPilot [S:A6]); fix latency and delay compensation (0.2–1 s = 3.6–18 m at 18 m/s [P]); GNSS receiver handling; FC heading-source and magnetometer config; Orin compute scheduling; storage size of the corridor map |
| **3: Integrity and response** | Detection metrics (innovation χ², NEES, VIO–rangefinder–baro consistency, fix age and distance, DL quality); thresholds; the full response ladder; camera and rangefinder arbitration; mapping companion covariance to ArduPilot's scalar trust level |
| **4: Estimator pseudocode** | State vector (pose, velocity, gyro and accel bias, g-sensitivity residual, map offset m, rangefinder bias); error-state propagation and update; hypothesis-manager and particle-filter re-acquisition pseudocode |
| **5: Testing** | Measure r (the most important unknown, §3.2); replay of GNSS-truth logs with GNSS withheld; SITL with rendered imagery; HITL; season-holdout evaluation of the DL matcher; spoofing in software before any sanctioned jamming range |

---

## 8. Sources used in this round

| Tag | Title | URL |
|---|---|---|
| A1 | PX4 docs: AuxGlobalPosition (uORB message) | https://docs.px4.io/main/en/msg_docs/AuxGlobalPosition.html |
| A3 | PX4 docs: PX4 ROS 2 Navigation Interface | https://docs.px4.io/main/en/ros2/px4_ros2_navigation_interface.html |
| A4 | PX4 docs: Using Vision or Motion Capture Systems for Position Estimation | https://docs.px4.io/main/en/ros/external_position_estimation.html |
| A5 | MAVLink Common Message Set (ODOMETRY #331, GPS_INPUT #232, DISTANCE_SENSOR #132) | https://mavlink.io/en/messages/common.html |
| A6 | ArduPilot Dev docs: Non-GPS Position Estimation | https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html |
| A7 | Keetha et al., "AnyLoc: Towards Universal Visual Place Recognition" (DINOv2-based), arXiv 2308.00688 | https://arxiv.org/html/2308.00688 |
| A8 | Edstedt et al., "RoMa: Robust Dense Feature Matching", arXiv 2305.15404 | https://arxiv.org/html/2305.15404 |
| A9 | "Profiling Near-Surface Winds on Mars Using Attitude Data from Mars 2020 Ingenuity" (MAVeN drift figures), arXiv 2410.19132 [S-summ] | https://arxiv.org/pdf/2410.19132 |
| A10 | Lindenberger, Sarlin, Pollefeys, "LightGlue: Local Feature Matching at Light Speed", ICCV 2023, arXiv 2306.13643 | https://arxiv.org/abs/2306.13643 |
| R3 | Epson M-G370PDS0 brief sheet | https://www.epsondevice.com/sensing/en/pdf/m-g370pds0_briefsheet_e_rev20230630.pdf |
| R31 | Ma et al., "An Evaluation of Skylight Polarization Patterns for Navigation", Sensors 2015 | https://pmc.ncbi.nlm.nih.gov/articles/PMC4435192/ |
| R60 | Delaune et al., "Range-Visual-Inertial Odometry" | https://arxiv.org/html/2103.15215 |
| R61 | Spagnolo et al., "Evaluation of Monocular SLAM Systems on High-Altitude Nadir UAV Footage" | https://arxiv.org/html/2608.18632 |
| R64 | Li et al., zero-shot matcher + particle filter (abstract) | https://link.springer.com/article/10.1186/s43020-026-00232-w |
| R65 | SatLoc dataset paper | https://doi.org/10.3390/rs17173048 |
| R66 | Xiao & Loianno, UASTHN, arXiv 2502.01035 | https://arxiv.org/abs/2502.01035 |
| R67 | DST Geospatial Guidelines 2021 | https://dst.gov.in/sites/default/files/Final%20Approved%20Guidelines%20on%20Geospatial%20Data.pdf |
| R68 | NRSC Cartosat-3 guide [S-summ, NV] | https://bhoonidhi.nrsc.gov.in/bhoonidhi_resources/help/UIM2024/11-UIM2024_C3_Products.pdf |
| R69 | Copernicus DEM | https://dataspace.copernicus.eu/explore-data/data-collections/copernicus-contributing-missions/collections-description/COP-DEM |
| R72 | ArduPilot docs: EKF Source Selection and Switching | https://ardupilot.org/copter/docs/common-ekf-sources.html |
| R73 | ArduPilot docs: LightWare GRF250/GRF500; PX4 docs: GRF lidar | https://ardupilot.org/copter/docs/common-lightware-grf250-lidar.html ; https://docs.px4.io/main/en/sensor/grf_lidar |
| R84 | Theys & De Schutter 2020, forward flight tests of a quadcopter | https://journals.sagepub.com/doi/full/10.1177/1756829320923565 |

**Not verified:**
- The Kempf et al. 2026 paper.
- PX4 `EKF2_AGP*` parameter-reference entries.
- Whether `AuxGlobalPosition` is reachable over MAVLink.
- Orin NX inference rates for DINOv2, RoMa and LightGlue.
- Indian aerosol levels.
- The FOD-task night requirement.
- Storage size of the map corridor.
