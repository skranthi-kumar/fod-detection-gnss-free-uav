# Night FOD detection: experiment results (X1–X7)

Run 21 Nov 2026. Every number below is in `logs/<experiment>.json` and can be regenerated with `experiments/x*_*.py`.
Tags: **[Measured]** = produced by these scripts · **[Physics/Math]** = derived · **[Assumption]** = chosen input, not measured.
Intervals are exact 95% Clopper–Pearson. Pass criteria were fixed before running and are applied as written.

## Summary

| Exp | Question | Result (95% CI) | Pre-set criterion | Verdict |
|---|---|---|---|---|
| X1 | How much does each lighter detector save at 1024²? | YOLOv8s-P2 100.7 GFLOPs; removing only the P5 head saves 5–7%, removing all of stride 32 saves 12–23%; 40 px overlap saves **0 tiles** (still 30 per frame) | none (measurement) | Measured. No variant failed to reduce FLOPs |
| X2 | Can a cheap gate skip empty runway? | Textured asphalt: at ≥ 99.5% object recall every gate passes **99–100%** of empty tiles in all 12 (S, C) cells | ≥ 99.5% objects kept (CI lower bound) and ≤ 30% empty tiles passed | **FAIL** (0 of 12 textured cells). Noise-only control passes in 5 of 12 |
| X3 | How much light does the unchanged day model need? | Recall 2.6% at 13 e⁻, 81.4% [80.2, 82.5] at 42 e⁻, 94.5% [93.8, 95.1] at 500 e⁻; clean 97.7% [97.2, 98.1] | Smallest S whose CI (and all larger S) contains clean recall | **No S\* in 5–500 e⁻**. The CNR rule (13 / 42 e⁻) is far too optimistic for this model |
| X4 | Does white-LED colour hurt, and does white balance fix it? | Worst shift without WB: 85.6%. After grey-world WB: 96.7% [96.1, 97.2] at every gain (−1.0 point) | Drop ≤ 2 points after WB at the worst gains | **PASS** (−1.0). Secondary check with noise at 42 e⁻: −2.3 → fail |
| X5 | How little grey data recovers recall? | Zero-shot grey 92.5% (−5.2 points); BN recalibration 94.3%; fine-tune @ 5% 93.3% [92.6, 94.0] vs scratch @ 25% 95.3% [94.6, 95.9] | Fine-tune @ 5% ≥ scratch @ 25%, or CIs overlap | **FAIL**. But fine-tuning wins clearly at 1% (94.9 vs 86.3) |
| X6 | Does a small P2 student, distilled, keep small-object recall? | ≤ 8 px: teacher 79.9% [79.1, 80.7]; distilled YOLO11n-P2 88.4% [87.7, 89.0]; labels-only 89.0% [88.4, 89.6]; FLOPs 52% of teacher | Within 2 points of teacher and ≤ 40% of teacher FLOPs | **FAIL** on FLOPs (recall part passes, +8.5 points) |
| X7 | False alarms per m² on real empty pavement | — | none (measurement) | **NOT RUN**: needs your photos |

## What it means for the design

1. **Light is the binding constraint, not the model.** [Measured, X3] The unchanged day model needs well over 100 e⁻ per pixel to stay within about 10 points of clean recall. The CNR sizing rule (13–42 e⁻) underestimates the strobe requirement for a detector that was never trained on noise. Size the strobe from data (X3) or train with noise augmentation, then re-measure.
2. **A cheap classical gate will not cut compute on real asphalt.** [Measured, X2, synthetic texture] Exposed stones (4–9 px) are the same size as 3 mm FOD. Compute savings have to come from a smaller detector, a reference-map comparison, or fewer tiles.
3. **Use a small model with a P2 head; skip distillation from a P3-only teacher.** [Measured, X6] YOLO11n-P2 beats the YOLO11s teacher by 8.5 points on ≤ 8 px objects at 52% of its FLOPs. Distillation was 0.6 points worse than labels alone (p = 0.003).
4. **White balance handles the LED colour shift.** [Measured, X4] A per-LED calibrated white balance would likely beat grey-world (untested).
5. **If a grey/NIR fallback is needed, 70 labelled images recover most of the loss.** [Measured, X5] Fine-tuning on 1% of the data takes grey recall from 92.5% to 94.9%. With 700+ images, full training from COCO catches up.

---

## X1. Real compute of lighter detector variants

**Setup.** [Measured] Models built from Ultralytics configs (no weights), 1 × 3 × 1024 × 1024 input. Two counts: conv-only (E1 method, 2 × MACs of every `nn.Conv2d`) and all ops (`torch.utils.flop_counter`). Configs marked *custom* were written for this work (`cfgs/`): Ultralytics ships no YOLO11-P2, and "no P5 head" keeps the backbone P5 stage, while "no P5 at all" removes everything at stride 32. All configs use nc = 80; the one-class detector is marginally smaller.
Night load = 246 tiles/s × GFLOPs; day load = 492 tiles/s × YOLOv8s-P2 = **49.5 TFLOP/s**.

| Model | Conv GFLOPs | All-op GFLOPs | Params (M) | Night TFLOP/s | Saving vs day | Saving vs same P2 |
|---|---|---|---|---|---|---|
| YOLOv8s | 73.2 | 73.2 | 11.17 | 18.0 | 63.7% | |
| YOLOv8s-P2 | 100.7 | 100.7 | 10.88 | 24.8 | 50.0% | |
| YOLOv8s-P2, no P5 head *(custom)* | 93.9 | 93.9 | 7.56 | 23.1 | 53.4% | 6.8% |
| YOLOv8s-P2, no P5 at all *(custom)* | 81.6 | 81.6 | 3.29 | 20.1 | 59.5% | 19.0% |
| YOLOv8n | 22.4 | 22.4 | 3.16 | 5.5 | 88.9% | |
| YOLOv8n-P2 | 44.1 | 44.1 | 3.35 | 10.8 | 78.1% | |
| YOLOv8n-P2, no P5 head *(custom)* | 41.9 | 41.9 | 2.28 | 10.3 | 79.2% | 5.0% |
| YOLOv8n-P2, no P5 at all *(custom)* | 38.8 | 38.8 | 1.21 | 9.5 | 80.7% | 12.0% |
| YOLO11s | 55.0 | 55.8 | 9.46 | 13.5 | 72.7% | |
| YOLO11s-P2 *(custom)* | 74.9 | 75.7 | 9.63 | 18.4 | 62.8% | |
| YOLO11s-P2, no P5 head *(custom)* | 69.8 | 70.6 | 7.13 | 17.2 | 65.3% | 6.8% |
| YOLO11s-P2, no P5 at all *(custom)* | 57.6 | 57.6 | 2.47 | 14.2 | 71.4% | 23.1% |
| YOLO11n | 16.6 | 17.0 | 2.62 | 4.1 | 91.8% | |
| YOLO11n-P2 *(custom)* | 28.6 | 29.0 | 2.74 | 7.0 | 85.8% | |
| YOLO11n-P2, no P5 head *(custom)* | 27.0 | 27.4 | 1.99 | 6.6 | 86.6% | 5.6% |
| YOLO11n-P2, no P5 at all *(custom)* | 24.0 | 24.0 | 0.82 | 5.9 | 88.1% | 16.1% |

- Cross-check: conv-only counts agree with Ultralytics' published 640 px figures scaled by (1024/640)² (YOLO11s 21.7 → 55.6 expected, 55.0 conv-only, 55.8 all-op). [Physics/Math] The 0.4–0.8 GFLOP gap in YOLO11 is the C2PSA attention matmuls, which the conv-only count misses.
- **Tiles** [Physics/Math]: the formula gives 13.8% extra tiles at 64 px overlap and 8.3% at 40 px, a 4.8% saving. With whole tiles on a 5320 × 4600 frame, both overlaps need **6 × 5 = 30 tiles per frame**, so the real saving is **zero**.
- Flags: none. Every no-P5 variant reduces FLOPs. Most of the saving comes from dropping the stride-32 backbone, not the head.

## X2. Cheap gate on synthetic runway texture

**Setup.** [Assumption for the scene; Measured for results] 1024² tiles at 0.548 mm/px. Binder reflectance 0.05 (±5% low-frequency). Stones: 30–50% cover, 80% 2.4–4.8 mm and 20% 1.0–2.4 mm, reflectance 0.12–0.20. Grooves (11 px wide, 69 px pitch, ×0.5 reflectance) in half the tiles. Objects: one solid 3 mm shape (5–6 px, 4× supersampled) in half the tiles, C ∈ {0.15, 0.3, 0.5}, half brighter and half darker. Sensor: Poisson + 2.3 e⁻ read noise, 9,600 e⁻ full well, 12-bit ADC.
Gates: white + black top-hat (square 9/11/13/15 px elements, 5 × 5 box, divided by the robust tile noise); local contrast over 31 px; and the same on a 2 × 2 binned image. For each gate the threshold is swept and set as high as possible while the object recall CI lower bound stays ≥ 99.5%, then empty tiles passed are counted.
1,200 object tiles per (S, C) cell and 1,200 empty tiles per S, for textured and noise-only scenes: 38,400 tiles, 29 min on 8 CPU cores.

Best gate per cell (empty tiles passed at ≥ 99.5% object recall, with CI; pass needs ≤ 30%):

| Scene | S (e⁻) | C = 0.15 | C = 0.30 | C = 0.50 |
|---|---|---|---|---|
| Textured | 13 | 99.8 [99.3, 99.9] | 99.8 [99.3, 99.9] | 99.8 [99.3, 99.9] |
| Textured | 42 | 99.5 [98.9, 99.8] | 99.5 [98.9, 99.8] | 99.8 [99.3, 99.9] |
| Textured | 100 | 99.1 [98.4, 99.5] | 99.3 [98.7, 99.7] | 99.5 [98.9, 99.8] |
| Textured | 250 | 99.6 [99.0, 99.9] | 99.6 [99.0, 99.9] | 99.2 [98.6, 99.7] |
| Noise only | 13 | 99.6 | 99.6 | 99.3 |
| Noise only | 42 | 99.7 | 96.7 | **0.6** ✅ |
| Noise only | 100 | 98.8 | **0.1** ✅ | **0.0** ✅ |
| Noise only | 250 | 35.4 | **0.0** ✅ | **0.0** ✅ |

- **Textured: fails in all 12 cells.** Grooved and ungrooved tiles behave the same (both ≈ 99–100% passed). The object rarely sets the tile's maximum response; stones do.
- **Noise only: passes once the object's contrast-to-noise is high enough** (S ≥ 42 at C = 0.5, S ≥ 100 at C = 0.3). Texture, not photon noise, is what breaks the gate.
- **Correction logged:** the first run drew some polygon "objects" as 2 px slivers (random corner angles bunched together), which made results get worse with more light. It was fixed with evenly spaced corners and an ellipse axis ratio of 0.8–1.0, then re-run. The invalid outputs are kept as `logs/x2_*_INVALID_sliver_bug.*`.
- Figure: `figures/x2_gate_empty_pass.png`.

## X3. How much light the day model needs

**Setup.** [Measured] 4,566 day test objects (Bright + Dim, clip-aware split). Each image is linearised, put through an RGGB mosaic with per-site electrons S × QE_c / 0.70 × lin_c / mean luminance (QE R 0.355, G 0.54, B 0.47), Poisson + 2.3 e⁻ read noise, 9,600 e⁻ full well, 12-bit ADC with a black-level pedestal, a fixed gain back to the original mean, bilinear demosaic, sRGB and 8 bit. The unchanged day model (YOLO11s) is then run. Noise is seeded per image, so every S level is paired on the same objects.

| S (e⁻/px) | Recall, all | Recall, ≤ 8 px (n = 167) | Precision |
|---|---|---|---|
| clean | **97.7 [97.2, 98.1]** | 100 [97.8, 100] | 92.8 |
| noise-free mosaic | 96.7 [96.2, 97.2] | 100 | 92.8 |
| 5 | 0.0 | 0.0 | 0.0 |
| 10 | 0.0 | 0.0 | 0.0 |
| 13 | 2.6 [2.1, 3.1] | 0.0 | 4.9 |
| 20 | 51.6 [50.1, 53.0] | 4.8 [2.1, 9.2] | 81.7 |
| 42 | 81.4 [80.2, 82.5] | 58.7 [50.8, 66.2] | 83.4 |
| 70 | 86.1 [85.0, 87.1] | 91.6 [86.3, 95.3] | 84.1 |
| 100 | 88.2 [87.2, 89.1] | 97.0 [93.2, 99.0] | 85.7 |
| 200 | 91.0 [90.2, 91.9] | 99.4 [96.7, 100] | 88.8 |
| 500 | 94.5 [93.8, 95.1] | 100 [97.8, 100] | 92.0 |

- **S\* does not exist in the tested range.** Even at 500 e⁻, recall is 3.2 points below clean (McNemar p = 4 × 10⁻³¹). The same holds against the noise-free mosaic reference (96.7%).
- **The CNR rule's 13 e⁻ (C = 0.3) gives 2.6% recall, and 42 e⁻ (C = 0.15) gives 81.4%.** The rule sizes light for an ideal matched detector, not for a network trained only on clean daylight images.
- The small-object subset recovers by S ≈ 70–100 e⁻, but it has only 167 objects (wide CIs). It is probably biased to high-contrast items, so read it as indicative only.
- The mosaic/demosaic step alone costs 1.0 point (p = 4 × 10⁻⁷): the day model never saw demosaic artefacts.
- Figure: `figures/x3_recall_vs_light.png`.

## X4. White-LED colour shift and white balance

**Setup.** [Assumption: gains approximate a 5,000 K phosphor LED vs daylight; real spectrum NOT VERIFIED] Linear-light gains R × {0.80, 0.90, 1.00} and B × {1.00, 1.125, 1.25}, with G fixed. Each is tested without and with grey-world white balance, and with and without X3 noise at S = 42 e⁻.

| Condition | Recall |
|---|---|
| Clean | 97.7 [97.2, 98.1] |
| Clean + grey-world WB | 96.7 [96.1, 97.2] |
| Worst shift (R 0.80, B 1.25), no WB | 85.6 [84.6, 86.6] |
| Any shift + WB (all 8 gain pairs) | 96.7 [96.1, 97.2] |
| Noise 42 e⁻ | 80.8 [79.6, 81.9] |
| Worst shift + noise, no WB | 46.6 [45.2, 48.1] |
| Worst-after-WB shift (R 0.80, B 1.00) + noise + WB | 78.4 [77.2, 79.6] |

- **PASS:** the largest drop after WB is 1.0 point (criterion ≤ 2). That 1.0 point is grey-world's own cost: it appears on unshifted images too.
- With noise at 42 e⁻ the drop after WB is 2.3 points (secondary check, fails narrowly). Grey-world on noisy images costs 1.1 points by itself.
- Strong blue boost without WB is the damaging case: −12 points clean and −34 points with noise.

## X5. Weight transfer to grey input

**Setup.** [Measured] Grey = luma, fed as 3 identical channels. This equals a 1-channel first conv with summed RGB kernels: max difference **2.5 × 10⁻⁵** on 32 real test images [Physics/Math]. BN recalibration: cumulative statistics from 500 unlabelled grey training images, no gradient steps. Fine-tune: the day model with layers 0–8 frozen. Scratch: COCO-pretrained YOLO11s, all layers trained. Nested random subsets, seed 0. Schedule for both: epochs = min(60, max(20, ⌈20 × 1,718 / n⌉)), batch 32, 320 px, last weights evaluated. Run on the Apple M5 (MPS).

| Arm | Labelled grey images | Epochs | Recall (grey test) | Precision |
|---|---|---|---|---|
| Day model, colour (reference) | — | — | 97.7 [97.2, 98.1] | 92.8 |
| Zero-shot grey | 0 | — | 92.5 [91.7, 93.3] | 88.9 |
| BN recalibration | 0 (500 unlabelled) | — | 94.3 [93.6, 95.0] | 88.5 |
| Fine-tune 1% | 69 | 60 | **94.9 [94.2, 95.5]** | 84.1 |
| Scratch 1% | 69 | 60 | 86.3 [85.3, 87.3] | 71.4 |
| Fine-tune 5% | 344 | 60 | 93.3 [92.6, 94.0] | 85.6 |
| Scratch 5% | 344 | 60 | 91.4 [90.5, 92.2] | 83.4 |
| Fine-tune 10% | 688 | 50 | 92.7 [91.9, 93.4] | 83.1 |
| Scratch 10% | 688 | 50 | 93.6 [92.9, 94.3] | 87.1 |
| Fine-tune 25% | 1,719 | 20 | 94.9 [94.3, 95.6] | 84.3 |
| Scratch 25% | 1,719 | 20 | **95.3 [94.6, 95.9]** | 87.7 |

- **Grey costs 5.2 points zero-shot** (McNemar p = 1.6 × 10⁻⁵²), confirming the "about 5 points" claim. BN recalibration alone recovers 1.8 points with no labels (p = 2.3 × 10⁻¹⁰).
- **FAIL:** fine-tune @ 5% (93.3) is below scratch @ 25% (95.3), and the CIs do not overlap.
- Fine-tuning dominates when labels are scarce (+8.6 points at 69 images). With 700+ images, full training from COCO catches up and passes it. The frozen backbone likely caps the fine-tune arm. Precision also drops after fine-tuning (84–86% vs 88.9% zero-shot).
- The fine-tune curve is not monotonic (94.9 → 93.3 → 92.7 → 94.9). The schedule gives smaller subsets more epochs, so data size and training length are confounded. This is single-seed, with no repeat runs, so treat the 1–2 point wiggles as noise.
- Figure: `figures/x5_weight_transfer.png`.

## X6. Small P2 student, with and without distillation

**Setup.** [Measured] Teacher: the day model (YOLO11s, P3–P5). Student: YOLO11n-P2 (custom config), COCO yolo11n weights transferred where layers match (297 of 593 tensors). Both arms use the same trainer code: 20 epochs on the colour training set (6,873 images), batch 32, 320 px, seed 0, AMP off. Distillation: logit KD on P3–P5 only (class BCE to teacher probabilities, weight 2; teacher-weighted KL on DFL box bins, weight 1; untuned). **Feature distillation was not implemented.** Training ran on a Kaggle Tesla T4. The trained weights were re-scored on the Apple M5 and every number matched exactly.
Small objects: E2 shrink protocol (1, 2, 3, 4, 6, 8×), pooled over objects with effective short side ≤ 8 px (n = 10,048).

| Model | GFLOPs @1024 | All objects | ≤ 8 px |
|---|---|---|---|
| Teacher YOLO11s | 55.0 | 97.7 [97.2, 98.1] | 79.9 [79.1, 80.7] |
| Student YOLO11n-P2, labels only | 28.6 | 99.2 [98.9, 99.4] | **89.0 [88.4, 89.6]** |
| Student YOLO11n-P2, distilled | 28.6 | 99.2 [98.9, 99.4] | 88.4 [87.7, 89.0] |

- **Recall part: passes by a wide margin.** The distilled student is 8.5 points *above* the teacher on ≤ 8 px objects (McNemar: 960 objects only the student finds vs 108 only the teacher finds, p = 2 × 10⁻¹⁷¹).
- **FLOPs part: fails.** The student needs 52% of the teacher's FLOPs (limit 40%), as X1 predicted before training. **Overall: FAIL.**
- Distillation hurt slightly: −0.6 points vs labels only (p = 0.003). A teacher without a P2 level has no small-object signal to pass on.

## X7. Empty-pavement false alarms

**NOT RUN.** `experiments/x7_empty_pavement.py` is ready. Give it 200–500 top-down photos of empty asphalt or concrete at a fixed height:
`python experiments/x7_empty_pavement.py <photo dir> --mm-per-px <scale> --student work/x6/runs/student_labels_only/weights/last.pt`.
It reports false alarms per image, per tile and per m² (with Poisson CIs), plus texture statistics (mean, std, CV) that can replace the X2 texture assumptions.

---

## Limitations

- **FOD-A is not runway imagery at 0.548 mm/px.** Objects are close-ups spanning tens of pixels, and only 167 day-test objects are ≤ 8 px. X3–X6 show trends and relative comparisons, not final runway performance.
- **X3 sensor model:** S is defined per FOD-A pixel. A FOD-A object integrates more pixels than a 5.5 px runway object, so in that respect X3 is optimistic. Demosaicing was bilinear; a real ISP (denoise, sharpening) is not modelled.
- **X2 texture is synthetic** [Assumption]: stone shapes, reflectances, groove darkening (×0.5) and cover fraction are not measured. Square top-hat elements were used instead of round ones, for run time.
- **Single seed, single run** for every training (X5, X6); no confidence intervals across runs. CIs cover test-set sampling only.
- **X5 schedule:** epochs vary with subset size, so data size and training length are confounded.
- **X6** distils logits only, with untuned weights (w_cls = 2, w_box = 1, T = 1).
- **Hardware:** X6 training ran on a Kaggle T4 (CUDA); everything else ran on an Apple M5 (MPS). Ultralytics 8.4.69 on both. Kaggle environment: `logs/x6_kaggle_pip_freeze.txt`.

## NOT VERIFIED

- Real runway asphalt texture statistics (X2 inputs); X7 would supply them.
- The real white-LED spectrum (X4 uses per-channel gain approximations).
- IMX540 QE and noise values: taken from the brief's EMVA figures, not re-checked against the datasheet here.
- Any result on real 3 mm FOD at 0.548 mm/px, or on real night captures from the proposed camera and strobe.
- False alarms per m² on real pavement (X7 not run).
- Whether a noise-augmented day model closes the X3 gap (not tested).

## Reproduce

```bash
cd night_experiments/experiments
python x1_detector_flops.py
python x2_cheap_gate.py            # ~30 min, 8 CPU cores
python x3_light_needed.py          # ~45 min
python x4_led_colour.py            # ~60 min
python x5_weight_transfer.py       # ~75 min on Apple M5
python x6_distillation.py          # ~65 min on a T4; skips training if work/x6/runs/*/weights/last.pt exist
```
FOD-A must be extracted to `../data/FODPascalVOCFormat-V.2.1/VOC2007` (or set `ZOID_VOC`). Day weights: `model/day_detector_best.pt`.
