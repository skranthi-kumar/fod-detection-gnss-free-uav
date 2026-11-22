# Field test: FOD-A models on real top-down asphalt photos (22 Nov 2026)

**Result:** at the rig's 0.548 mm/px, the best model finds **9 of 37 seeded objects (24%, 95% CI 12–41%)** with **2.3 false alarms per m²** at its default threshold (YOLO11n-P2 student, conf 0.25). It finds manufactured objects (nuts, rings, plastic: 9 of 18) and misses **every** small white bit and dark object (0 of 19). Models trained on FOD-A close-ups do not transfer to coarse runway-like asphalt without field training data.

## What was tested

| Item | Value |
|---|---|
| Photos | 47 phone photos (`Task1_field_photos.zip`), 1659 × 2212 px |
| Kept | 38 straight-down frames at ~1.5 m and ~1.0 m |
| Left out (rig geometry mismatch) | Angled/wide B7, B8, C1, C2; 0.5 m close-ups B19, B20, C5–C7 |
| Body parts, sandals, tape | Masked out with a fixed region of interest per frame (the rig never images a person) |
| Scale | Every frame resized to 0.548 mm/px (1.5 m: ×1.0; 1.0 m: ×0.667; heights are estimates) |
| Detection | 300 px tiles, 40 px overlap, 320 px inference, cross-tile NMS; boxes wider than 80% of a tile dropped (whole-tile responses, not small FOD) |
| Models | Day detector YOLO11s and the X6 student YOLO11n-P2; no retraining on field photos |
| Ground truth | Marked by eye on gridded frames before scoring: **37 seeded objects** on test (B1–B18, empty C3–C4) and 7 on dev (A12–A20). Ambiguous natural debris (white crumb patches, blue flecks) is ignored, neither hit nor false alarm |
| Not scored | Concrete gutter A1–A11 (dozens of tiny crumbs per frame, too ambiguous to mark reliably) |

## Results on test frames (B, C), student YOLO11n-P2, zoom ×1, conf 0.25

| Condition | Recall (95% CI) | False alarms per m² (95% CI) |
|---|---|---|
| Shadow (B1, B2) | 1/8 (0–53%) | 1.4 (0.3–4.2) |
| Sun, 1.5 m (B3–B6, B9) | 1/13 (0–36%) | 2.7 (1.5–4.5) |
| Sun, 1.0 m (B10–B18) | 7/16 (20–70%) | 2.7 (1.3–4.8) |
| Empty (C3, C4) | — | 0.8 (0.0–4.2) |
| **All test** | **9/37 = 24% (12–41%)** | **2.3 (1.5–3.3)** over 12.75 m² |

By object type: nut 2/2 · ring 3/3 · white plastic 3/8 · key head 1/5 · small white bits 0/6 · dark bits and dark objects 0/13.
The day model (YOLO11s, no P2 head) finds 1/37 at the same setting.

## The pre-declared selection rule did not help

The rule fixed before scoring was: pick the model, zoom (×1, ×2, ×3) and confidence with the highest dev recall at ≤ 2 false alarms per m². It chose the day model at conf 0.45: dev 5/7, test **0/37**.
The dev set had only 7 objects on smoother grey asphalt, too few and too different to choose settings. The default setting above (conf 0.25 is the threshold used in every lab experiment) is reported as the headline because it was not tuned on these photos. The full grid is in `field_test_scores.json`.

**Ceiling:** no setting does well. The highest test recall at any setting is 35% (13/37), and that comes with **51 false alarms per m²** (student, zoom ×2, conf 0.10).

## What it means

1. **The FOD-A domain gap is large.** FOD-A objects are close-ups on smooth surfaces. On coarse asphalt the models recognise only objects that look like FOD-A items: hardware and plastic.
2. **Dark and small objects need field training data.** 0 of 19 were found, the same stone-texture problem seen in X2.
3. **The P2 head matters here too.** The student finds 9/37 vs 1/37 for the day model, in line with X6.
4. **Next step:** label about 200–500 field frames at rig scale (boxes, including empty and shadow frames), fine-tune the student, and re-test on a held-out set of frames.

## Limitations

- Phone photos, not the rig camera; heights and scale are estimated (tape in A17: 0.51–0.58 mm/px).
- Ground truth was marked by one person by eye; faint dark specks may be missed or mislabelled.
- Small sample: 37 test objects and 12.75 m² of test pavement, so CIs are wide.
- Region-of-interest rectangles were set by eye and remove some pavement near feet and sandals.

Files: `run_field_test.py` (detection), `score_field_test.py` (ground truth and scoring), `out_up{1,2,3}/` (detections and annotated frames), `field_test_scores.json`, `field_test_default_setting.json`.
