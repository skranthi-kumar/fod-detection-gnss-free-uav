# Runway Debris (FOD) Detection & GNSS-Free UAV Navigation

Design studies with experiments for two defence / airfield vision problems:
**(1)** detecting foreign-object debris down to 3 mm from a moving vehicle, by day and at night, and
**(2)** navigating a small UAV for 10 km without GNSS.

| | |
|---|---|
| **Problem** | 3 mm debris on textured asphalt at 0.548 mm/px, at night; and UAV position error without satellite navigation |
| **What I built** | 7 pre-registered detection experiments on FOD-A (YOLO11 + stride-4 P2 head, distillation, light-level and colour simulations), a real-road field test with 47 photos I captured, a pixel → lat/lon geolocation module with tests, and an error-budget model for GNSS-free navigation |
| **Result** | A YOLO11n-P2 beats a YOLO11s by **+8.5 recall points** on objects ≤ 8 px (89.0 % vs 79.9 %, n = 10,048, McNemar p ≈ 10⁻¹⁷¹) at about half the compute; field test found every metal nut and ring with < 1 false alarm per m²; navigation model gives **33–58 m** error at the 10 km waypoint |
| **Rigour** | Found that FOD-A's official split leaks neighbouring frames into test (93.8 % of test images) and re-split by frame blocks; exact Clopper–Pearson intervals; bugs logged, not hidden |
| **Stack** | PyTorch · Ultralytics YOLO11 · OpenCV · SciPy · Graphviz |

| Part | Topic | In this repo |
| --- | --- | --- |
| Detection | Vehicle-mounted FOD detection, classification and prioritisation | Field-test code + 47 photos, rig and AI-architecture diagrams, experiments X1–X7 |
| Night | Night-time FOD detection | Night rig, timing and compute diagrams; light-level experiment X3 |
| Navigation | GNSS-independent navigation for a small UAV | Payload, architecture, estimator/integrity diagrams; pseudocode in `task4_navigation/design_notes/` |
| Geolocation | Pixel → latitude/longitude | `pixel_to_latlon.py` reference implementation + tests |

Detailed findings: [`task1_experiments/README.md`](task1_experiments/README.md).

## Repository layout

```
data/field_photos/      47 original road photos (A1–A20, B1–B20, C1–C7)
data/photo_index.csv    frame, surface, capture height, angle, contents, original file
task1_field_test/       scale estimate, FOD-like spot analysis, figure scripts, results
task1_experiments/      FOD-A experiments X1–X7, trained models, logs, real-photo field test
                        (own requirements.txt: torch + ultralytics; see folder README)
task3_geolocation/      pixel_to_latlon.py + pytest checks of the worked example
task4_navigation/       calcs/ error-budget and sensitivity scripts, design_notes/ per-round notes
diagrams/               scripts that draw every rig, architecture and flowchart figure
figures/                all generated figures
```

## Quick start

```bash
pip install -r requirements.txt

# Task 3: reproduce the worked example
cd task3_geolocation
python pixel_to_latlon.py        # FOD at 15.384523552 N, 73.832856025 E
python -m pytest -q              # 4 passed

# Task 1: re-run the field-photo analysis (writes results.json)
cd ../task1_field_test
python analyse.py

# Figures (needs graphviz for the .dot flowcharts)
cd ../diagrams
python rig.py && python night.py && python t34.py && python wf.py
dot -Tpng -Gdpi=130 t1.dot -o ../figures/t1_ai_flow.png

# Task 4: modelled 33–58 m at the 10 km waypoint
cd ../task4_navigation/calcs
python calcs_round6_sensitivity.py

# Task 1/2 experiments (needs FOD-A for most scripts; see task1_experiments/README.md)
cd ../../task1_experiments
pip install -r requirements.txt
cd experiments && python x1_detector_flops.py
```

## Field test in one paragraph

Phone photos of a real asphalt road (plus a concrete gutter for comparison) at ~0.5, ~1.0 and
~1.5 m, straight down and angled, in sun and shade, with seeded objects (metal nuts, rings, a key)
and empty patches. A tape in frame gives 0.51–0.58 mm/px at standing height, matching the rig's
0.548 mm/px, so the 1.5 m frames are used at native scale and the others are resampled.
`task1_field_test/analyse.py` maps FOD-like spots (local contrast > k·σ, 5×5 blur) per m² at
rig scale; `figs.py` and `top.py` draw the figures.

## Licence

MIT. Photos in `data/field_photos/` were taken by the author.
