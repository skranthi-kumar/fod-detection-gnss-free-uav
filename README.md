# Zoid Technologies — Deep Learning Engineer (Vision): Technical Assignment

**Candidate:** S. Kranthi Kumar Chowdary · **Submitted:** 22 November 2026

This repository holds the code, data and figures for the technical assignment.

| Task | Topic | Status in this repo |
| --- | --- | --- |
| 1 (compulsory) | Vehicle-mounted FOD detection, classification and prioritisation | Field test code + 47 photos, rig and AI-architecture diagrams |
| 2 (compulsory) | Night-time FOD detection | Night rig, timing and compute diagrams |
| 4 (primary) | GNSS-independent navigation for a small UAV | Payload, architecture and estimator/integrity diagrams; pseudocode in `task4_navigation/design_notes/` |
| 3 (additional) | Pixel → latitude/longitude | `pixel_to_latlon.py` reference implementation + tests |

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

# Task 3: reproduce the worked example from the brief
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

Shared for the purpose of the Zoid Technologies hiring assessment.
