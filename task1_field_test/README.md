# Task 1 field test

| Script | What it does | Output |
| --- | --- | --- |
| `scale.py` | texture-scale estimate per frame | `scale.json` |
| `analyse.py` | FOD-like spot density per m² at the rig's 0.548 mm/px | `results.json` |
| `strap.py`, `chips.py` | tape/object crops used for the scale check | `strap.json`, `chips.json` |
| `top.py`, `figs.py` | figures (montage, overview, candidates, binning) | `../figures/` |

Photos are read from `../data/field_photos/` through `common.py`, which maps the original
upload id stored in `scale.json` to the frame file (see `../data/photo_index.csv`).
Run scripts from this folder.
