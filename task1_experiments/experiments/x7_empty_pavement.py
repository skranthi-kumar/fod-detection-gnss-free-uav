"""X7 - False alarms on real empty pavement (needs your own photos; NOT RUN until they exist).

Put 200-500 top-down photos of EMPTY asphalt / concrete (fixed camera height) in a folder, then run:
    python x7_empty_pavement.py <photo dir> [--mm-per-px 0.5] [--student <path to X6 student last.pt>]
The detector was trained on 300 x 300 px FOD-A crops, so each photo is cut into 300 x 300 px tiles at native
resolution (no resizing) and every tile is run at imgsz 320, conf 0.25. Every detection is a false alarm.
Reports false alarms per image, per tile and (with --mm-per-px) per square metre, each with a 95% CI
(Clopper-Pearson on the fraction of tiles with >= 1 alarm; exact Poisson CI on the alarm count).
Also reports clean-texture statistics per photo (linear-light grey: mean, std, coefficient of variation),
which can replace the [Assumption] texture parameters in X2.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
from scipy.stats import chi2
from ultralytics import YOLO

import common as c

ap = argparse.ArgumentParser()
ap.add_argument('photos'); ap.add_argument('--mm-per-px', type=float, default=None); ap.add_argument('--student', default=None)
a = ap.parse_args()
paths = sorted(p for p in Path(a.photos).iterdir() if p.suffix.lower() in ('.jpg', '.jpeg', '.png'))
assert paths, 'no photos found'


def poisson_ci(k, alpha=0.05):
    lo = 0.0 if k == 0 else chi2.ppf(alpha / 2, 2 * k) / 2
    return lo, chi2.ppf(1 - alpha / 2, 2 * k + 2) / 2


def tiles(img, t=300):
    h, w = img.shape[:2]
    return [img[y:y + t, x:x + t] for y in range(0, h - t + 1, t) for x in range(0, w - t + 1, t)]


models = {'day_model': YOLO(str(c.DAY_WEIGHTS))}
if a.student:
    models['student'] = YOLO(a.student)
texture, res = [], {}
for p in paths:
    g = c.srgb_to_linear(cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2GRAY) / 255.0)
    texture.append(dict(photo=p.name, mean=float(g.mean()), std=float(g.std()), cv=float(g.std() / g.mean())))
for name, m in models.items():
    n_alarm = n_tiles = tiles_hit = 0; area_m2 = 0.0
    for p in paths:
        img = cv2.imread(str(p)); ts = tiles(img); n_tiles += len(ts)
        if a.mm_per_px:
            area_m2 += len(ts) * (300 * a.mm_per_px / 1000) ** 2
        for r in m.predict(ts, imgsz=c.IMGSZ, conf=c.CONF, device=c.device(), verbose=False):
            k = len(r.boxes); n_alarm += k; tiles_hit += int(k > 0)
    lo, hi = poisson_ci(n_alarm)
    out = dict(photos=len(paths), tiles=n_tiles, false_alarms=n_alarm, per_image=n_alarm / len(paths),
               per_image_ci95=[lo / len(paths), hi / len(paths)], tiles_with_alarm=c.prop(tiles_hit, n_tiles))
    if a.mm_per_px:
        out.update(area_m2=area_m2, per_m2=n_alarm / area_m2, per_m2_ci95=[lo / area_m2, hi / area_m2])
    res[name] = out
    print(name, out)
cv = np.array([t['cv'] for t in texture])
c.save_json('x7_empty_pavement', dict(results=res, texture_per_photo=texture,
                                      texture_summary=dict(cv_median=float(np.median(cv)), cv_p90=float(np.percentile(cv, 90)))))
