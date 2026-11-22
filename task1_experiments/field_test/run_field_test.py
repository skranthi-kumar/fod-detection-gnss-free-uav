"""Field test on real phone photos (Task1_field_photos.zip, 22 Nov 2026).

Frame selection (fixed before scoring):
  keep  : straight-down frames at ~1.5 m and ~1.0 m (A1-A20, B1-B6, B9-B18, C3, C4) = 38 frames
  drop  : angled / wide (B7, B8, C1, C2) and 0.5 m close-ups (B19, B20, C5, C6, C7): not the rig's geometry
Body parts / footwear / tape are outside the region of interest (ROI rectangles below, image fractions x0,y0,x1,y1);
the rig never images a person, so these regions are excluded rather than dropping the frame.
Scale: every frame resized to the rig's 0.548 mm/px (A17 tape: 0.51-0.58 mm/px at ~1.5 m -> factor 1.0;
~1.0 m -> 0.548 x 1.0/1.5 = 0.365 mm/px -> factor 0.667). Heights are estimates (photo_index.csv).
Detection: 300 x 300 px tiles (40 px overlap) inside the ROI, imgsz 320, conf 0.25, then cross-tile NMS (IoU 0.5).
Models: day detector (YOLO11s, FOD-A) and the X6 student YOLO11n-P2 (labels only).
Usage: python run_field_test.py [--upscale 2]   (upscale = extra test-time zoom of the rig-scale image)
"""
import csv
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import torch
import torchvision
from ultralytics import YOLO

HERE = Path(__file__).resolve().parent
NE = HERE.parent
sys.path.insert(0, str(NE / 'experiments'))   # the X6 student was saved with common.DistillDetectionModel
import common  # noqa: E402,F401
MODELS = {'day_model_YOLO11s': NE / 'models/day_detector_best.pt',
          'student_YOLO11n_P2': NE / 'models/student_yolo11n_p2.pt'}
DROP = {'B7', 'B8', 'C1', 'C2', 'B19', 'B20', 'C5', 'C6', 'C7'}
ROI = {  # pavement-only region (fractions of width/height of the ORIGINAL frame)
    'A10': (0, 0, 0.74, 0.72), 'A12': (0.08, 0, 0.78, 1), 'A14': (0, 0, 0.78, 1), 'A15': (0, 0, 0.78, 1),
    'A17': (0, 0, 0.68, 1), 'A18': (0, 0, 0.68, 1), 'A19': (0, 0, 1, 0.62), 'A20': (0, 0, 1, 0.62),
    'B1': (0, 0, 1, 0.95), 'B2': (0, 0, 1, 0.95), 'B9': (0, 0.22, 1, 1), 'B11': (0, 0.12, 1, 1),
    'B13': (0, 0.17, 1, 1), 'B16': (0, 0, 0.75, 1), 'B18': (0, 0.15, 1, 1), 'C3': (0, 0, 0.6, 1), 'C4': (0, 0, 0.6, 1)}
TILE, OVL, CONF = 300, 40, 0.10   # store down to 0.10; the operating threshold is chosen on dev frames A1-A20
MM_PX = 0.548
UP = float(sys.argv[sys.argv.index('--upscale') + 1]) if '--upscale' in sys.argv else 1.0
dev = 'mps' if torch.backends.mps.is_available() else 'cpu'
OUT = HERE / f'out_up{UP:g}'; (OUT / 'vis').mkdir(parents=True, exist_ok=True)


def scale_for(height):
    return 1.0 if '1.5' in height else (1.0 / 1.5 if '1.0' in height else None)


def tiles(h, w):
    st = TILE - OVL
    ys = list(range(0, max(h - TILE, 0) + 1, st)); xs = list(range(0, max(w - TILE, 0) + 1, st))
    if ys[-1] + TILE < h: ys.append(h - TILE)
    if xs[-1] + TILE < w: xs.append(w - TILE)
    return [(x, y) for y in ys for x in xs]


rows = [r for r in csv.DictReader(open(HERE / 'photo_index.csv')) if r['frame'] not in DROP]
models = {k: YOLO(str(v)) for k, v in MODELS.items()}
results = {}
for r in rows:
    f = r['frame']; img = cv2.imread(str(HERE / r['file']))
    H, W = img.shape[:2]
    x0, y0, x1, y1 = ROI.get(f, (0, 0, 1, 1))
    roi = img[int(y0 * H):int(y1 * H), int(x0 * W):int(x1 * W)]
    s = scale_for(r['height']) * UP
    roi = cv2.resize(roi, None, fx=s, fy=s, interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_CUBIC)
    h, w = roi.shape[:2]
    area_m2 = (h / UP * MM_PX / 1000) * (w / UP * MM_PX / 1000)
    pos = tiles(h, w)
    crops = [roi[y:y + TILE, x:x + TILE] for x, y in pos]
    results[f] = dict(surface=r['surface'], height=r['height'], content=r['content'], roi=[x0, y0, x1, y1],
                      scale=s, roi_px=[w, h], area_m2=area_m2, n_tiles=len(crops), dets={})
    for name, m in models.items():
        boxes, scores = [], []
        for i in range(0, len(crops), 64):
            for (x, y), res in zip(pos[i:i + 64], m.predict(crops[i:i + 64], imgsz=320, conf=CONF, device=dev, verbose=False)):
                b = res.boxes.xyxy.cpu().numpy(); b[:, [0, 2]] += x; b[:, [1, 3]] += y
                boxes.append(b); scores.append(res.boxes.conf.cpu().numpy())
        b = np.concatenate(boxes) if boxes else np.zeros((0, 4)); sc = np.concatenate(scores) if scores else np.zeros(0)
        keep = torchvision.ops.nms(torch.tensor(b).float(), torch.tensor(sc).float(), 0.5).numpy() if len(b) else []
        b, sc = b[keep], sc[keep]
        # size filter (fixed before scoring): a box spanning > 80% of a 300 px tile is a whole-tile response, not small FOD
        side = np.maximum(b[:, 2] - b[:, 0], b[:, 3] - b[:, 1]) if len(b) else np.zeros(0)
        ok = side <= 0.8 * TILE
        results[f].setdefault('n_whole_tile_dropped', {})[name] = int((~ok).sum())
        b, sc = b[ok], sc[ok]
        # boxes back to ORIGINAL frame coordinates for review
        bo = b / s; bo[:, [0, 2]] += x0 * W; bo[:, [1, 3]] += y0 * H
        results[f]['dets'][name] = [dict(box=[round(float(v), 1) for v in bb], conf=round(float(c), 3),
                                         size_mm=round(float(max(bb[2] - bb[0], bb[3] - bb[1]) * MM_PX * scale_for(r['height'])), 1))
                                    for bb, c in zip(bo, sc)]
        # visual: ROI outline + numbered boxes on a downsized original
        vis = img.copy(); cv2.rectangle(vis, (int(x0 * W), int(y0 * H)), (int(x1 * W) - 1, int(y1 * H) - 1), (255, 255, 0), 6)
        for k, (bb, c) in enumerate(zip(bo, sc)):
            p1, p2 = (int(bb[0]) - 6, int(bb[1]) - 6), (int(bb[2]) + 6, int(bb[3]) + 6)
            if c < 0.25: continue
            cv2.rectangle(vis, p1, p2, (0, 0, 255), 5)
            cv2.putText(vis, f'{k}:{c:.2f}', (p1[0], max(p1[1] - 8, 30)), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 255), 4)
        cv2.imwrite(str(OUT / 'vis' / f'{f}_{name}.jpg'), cv2.resize(vis, None, fx=0.45, fy=0.45), [cv2.IMWRITE_JPEG_QUALITY, 80])
    print(f, r['height'], f"area {area_m2:.2f} m2", {k: len(v) for k, v in results[f]['dets'].items()}, flush=True)
json.dump(dict(settings=dict(tile=TILE, overlap=OVL, conf=CONF, upscale=UP, mm_per_px=MM_PX, dropped=sorted(DROP)),
               frames=results), open(OUT / 'detections.json', 'w'), indent=1)
