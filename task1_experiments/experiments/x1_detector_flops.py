"""X1 - Real compute of lighter detector variants at 1024 x 1024 (no dataset, no weights).

Two counts per model:
  conv_gflops : same method as E1 (forward hooks on every nn.Conv2d, 2 x MACs). Ignores non-conv ops.
  all_gflops  : torch.utils.flop_counter.FlopCounterMode (counts every aten op it knows, incl. matmuls in
                YOLO11's C2PSA attention). Used as a cross-check of the conv-only count.
Tile maths for the IMX540 frame (5320 x 4600 px, 1024 px tiles), 64 vs 40 px overlap.
Usage: python x1_detector_flops.py
"""
import math

import torch
import torch.nn as nn
from torch.utils.flop_counter import FlopCounterMode
from ultralytics import YOLO

import common as c

c.seed_all()
CF = c.CFGS
MODELS = [  # (name, config, official?)
    ('YOLOv8s', 'yolov8s.yaml', True),
    ('YOLOv8s-P2', 'yolov8s-p2.yaml', True),
    ('YOLOv8s-P2, no P5 head', str(CF / 'yolov8s-p2-noP5head.yaml'), False),
    ('YOLOv8s-P2, no P5 at all', str(CF / 'yolov8s-p2-noP5.yaml'), False),
    ('YOLOv8n', 'yolov8n.yaml', True),
    ('YOLOv8n-P2', 'yolov8n-p2.yaml', True),
    ('YOLOv8n-P2, no P5 head', str(CF / 'yolov8n-p2-noP5head.yaml'), False),
    ('YOLOv8n-P2, no P5 at all', str(CF / 'yolov8n-p2-noP5.yaml'), False),
    ('YOLO11s', 'yolo11s.yaml', True),
    ('YOLO11s-P2', str(CF / 'yolo11s-p2.yaml'), False),
    ('YOLO11s-P2, no P5 head', str(CF / 'yolo11s-p2-noP5head.yaml'), False),
    ('YOLO11s-P2, no P5 at all', str(CF / 'yolo11s-p2-noP5.yaml'), False),
    ('YOLO11n', 'yolo11n.yaml', True),
    ('YOLO11n-P2', str(CF / 'yolo11n-p2.yaml'), False),
    ('YOLO11n-P2, no P5 head', str(CF / 'yolo11n-p2-noP5head.yaml'), False),
    ('YOLO11n-P2, no P5 at all', str(CF / 'yolo11n-p2-noP5.yaml'), False),
]
SIZE = 1024


def count(cfg):
    m = YOLO(cfg).model.eval()
    macs = {}

    def hook(mod, i, o):
        macs[id(mod)] = o.numel() * mod.kernel_size[0] * mod.kernel_size[1] * mod.in_channels // mod.groups
    hs = [x.register_forward_hook(hook) for x in m.modules() if isinstance(x, nn.Conv2d)]
    x = torch.rand(1, 3, SIZE, SIZE)
    with torch.no_grad():
        m(x)
    for h in hs:
        h.remove()
    with torch.no_grad(), FlopCounterMode(display=False) as fc:
        m(x)
    params = sum(p.numel() for p in m.parameters())
    return 2 * sum(macs.values()) / 1e9, fc.get_total_flops() / 1e9, params / 1e6


# ---------------------------------------------------------------- tiles
W, H, T = 5320, 4600, 1024
NIGHT_TPS_64, DAY_TPS_64 = 246, 492          # tiles/s from the design (64 px overlap)


def tiles_int(o):
    s = T - o
    return math.ceil((W - o) / s) * math.ceil((H - o) / s)


def extra_formula(o):
    return (T / (T - o)) ** 2 - 1


tiles = {o: dict(extra_tiles_formula=extra_formula(o), tiles_per_frame_integer=tiles_int(o)) for o in (64, 40)}
for o in (64, 40):
    tiles[o]['night_tiles_per_s_formula'] = NIGHT_TPS_64 * (1 + extra_formula(o)) / (1 + extra_formula(64))
    tiles[o]['night_tiles_per_s_integer'] = NIGHT_TPS_64 * tiles_int(o) / tiles_int(64)

rows = []
for name, cfg, official in MODELS:
    conv, allf, mp = count(cfg)
    rows.append(dict(model=name, config=cfg.split('/')[-1], official_config=official,
                     params_M=round(mp, 2), conv_gflops=round(conv, 1), all_op_gflops=round(allf, 1)))
    print(f"{name:28s} conv {conv:6.1f}  all-op {allf:6.1f} GFLOPs  params {mp:5.2f} M", flush=True)

ref = next(r for r in rows if r['model'] == 'YOLOv8s-P2')
day_load = DAY_TPS_64 * ref['conv_gflops'] / 1e3          # TFLOP/s
for r in rows:
    for o in (64, 40):
        for kind in ('formula', 'integer'):
            tps = tiles[o][f'night_tiles_per_s_{kind}']
            load = tps * r['conv_gflops'] / 1e3
            r[f'night_TFLOPs_{o}px_{kind}'] = round(load, 2)
            r[f'saving_vs_day_{o}px_{kind}_pct'] = round(100 * (1 - load / day_load), 1)

# flag: removing P5 must reduce FLOPs
flags = []
for fam in ('YOLOv8s', 'YOLOv8n', 'YOLO11s', 'YOLO11n'):
    p2 = next(r for r in rows if r['model'] == f'{fam}-P2')
    for v in ('no P5 head', 'no P5 at all'):
        r = next(r for r in rows if r['model'] == f'{fam}-P2, {v}')
        d = p2['conv_gflops'] - r['conv_gflops']
        r['saving_vs_same_P2_pct'] = round(100 * d / p2['conv_gflops'], 1)
        if d <= 0:
            flags.append(f"{r['model']}: removing P5 does NOT reduce FLOPs ({d:+.1f})")

out = dict(input=f'{SIZE}x{SIZE}', method='conv-only = E1 method (2 x MACs of nn.Conv2d); all-op = torch FlopCounterMode',
           day_load_TFLOPs=round(day_load, 2), day_load_definition='492 tiles/s x YOLOv8s-P2 conv GFLOPs (64 px overlap)',
           tiles=tiles, models=rows, flags=flags or ['none: every no-P5 variant reduces FLOPs'])
c.save_json('x1_detector_flops', out)
print('day load', round(day_load, 1), 'TFLOP/s'); print('tiles', tiles); print('flags', out['flags'])
