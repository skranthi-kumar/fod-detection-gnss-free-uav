"""X6b - Is X6's small-object gain from the P2 head or from model size?

Models (same recipe as X6 arm (a), labels only, common.DistillTrainer with teacher=None): COCO-pretrained weights
transferred where layers match, colour train set, 20 epochs, batch 32, imgsz 320, seed 0, AMP off, no per-epoch val.
  * YOLO11n-P2: reused from X6 (work/x6/runs/student_labels_only/weights/last.pt)
  * YOLO11s-P2: trained here (cfgs/yolo11-p2.yaml, scale s, from yolo11s.pt)
Evaluation: day test images, objects with effective short side <= 8 px pooled over the E2 shrink protocol
(1, 2, 3, 4, 6, 8x), (i) clean and (ii) with sensor noise at S = 42 e- applied AFTER shrinking (X3 sensor model).

Pre-set criterion: n-P2 <= 8 px recall >= s-P2 <= 8 px recall - 2.0 points (point estimates), in BOTH conditions.
Usage: python x6b_p2_size.py [--train-only]
"""
import json
import sys
import time

import numpy as np
from ultralytics import YOLO

import common as c

c.seed_all()
X = c.WORK / 'x6b'
FACTORS = [1, 2, 3, 4, 6, 8]
S = 42
t0 = time.time()
X.mkdir(parents=True, exist_ok=True)
DATA = X / 'data.yaml'
DATA.write_text(f"train: {c.WORK / 'train/images'}\nval: {c.WORK / 'val/images'}\nnames:\n  0: fod\n")


def log(*a):
    print(f'[{time.time() - t0:6.0f}s]', *a, flush=True)


last_s = X / 'runs' / 's_p2_labels_only' / 'weights' / 'last.pt'
if not last_s.exists():
    c.TEACHER['model'] = None
    c.DistillTrainer(overrides=dict(
        model=str(c.CFGS / 'yolo11s-p2.yaml'), pretrained=str(c.MODEL / 'yolo11s.pt'), data=str(DATA),
        imgsz=c.IMGSZ, epochs=20, batch=32, device=c.device(), seed=c.SEED, deterministic=True, amp=False,
        val=False, workers=4, plots=False, verbose=False, project=str(X / 'runs'), name='s_p2_labels_only',
        exist_ok=True)).train()
log('trained s-P2')
if '--train-only' in sys.argv:
    sys.exit(0)

last_n = c.WORK / 'x6' / 'runs' / 'student_labels_only' / 'weights' / 'last.pt'
test = c.stems_of('test_day')


def tf(f, noisy):
    def g(a, stem):
        if f != 1:
            a = c.shrink(a, f)
        if noisy:
            lin = c.srgb_to_linear(a / 255.0)
            a = c.to_u8(c.linear_to_srgb(c.sensor_sim(lin, S, c.image_rng(stem, 6000 + f))))
        return a
    return None if (f == 1 and not noisy) else g


def evaluate(model, noisy):
    eff, hits, out = [], [], {}
    for f in FACTORS:
        r = c.run_detector(model, test, tf(f, noisy), size_div=f)
        if f == 1:
            out['all_objects'] = c.summarize(r)
        eff.append(r['eff']); hits.append(r['hits'])
    eff = np.concatenate(eff); hits = np.concatenate(hits); sm = eff <= c.SMALL_PX
    out['small_le8px_pooled'] = c.prop(int(hits[sm].sum()), int(sm.sum()))
    return out, hits[sm]


res, hits = {}, {}
for name, w in (('YOLO11n-P2', last_n), ('YOLO11s-P2', last_s)):
    m = YOLO(str(w))
    for cond, noisy in (('clean', False), (f'noise{S}', True)):
        res[f'{name}|{cond}'], hits[f'{name}|{cond}'] = evaluate(m, noisy)
        log(name, cond, 'all', c.fmt(res[f'{name}|{cond}']['all_objects']['recall']),
            '| <=8px', c.fmt(res[f'{name}|{cond}']['small_le8px_pooled']))

x1 = {r['model']: r['conv_gflops'] for r in json.loads((c.LOGS / 'x1_detector_flops.json').read_text())['models']}
summ = {}
for cond in ('clean', f'noise{S}'):
    n, s = res[f'YOLO11n-P2|{cond}']['small_le8px_pooled'], res[f'YOLO11s-P2|{cond}']['small_le8px_pooled']
    summ[cond] = dict(s_minus_n_points=100 * (s['value'] - n['value']),
                      ci_overlap=not (n['ci95'][1] < s['ci95'][0] or s['ci95'][1] < n['ci95'][0]),
                      mcnemar_n_vs_s=c.mcnemar_exact(hits[f'YOLO11n-P2|{cond}'], hits[f'YOLO11s-P2|{cond}']),
                      pass_=bool(100 * (s['value'] - n['value']) <= 2.0))
x6 = json.loads((c.LOGS / 'x6_distillation.json').read_text())['results']['teacher']['small_le8px_pooled']
out = dict(criterion='n-P2 <=8px recall >= s-P2 - 2.0 points in both clean and noise42',
           results=res, summary=summ, pass_=all(v['pass_'] for v in summ.values()),
           flops=dict(YOLO11n_P2=x1['YOLO11n-P2'], YOLO11s_P2=x1['YOLO11s-P2'], YOLO11s_no_P2=x1['YOLO11s']),
           reference_YOLO11s_no_P2_clean_le8px=x6, runtime_s=round(time.time() - t0))
c.save_json('x6b_p2_size', out)
log('PASS' if out['pass_'] else 'FAIL', summ)
