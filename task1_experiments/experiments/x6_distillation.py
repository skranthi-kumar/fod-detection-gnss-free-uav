"""X6 - Distillation stretch: does a small P2 student keep small-object recall?

Teacher: the day model (YOLO11s, one class). Student: YOLO11n + P2 (custom config cfgs/yolo11-p2.yaml),
COCO-pretrained yolo11n.pt weights transferred where layers match.
  (a) labels only        (b) labels + logit distillation from the teacher (common.DistillDetectionModel:
      class-logit BCE to teacher probabilities + teacher-weighted KL on DFL box distributions, on P3-P5).
      Feature distillation is NOT implemented.
Both arms: same code path (DistillTrainer, teacher=None for (a)), colour train set (6,873 images), 20 epochs,
batch 32, imgsz 320, seed 0, AMP off, no per-epoch validation, last weights evaluated.
Evaluation on day test images: all objects (original size) and objects with effective short side <= 8 px,
pooled over the E2 shrink protocol (shrink 1, 2, 3, 4, 6, 8x and scale back).

Pre-set criterion: PASS if distilled-student recall on <= 8 px objects is no more than 2.0 points below the
teacher's (point estimates; CI overlap reported alongside) AND student FLOPs <= 40% of teacher FLOPs (from X1).
Usage: python x6_distillation.py
"""
import json
import time

import numpy as np
from ultralytics import YOLO

import common as c

c.seed_all()
X6 = c.WORK / 'x6'
FACTORS = [1, 2, 3, 4, 6, 8]
test = c.stems_of('test_day')
t0 = time.time()
DATA = X6 / 'data.yaml'
X6.mkdir(parents=True, exist_ok=True)
DATA.write_text(f"train: {c.WORK / 'train/images'}\nval: {c.WORK / 'val/images'}\nnames:\n  0: fod\n")


def log(*a):
    print(f'[{time.time() - t0:6.0f}s]', *a, flush=True)


def train(name, teacher):
    last = X6 / 'runs' / name / 'weights' / 'last.pt'
    if last.exists():
        return last
    c.TEACHER['model'] = teacher
    tr = c.DistillTrainer(overrides=dict(
        model=str(c.CFGS / 'yolo11n-p2.yaml'), pretrained=str(c.MODEL / 'yolo11n.pt'), data=str(DATA),
        imgsz=c.IMGSZ, epochs=20, batch=32, device=c.device(), seed=c.SEED, deterministic=True, amp=False,
        val=False, workers=4, plots=False, verbose=False, project=str(X6 / 'runs'), name=name, exist_ok=True))
    tr.train()
    c.TEACHER['model'] = None
    return last


def shrink_tf(f):
    return None if f == 1 else (lambda a, s: c.shrink(a, f))


def evaluate(model):
    out, eff, hits, per = {}, [], [], {}
    for f in FACTORS:
        r = c.run_detector(model, test, shrink_tf(f), size_div=f)
        if f == 1:
            out['all_objects'] = c.summarize(r)
        per[f] = r; eff.append(r['eff']); hits.append(r['hits'])
    eff = np.concatenate(eff); hits = np.concatenate(hits); sm = eff <= c.SMALL_PX
    out['small_le8px_pooled'] = c.prop(int(hits[sm].sum()), int(sm.sum()))
    out['_small_hits'] = hits[sm]
    return out


# make sure the COCO yolo11n weights exist (Ultralytics downloads its public release asset)
if not (c.MODEL / 'yolo11n.pt').exists():
    import shutil
    YOLO('yolo11n.pt'); shutil.move('yolo11n.pt', c.MODEL / 'yolo11n.pt')

teacher_yolo = YOLO(str(c.DAY_WEIGHTS))
teacher_net = YOLO(str(c.DAY_WEIGHTS)).model.to(c.device()).eval()
for p in teacher_net.parameters():
    p.requires_grad_(False)

w_a = train('student_labels_only', None); log('trained (a)')
w_b = train('student_distilled', teacher_net); log('trained (b)')

res = {}
for name, m in (('teacher', teacher_yolo), ('student_labels_only', YOLO(str(w_a))), ('student_distilled', YOLO(str(w_b)))):
    res[name] = evaluate(m)
    log(name, 'all', c.fmt(res[name]['all_objects']['recall']), '| <=8px', c.fmt(res[name]['small_le8px_pooled']))

x1 = json.loads((c.LOGS / 'x1_detector_flops.json').read_text())
g = {r['model']: r['conv_gflops'] for r in x1['models']}
flops_ratio = g['YOLO11n-P2'] / g['YOLO11s']
t, s = res['teacher']['small_le8px_pooled'], res['student_distilled']['small_le8px_pooled']
gap = 100 * (t['value'] - s['value'])
overlap = not (t['ci95'][1] < s['ci95'][0] or s['ci95'][1] < t['ci95'][0])
summary = dict(
    criterion='distilled student <=8px recall within 2.0 points of teacher (point estimates) AND FLOPs <= 40% of teacher',
    teacher_minus_distilled_points=gap, ci_overlap=overlap,
    distill_vs_labels_only_points=100 * (s['value'] - res['student_labels_only']['small_le8px_pooled']['value']),
    mcnemar_teacher_vs_distilled_small=c.mcnemar_exact(res['teacher']['_small_hits'], res['student_distilled']['_small_hits']),
    mcnemar_labels_only_vs_distilled_small=c.mcnemar_exact(res['student_labels_only']['_small_hits'], res['student_distilled']['_small_hits']),
    flops_teacher_YOLO11s=g['YOLO11s'], flops_student_YOLO11n_P2=g['YOLO11n-P2'], flops_ratio=flops_ratio,
    recall_part_pass=bool(gap <= 2.0), flops_part_pass=bool(flops_ratio <= 0.40))
summary['pass_'] = summary['recall_part_pass'] and summary['flops_part_pass']
for v in res.values():
    v.pop('_small_hits')
c.save_json('x6_distillation', dict(results=res, summary=summary, runtime_s=round(time.time() - t0),
                                    distillation=dict(c.TEACHER, model=None)))
log(summary)
