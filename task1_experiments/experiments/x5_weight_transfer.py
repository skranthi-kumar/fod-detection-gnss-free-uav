"""X5 - Weight transfer to grey (the hard night case): how little labelled data recovers recall?

Arms (all evaluated on the grey version of the day test set, 4,566 objects):
  0. colour baseline: day model on colour test images (reference)
  1. zero-shot grey: day model on grey images. Grey is fed as 3 identical channels, which is mathematically
     the same as a 1-channel first conv whose kernel = R + G + B kernels (checked below on real images).
  2. BN recalibration: BatchNorm running statistics recomputed (cumulative average) on 500 unlabelled grey
     training images, no gradient steps.
  3. fine-tune: day model, layers 0-8 frozen (head + last two backbone blocks SPPF/C2PSA train),
     on 1 / 5 / 10 / 25% of the labelled grey training set (nested random subsets, seed 0).
  4. from scratch: COCO-pretrained YOLO11s, all layers trainable, same subsets and schedule.
Schedule fixed before running (same for arms 3 and 4): epochs = min(60, max(20, ceil(20 x 1718 / n_images))),
batch 32, imgsz 320, no per-epoch validation, last weights evaluated, seed 0, AMP off.

Pre-set criterion: fine-tune @ 5% matches or beats from-scratch @ 25%: PASS if its recall point estimate is >=
scratch@25%, or the two 95% CIs overlap.
Usage: python x5_weight_transfer.py
"""
import math
import os
import time

import cv2
import numpy as np
import torch
import torch.nn as nn
from ultralytics import YOLO

import common as c

c.seed_all()
X5 = c.WORK / 'x5'
FRACS = [0.01, 0.05, 0.10, 0.25]
test = c.stems_of('test_day')
grey_tf = lambda a, s: c.grey3(a)                       # noqa: E731
t0 = time.time()


def log(*a):
    print(f'[{time.time() - t0:6.0f}s]', *a, flush=True)


# ---------------------------------------------------------------- grey copies of train / val (PNG, lossless)
def grey_split(name):
    d = X5 / f'grey_{name}'
    (d / 'images').mkdir(parents=True, exist_ok=True); (d / 'labels').mkdir(exist_ok=True)
    for s in c.stems_of(name):
        p = d / 'images' / f'{s}.png'
        if not p.exists():
            cv2.imwrite(str(p), cv2.cvtColor(c.grey3(c.load_rgb(s)), cv2.COLOR_RGB2BGR))
        lab = d / 'labels' / f'{s}.txt'
        if not lab.exists():
            os.symlink(c.WORK / name / 'labels' / f'{s}.txt', lab)
    return d


g_train, g_val = grey_split('train'), grey_split('val')
train_stems = c.stems_of('train')
perm = list(np.random.default_rng(c.SEED).permutation(train_stems))
res = {}

# ---------------------------------------------------------------- arms 0, 1
day = YOLO(str(c.DAY_WEIGHTS))
r_col = c.run_detector(day, test); r_grey = c.run_detector(day, test, grey_tf)
res['colour_baseline'] = c.summarize(r_col)
res['zero_shot_grey'] = c.summarize(r_grey)
res['zero_shot_grey']['mcnemar_vs_colour'] = c.mcnemar_exact(r_col['hits'], r_grey['hits'])
log('colour', c.fmt(res['colour_baseline']['recall']), '| grey zero-shot', c.fmt(res['zero_shot_grey']['recall']))

# folding check on real grey images: 3-identical-channel input to the 3-ch conv == summed 1-ch conv
first = next(m for m in day.model.modules() if isinstance(m, nn.Conv2d)).float().cpu()
fold = nn.Conv2d(1, first.out_channels, first.kernel_size, first.stride, first.padding, bias=first.bias is not None)
with torch.no_grad():
    fold.weight.copy_(first.weight.sum(1, keepdim=True))
    if first.bias is not None:
        fold.bias.copy_(first.bias)
    worst = 0.0
    for s in test[:32]:
        g = torch.from_numpy(cv2.resize(c.grey3(c.load_rgb(s)), (320, 320))[..., 0]).float()[None, None] / 255
        worst = max(worst, (first(g.repeat(1, 3, 1, 1)) - fold(g)).abs().max().item())
res['fold_check_max_abs_diff'] = worst
log('fold check max |diff|', worst)


# ---------------------------------------------------------------- arm 2: BN recalibration
def bn_recal(n=500, bs=50):
    m = YOLO(str(c.DAY_WEIGHTS)); net = m.model.to(c.device())
    for mod in net.modules():
        if isinstance(mod, nn.BatchNorm2d):
            mod.reset_running_stats(); mod.momentum = None          # cumulative moving average
    net.train()
    for p in net.parameters():
        p.requires_grad_(False)
    pick = list(np.random.default_rng(c.SEED + 1).choice(train_stems, n, replace=False))
    with torch.no_grad():
        for i in range(0, n, bs):
            x = np.stack([cv2.resize(c.grey3(c.load_rgb(s)), (c.IMGSZ, c.IMGSZ)) for s in pick[i:i + bs]])
            net(torch.from_numpy(x).permute(0, 3, 1, 2).float().div(255).to(c.device()))
    net.eval()
    return m


m_bn = bn_recal()
r_bn = c.run_detector(m_bn, test, grey_tf)
res['bn_recal_grey'] = c.summarize(r_bn)
res['bn_recal_grey']['mcnemar_vs_zero_shot'] = c.mcnemar_exact(r_grey['hits'], r_bn['hits'])
log('BN recal', c.fmt(res['bn_recal_grey']['recall']))


# ---------------------------------------------------------------- arms 3, 4
def subset(frac):
    n = math.ceil(frac * len(train_stems)); d = X5 / f'frac_{frac}'
    (d / 'images').mkdir(parents=True, exist_ok=True); (d / 'labels').mkdir(exist_ok=True)
    for s in perm[:n]:
        for sub, ext in (('images', 'png'), ('labels', 'txt')):
            dst = d / sub / f'{s}.{ext}'
            if not dst.exists():
                os.symlink(g_train / sub / f'{s}.{ext}', dst)
    y = d / 'data.yaml'
    y.write_text(f"train: {d / 'images'}\nval: {g_val / 'images'}\nnames:\n  0: fod\n")
    return n, y


def epochs_for(n):
    return min(60, max(20, math.ceil(20 * 1718 / n)))


for frac in FRACS:
    n, yaml = subset(frac); ep = epochs_for(n)
    for arm, weights, freeze in (('finetune', str(c.DAY_WEIGHTS), 9), ('scratch', str(c.MODEL / 'yolo11s.pt'), None)):
        name = f'{arm}_{frac}'
        last = X5 / 'runs' / name / 'weights' / 'last.pt'
        if not last.exists():
            kw = dict(data=str(yaml), imgsz=c.IMGSZ, epochs=ep, batch=32, device=c.device(), seed=c.SEED,
                      deterministic=True, amp=False, val=False, workers=4, plots=False, verbose=False,
                      project=str(X5 / 'runs'), name=name, exist_ok=True)
            if freeze is not None:
                kw['freeze'] = freeze
            YOLO(weights).train(**kw)
        s = c.summarize(c.run_detector(YOLO(str(last)), test, grey_tf))
        s.update(n_train_images=n, epochs=ep)
        res[name] = s
        log(name, f'n={n} ep={ep}', c.fmt(s['recall']))
        c.save_json('x5_weight_transfer_partial', res)

ft5, sc25 = res['finetune_0.05']['recall'], res['scratch_0.25']['recall']
overlap = not (ft5['ci95'][1] < sc25['ci95'][0] or sc25['ci95'][1] < ft5['ci95'][0])
res['criterion'] = 'finetune@5% recall >= scratch@25% recall, or 95% CIs overlap'
res['pass_'] = bool(ft5['value'] >= sc25['value'] or overlap)
res['grey_cost_points'] = 100 * (res['colour_baseline']['recall']['value'] - res['zero_shot_grey']['recall']['value'])
res['runtime_s'] = round(time.time() - t0)
c.save_json('x5_weight_transfer', res)
log('PASS' if res['pass_'] else 'FAIL', 'grey cost', round(res['grey_cost_points'], 2), 'points')

import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt  # noqa: E402
fig, ax = plt.subplots(figsize=(7, 4))
for arm, col in (('finetune', 'tab:blue'), ('scratch', 'tab:grey')):
    xs = [res[f'{arm}_{f}']['n_train_images'] for f in FRACS]
    v = [100 * res[f'{arm}_{f}']['recall']['value'] for f in FRACS]
    e = np.array([[100 * (res[f'{arm}_{f}']['recall']['value'] - res[f'{arm}_{f}']['recall']['ci95'][0]),
                   100 * (res[f'{arm}_{f}']['recall']['ci95'][1] - res[f'{arm}_{f}']['recall']['value'])] for f in FRACS]).T
    ax.errorbar(xs, v, yerr=e, fmt='o-', color=col, capsize=3, label=arm.replace('finetune', 'fine-tune day model (frozen 0-8)').replace('scratch', 'COCO-pretrained, full training'))
for k, lab, ls in (('colour_baseline', 'day model, colour', '--'), ('zero_shot_grey', 'zero-shot grey', ':'), ('bn_recal_grey', 'BN recalibration', '-.')):
    ax.axhline(100 * res[k]['recall']['value'], color='k', ls=ls, lw=1, label=lab)
ax.set_xscale('log'); ax.set_xlabel('labelled grey training images'); ax.set_ylabel('recall on grey test, % (95% CI)')
ax.legend(fontsize=7, loc='lower right'); ax.set_title('X5: weight transfer to grey input')
fig.savefig(c.FIGS / 'x5_weight_transfer.png', dpi=150, bbox_inches='tight')
