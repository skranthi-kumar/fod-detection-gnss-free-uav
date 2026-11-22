"""X3b - Does fine-tuning on sensor noise close the X3 light gap?

Training data (fixed before running): the 6,873 day training images; each image is independently made clean (p = 0.5)
or noisy (p = 0.5) with S drawn log-uniformly from 10-200 e- through the X3 sensor model (common.sensor_sim).
One fixed version per image (per-image seed), saved as PNG. Val (704 images) built the same way.
Fine-tune: from the day model, all layers trainable, 20 epochs, batch 32, imgsz 320, seed 0, AMP off,
no per-epoch validation, last weights evaluated.
Evaluation: the X3 curve (clean, noise-free mosaic, S = 5 ... 500 e-) with the SAME per-image noise as X3, so results
pair object-by-object with X3. The original day model is re-run at S = 42 for a paired McNemar test.

Pre-set criterion: recall at S = 42 e- >= the fine-tuned model's own clean recall - 2.0 points (point estimates).
Also reported: gap to the original day model's clean recall (97.7%) and CI overlap.
Usage: python x3b_noise_finetune.py
"""
import json
import os
import time

import cv2
import numpy as np
from ultralytics import YOLO

import common as c

c.seed_all()
X = c.WORK / 'x3b'
S_LIST = [5, 10, 13, 20, 42, 70, 100, 200, 500]
test = c.stems_of('test_day')
t0 = time.time()


def log(*a):
    print(f'[{time.time() - t0:6.0f}s]', *a, flush=True)


def to_img(a, S, stem):
    lin = c.srgb_to_linear(a / 255.0)
    return c.to_u8(c.linear_to_srgb(c.sensor_sim(lin, S, c.image_rng(stem, S))))


def build(name):
    d = X / name
    (d / 'images').mkdir(parents=True, exist_ok=True); (d / 'labels').mkdir(exist_ok=True)
    meta = {}
    for s in c.stems_of(name):
        rng = c.image_rng(s, 7000)
        noisy = rng.random() < 0.5
        S = float(np.exp(rng.uniform(np.log(10), np.log(200)))) if noisy else None
        meta[s] = S
        p = d / 'images' / f'{s}.png'
        if not p.exists():
            a = c.load_rgb(s)
            if noisy:
                lin = c.srgb_to_linear(a / 255.0)
                a = c.to_u8(c.linear_to_srgb(c.sensor_sim(lin, S, rng)))
            cv2.imwrite(str(p), cv2.cvtColor(a, cv2.COLOR_RGB2BGR))
        lab = d / 'labels' / f'{s}.txt'
        if not lab.exists():
            os.symlink(c.WORK / name / 'labels' / f'{s}.txt', lab)
    (X / f'{name}_noise_levels.json').write_text(json.dumps(meta))
    return d, meta


tr, meta = build('train'); va, _ = build('val')
Ss = [v for v in meta.values() if v is not None]
log(f'train: {len(meta)} images, {len(Ss)} noisy (S median {np.median(Ss):.0f} e-)')
yaml = X / 'data.yaml'
yaml.write_text(f"train: {tr / 'images'}\nval: {va / 'images'}\nnames:\n  0: fod\n")

last = X / 'runs' / 'day_noise_ft' / 'weights' / 'last.pt'
if not last.exists():
    YOLO(str(c.DAY_WEIGHTS)).train(data=str(yaml), imgsz=c.IMGSZ, epochs=20, batch=32, device=c.device(), seed=c.SEED,
                                   deterministic=True, amp=False, val=False, workers=4, plots=False, verbose=False,
                                   project=str(X / 'runs'), name='day_noise_ft', exist_ok=True)
log('trained')

model = YOLO(str(last))
raw = {'clean': c.run_detector(model, test),
       'mosaic_clean': c.run_detector(model, test, lambda a, s: c.to_u8(c.linear_to_srgb(
           c.sensor_sim(c.srgb_to_linear(a / 255.0), None, None, noise=False))))}
for S in S_LIST:
    raw[S] = c.run_detector(model, test, lambda a, s, S=S: to_img(a, S, s))
    log(S, c.fmt(c.summarize(raw[S])['recall']))
orig42 = c.run_detector(YOLO(str(c.DAY_WEIGHTS)), test, lambda a, s: to_img(a, 42, s))

rows = {str(k): c.summarize(v) for k, v in raw.items()}
own_clean = rows['clean']['recall']['value']
r42 = rows['42']['recall']
x3 = json.loads((c.LOGS / 'x3_light_needed.json').read_text())['results']
out = dict(
    criterion='recall@42 >= own clean recall - 2.0 points (point estimates)',
    results=rows,
    own_clean_minus_42_points=100 * (own_clean - r42['value']),
    original_day_clean_minus_42_points=100 * (x3['clean']['recall']['value'] - r42['value']),
    ci_overlap_with_own_clean=not (r42['ci95'][1] < rows['clean']['recall']['ci95'][0]),
    mcnemar_original_vs_finetuned_at_42=c.mcnemar_exact(orig42['hits'], raw[42]['hits']),
    original_at_42_rerun=c.summarize(orig42),
    gain_vs_x3_points={str(S): 100 * (rows[str(S)]['recall']['value'] - x3[str(S)]['recall']['value']) for S in S_LIST},
    train_noise=dict(n_images=len(meta), n_noisy=len(Ss), S_median=float(np.median(Ss))),
    runtime_s=round(time.time() - t0))
out['pass_'] = bool(out['own_clean_minus_42_points'] <= 2.0)
c.save_json('x3b_noise_finetune', out)
log('PASS' if out['pass_'] else 'FAIL', 'own clean - @42 =', round(out['own_clean_minus_42_points'], 2), 'points')

import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt  # noqa: E402
fig, ax = plt.subplots(figsize=(7, 4))
for res, lab, col in ((x3, 'X3: day model (clean training)', 'tab:grey'), (rows, 'X3b: fine-tuned on noise', 'tab:blue')):
    v = np.array([res[str(S)]['recall']['value'] for S in S_LIST]) * 100
    lo = np.array([res[str(S)]['recall']['ci95'][0] for S in S_LIST]) * 100
    hi = np.array([res[str(S)]['recall']['ci95'][1] for S in S_LIST]) * 100
    ax.plot(S_LIST, v, 'o-', color=col, label=lab); ax.fill_between(S_LIST, lo, hi, color=col, alpha=0.15)
ax.axhline(own_clean * 100, color='tab:blue', ls='--', lw=1, label=f'X3b model, clean ({own_clean*100:.1f}%)')
ax.axhline(x3['clean']['recall']['value'] * 100, color='k', ls=':', lw=1, label='day model, clean (97.7%)')
ax.axvline(42, color='tab:red', ls=':', lw=1)
ax.set_xscale('log'); ax.set_xlabel('S, electrons per pixel at mean background'); ax.set_ylabel('recall, % (95% CI)')
ax.set_ylim(0, 100); ax.legend(fontsize=7, loc='lower right'); ax.set_title('X3b: noise fine-tuning vs light level')
fig.savefig(c.FIGS / 'x3b_noise_finetune.png', dpi=150, bbox_inches='tight')
