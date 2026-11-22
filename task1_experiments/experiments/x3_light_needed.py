"""X3 - How much light does the day model really need?

Day test images (Bright + Dim, 4,566 objects) are passed through a simulated colour global-shutter sensor at
S electrons per pixel (a MONO pixel's electrons at the image's mean luminance; colour sites get S x QE_c/0.70):
linearise (inverse sRGB) -> RGGB mosaic -> Poisson + 2.3 e- read noise -> full well 9,600 e- -> 12-bit ADC ->
fixed gain back to the original mean -> bilinear demosaic -> sRGB gamma -> 8 bit.  The unchanged day model is run.

Pre-set criterion: S* = smallest S such that the 95% CP interval of recall at S, and at every larger S tested,
contains the clean-image recall (point estimate). Compared with the CNR-rule values 13 e- (C=0.3), 42 e- (C=0.15).
Usage: python x3_light_needed.py
"""
import time

import numpy as np
from ultralytics import YOLO

import common as c

c.seed_all()
S_LIST = [5, 10, 13, 20, 42, 70, 100, 200, 500]
stems = c.stems_of('test_day')
model = YOLO(str(c.DAY_WEIGHTS))


def noisy(S):
    def f(a, stem):
        lin = c.srgb_to_linear(a / 255.0)
        return c.to_u8(c.linear_to_srgb(c.sensor_sim(lin, S, c.image_rng(stem, S))))
    return f


def mosaic_clean(a, stem):
    return c.to_u8(c.linear_to_srgb(c.sensor_sim(c.srgb_to_linear(a / 255.0), None, None, noise=False)))


t0 = time.time()
raw = {'clean': c.run_detector(model, stems), 'mosaic_clean': c.run_detector(model, stems, mosaic_clean)}
for S in S_LIST:
    raw[S] = c.run_detector(model, stems, noisy(S))
    print(S, c.fmt(c.summarize(raw[S])['recall']), f'{time.time() - t0:.0f}s', flush=True)

clean = c.summarize(raw['clean']); clean_r = clean['recall']['value']
rows = {}
for k, r in raw.items():
    s = c.summarize(r)
    s['mcnemar_vs_clean'] = c.mcnemar_exact(raw['clean']['hits'], r['hits'])
    s['ci_contains_clean_recall'] = bool(s['recall']['ci95'][0] <= clean_r <= s['recall']['ci95'][1])
    rows[str(k)] = s

S_star = None
for i, S in enumerate(S_LIST):
    if all(rows[str(x)]['ci_contains_clean_recall'] for x in S_LIST[i:]):
        S_star = S
        break
# supplementary: same rule against the noise-free mosaic reference
mc_r = rows['mosaic_clean']['recall']['value']
S_star_mosaic = next((S for i, S in enumerate(S_LIST)
                      if all(rows[str(x)]['recall']['ci95'][0] <= mc_r <= rows[str(x)]['recall']['ci95'][1] for x in S_LIST[i:])), None)

out = dict(criterion='smallest S whose recall CI (and all larger S) contains the clean recall point estimate',
           S_list=S_LIST, results=rows, S_star=S_star, S_star_vs_noise_free_mosaic=S_star_mosaic,
           cnr_rule=dict(C_0_3=13, C_0_15=42),
           note='S counts electrons per FOD-A pixel. FOD-A objects span tens of pixels, so the detector integrates '
                'more signal per object than a 5.5 px runway object would; see small-object rows.',
           runtime_s=round(time.time() - t0))
c.save_json('x3_light_needed', out)
print('S* =', S_star, '| vs mosaic reference:', S_star_mosaic)

import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt  # noqa: E402
fig, ax = plt.subplots(figsize=(7, 4))
for key, lab, col in (('recall', 'all objects', 'tab:blue'), ('recall_small', 'objects <= 8 px', 'tab:grey')):
    v = np.array([rows[str(S)][key]['value'] for S in S_LIST]) * 100
    lo = np.array([rows[str(S)][key]['ci95'][0] for S in S_LIST]) * 100
    hi = np.array([rows[str(S)][key]['ci95'][1] for S in S_LIST]) * 100
    ax.plot(S_LIST, v, 'o-', color=col, label=lab); ax.fill_between(S_LIST, lo, hi, color=col, alpha=0.15)
ax.axhline(clean_r * 100, color='k', ls='--', lw=1, label=f'clean image ({clean_r*100:.1f}%)')
for S, t in ((13, 'CNR rule, C=0.3'), (42, 'CNR rule, C=0.15')):
    ax.axvline(S, color='tab:red', ls=':', lw=1); ax.text(S * 1.05, 5, t, rotation=90, color='tab:red', fontsize=8)
ax.set_xscale('log'); ax.set_xlabel('S, electrons per pixel at mean background (mono-equivalent)')
ax.set_ylabel('recall, % (95% CI)'); ax.set_ylim(0, 100); ax.legend(loc='lower right', fontsize=8)
ax.set_title('X3: day-model recall vs light level (simulated IMX540 colour sensor)')
fig.savefig(c.FIGS / 'x3_recall_vs_light.png', dpi=150, bbox_inches='tight')
