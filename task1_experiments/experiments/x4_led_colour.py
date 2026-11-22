"""X4 - Does white-LED colour hurt the day model, and does grey-world white balance fix it?

The LED-vs-daylight colour shift is approximated by per-channel gains in linear light:
R x {0.80, 0.90, 1.00}, B x {1.00, 1.125, 1.25}, G fixed  [Assumption: real LED spectrum NOT VERIFIED].
Conditions per gain pair: (a) shifted, (b) shifted + grey-world white balance; and both again with sensor
noise at S = 42 e- (X3 pipeline: the strobe is sized so the shifted scene still gives S = 42 at mean luminance).
Controls: clean, clean + WB, noise S=42, noise S=42 + WB.

Pre-set criterion: recall drop <= 2 points after white balance at the worst tested gains, i.e.
max over the grid of (clean recall - shifted+WB recall) <= 2.0 points (noise-free).
Secondary (same rule with noise): max over grid of (noise-only recall - shifted+noise+WB recall) <= 2.0 points.
Usage: python x4_led_colour.py
"""
import itertools
import time

from ultralytics import YOLO

import common as c

c.seed_all()
R_GAINS = [0.80, 0.90, 1.00]
B_GAINS = [1.00, 1.125, 1.25]
S = 42
stems = c.stems_of('test_day')
model = YOLO(str(c.DAY_WEIGHTS))


def make(r=1.0, b=1.0, wb=False, noise=False):
    gains = [r, 1.0, b]

    def f(a, stem):
        lin = c.srgb_to_linear(a / 255.0) * gains
        if noise:
            lin = c.sensor_sim(lin, S, c.image_rng(stem, 4200))
        if wb:
            lin = c.grey_world(lin)
        return c.to_u8(c.linear_to_srgb(lin))
    return f


t0 = time.time()
res = {}
res['clean'] = c.summarize(c.run_detector(model, stems))
res['clean+WB'] = c.summarize(c.run_detector(model, stems, make(wb=True)))
res['noise42'] = c.summarize(c.run_detector(model, stems, make(noise=True)))
res['noise42+WB'] = c.summarize(c.run_detector(model, stems, make(noise=True, wb=True)))
for r, b in itertools.product(R_GAINS, B_GAINS):
    if r == 1.0 and b == 1.0:
        continue
    for wb, noise in itertools.product((False, True), (False, True)):
        key = f'R{r}_B{b}' + ('+WB' if wb else '') + ('+noise42' if noise else '')
        res[key] = c.summarize(c.run_detector(model, stems, make(r, b, wb, noise)))
        print(key, c.fmt(res[key]['recall']), f'{time.time() - t0:.0f}s', flush=True)

pts = lambda k: 100 * res[k]['recall']['value']                                     # noqa: E731
grid = [(r, b) for r, b in itertools.product(R_GAINS, B_GAINS) if not (r == 1.0 and b == 1.0)]
drop_wb = {f'R{r}_B{b}': pts('clean') - pts(f'R{r}_B{b}+WB') for r, b in grid}
drop_raw = {f'R{r}_B{b}': pts('clean') - pts(f'R{r}_B{b}') for r, b in grid}
drop_wb_noise = {f'R{r}_B{b}': pts('noise42') - pts(f'R{r}_B{b}+WB+noise42') for r, b in grid}
worst = max(drop_wb, key=drop_wb.get); worst_n = max(drop_wb_noise, key=drop_wb_noise.get)
out = dict(criterion='max over gain grid of (clean - shifted+WB) recall <= 2.0 points',
           results=res, drop_points_without_wb=drop_raw, drop_points_after_wb=drop_wb,
           drop_points_after_wb_with_noise42=drop_wb_noise,
           worst_after_wb=dict(gains=worst, drop=drop_wb[worst]),
           worst_after_wb_noise=dict(gains=worst_n, drop=drop_wb_noise[worst_n]),
           pass_=bool(drop_wb[worst] <= 2.0), pass_with_noise=bool(drop_wb_noise[worst_n] <= 2.0),
           runtime_s=round(time.time() - t0))
c.save_json('x4_led_colour', out)
print('worst drop after WB', worst, round(drop_wb[worst], 2), '| with noise', worst_n, round(drop_wb_noise[worst_n], 2))
