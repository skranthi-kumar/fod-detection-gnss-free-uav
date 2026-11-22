"""X2 - Can a cheap classical gate skip empty runway tiles? (pure simulation, no dataset)

Pre-set pass criterion: some gate setting keeps >= 99.5% of 3 mm objects (Clopper-Pearson 95% LOWER bound)
while passing <= 30% of empty tiles. Reported per (S, C) cell, for textured asphalt and for noise only.

Scene model (all [Assumption] unless stated; real asphalt statistics NOT VERIFIED):
  * 1024 x 1024 tile at 0.548 mm/px.
  * Binder reflectance 0.05 x (1 + 5% smooth low-frequency variation).
  * Stones (Boolean model, random positions): area coverage U(30%, 50%); 80% coarse 2.4-4.8 mm (4.4-8.8 px),
    20% fine 1.0-2.4 mm (1.8-4.4 px); rotated ellipses, axis ratio U(0.6, 1); reflectance U(0.12, 0.20).
  * Grooves in half the tiles: 6 mm (11 px) wide, 38 mm (69 px) pitch, random phase, transverse;
    reflectance x 0.5 inside the groove (shaded floor) [Assumption].
  * Object: 3 mm -> diameter U(5, 6) px, random ellipse or 5-7-sided polygon, rendered with 4x supersampling; ellipse axis ratio U(0.8, 1); polygons with evenly spaced jittered corners
    (partial-pixel edges). Contrast C relative to the mean reflectance in the 15 x 15 px window around it
    before insertion: R_obj = R_bg (1 + C) or (1 - C), 50/50. At most one object per tile.
  * Sensor: background mean = S electrons/pixel; Poisson shot noise + Gaussian read noise 2.3 e-;
    12-bit ADC over a 9,600 e- full well (2.34 e-/DN) with a black-level pedestal.
Gates (tile score = max over the tile; tile passes if score > threshold; threshold swept):
  tophat_k   : max(white top-hat, black top-hat) with a k x k SQUARE element (k = 9, 11, 13, 15),
               smoothed by a 5 x 5 box (~object size), divided by a robust per-tile noise estimate.
  lc31       : |box5((I - mean31) / std31)| (local contrast, 31 px window).
  lc31_bin2  : same on a 2 x 2 binned image (window 15, box 3).
Usage: python x2_cheap_gate.py [n_per_cell]
"""
import sys
import time
from multiprocessing import Pool

import cv2
import numpy as np

import common as c

PX_MM = 0.548
N = int(sys.argv[1]) if len(sys.argv) > 1 else 1200          # object tiles per (S, C) cell = empty tiles per S
S_LIST = [13, 42, 100, 250]
C_LIST = [0.15, 0.30, 0.50]
TOPHAT_K = [9, 11, 13, 15]
GATES = [f'tophat_{k}' for k in TOPHAT_K] + ['lc31', 'lc31_bin2']
TILE = 1024
BINDER, GROOVE_W, GROOVE_P, GROOVE_GAIN = 0.05, 11, 69, 0.5
DN_PER_E = (2 ** c.ADC_BITS - 1) / c.FULL_WELL


# ------------------------------------------------------------------ scene
def texture(rng, stones=True, grooves=False):
    if not stones:
        return np.full((TILE, TILE), BINDER, np.float32)
    low = cv2.GaussianBlur(rng.normal(0, 1, (TILE // 16, TILE // 16)).astype(np.float32), (0, 0), 2)
    low = cv2.resize(low / (low.std() + 1e-9), (TILE, TILE), interpolation=cv2.INTER_CUBIC)
    img = (BINDER * (1 + 0.05 * low)).astype(np.float32)
    cov = rng.uniform(0.30, 0.50)
    coarse = rng.random(200000) < 0.8
    d_mm = np.where(coarse, rng.uniform(2.4, 4.8, 200000), rng.uniform(1.0, 2.4, 200000))
    d_px = d_mm / PX_MM
    ratio = rng.uniform(0.6, 1.0, 200000)
    mean_area = float(np.mean(np.pi / 4 * d_px ** 2 * ratio))
    n = int(-np.log(1 - cov) * TILE * TILE / mean_area)          # Boolean-model count for the target coverage
    xs, ys = rng.uniform(-5, TILE + 5, n), rng.uniform(-5, TILE + 5, n)
    ang, refl = rng.uniform(0, 180, n), rng.uniform(0.12, 0.20, n)
    for i in range(n):
        a = d_px[i] / 2
        cv2.ellipse(img, (int(xs[i] * 16), int(ys[i] * 16)), (int(a * 16), int(a * ratio[i] * 16)),
                    float(ang[i]), 0, 360, float(refl[i]), -1, cv2.LINE_8, 4)
    if grooves:
        ph = rng.integers(0, GROOVE_P)
        rows = np.arange(TILE)
        g = ((rows - ph) % GROOVE_P) < GROOVE_W
        img[g, :] *= GROOVE_GAIN
    return img


def insert_object(img, rng, C):
    d = rng.uniform(5, 6); ss = 4; P = 16
    m = np.zeros((P * ss, P * ss), np.uint8); cxy = P * ss // 2
    if rng.random() < 0.5:
        cv2.ellipse(m, (cxy, cxy), (int(d * ss / 2), int(d * ss / 2 * rng.uniform(0.8, 1.0))),
                    float(rng.uniform(0, 180)), 0, 360, 255, -1)
    else:
        # evenly spaced corners with jitter (random sorted angles produced 2 px slivers, not 3 mm objects)
        k = rng.integers(5, 8); th = 2 * np.pi * (np.arange(k) + rng.uniform(-0.3, 0.3, k)) / k + rng.uniform(0, 2 * np.pi)
        r = d * ss / 2 * rng.uniform(0.85, 1.1, k)
        pts = np.stack([cxy + r * np.cos(th), cxy + r * np.sin(th)], 1).astype(np.int32)
        cv2.fillPoly(m, [pts], 255)
    alpha = cv2.resize(m.astype(np.float32) / 255, (P, P), interpolation=cv2.INTER_AREA)
    x0, y0 = rng.integers(24, TILE - 24 - P, 2)
    bg = float(img[y0 + P // 2 - 7:y0 + P // 2 + 8, x0 + P // 2 - 7:x0 + P // 2 + 8].mean())
    sign = 1 if rng.random() < 0.5 else -1
    r_obj = bg * (1 + sign * C)
    patch = img[y0:y0 + P, x0:x0 + P]
    img[y0:y0 + P, x0:x0 + P] = (1 - alpha) * patch + alpha * r_obj
    return (int(x0 + P // 2), int(y0 + P // 2)), sign


def expose(refl, S, rng):
    e = rng.poisson(refl / refl.mean() * S).astype(np.float32) + rng.normal(0, c.READ_E, refl.shape).astype(np.float32)
    e = np.minimum(e, c.FULL_WELL)
    return (np.round(e * DN_PER_E) / DN_PER_E).astype(np.float32)   # electrons, 12-bit quantised


# ------------------------------------------------------------------ gates
def robust_sigma(img):
    d = img[:, 1:] - img[:, :-1]
    return 1.4826 * float(np.median(np.abs(d - np.median(d)))) / np.sqrt(2) + 1e-6


def local_max(score, xy, r=8):
    if xy is None:
        return None
    x, y = xy
    return float(score[max(y - r, 0):y + r + 1, max(x - r, 0):x + r + 1].max())


def gate_scores(img, xy):
    out = {}
    sig = robust_sigma(img)
    for k in TOPHAT_K:
        se = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
        wth = cv2.morphologyEx(img, cv2.MORPH_TOPHAT, se)
        bth = cv2.morphologyEx(img, cv2.MORPH_BLACKHAT, se)
        resp = cv2.blur(np.maximum(wth, bth), (5, 5)) / sig
        out[f'tophat_{k}'] = (float(resp.max()), local_max(resp, xy))
    for name, im, win, box, sc in (('lc31', img, 31, 5, 1), ('lc31_bin2', cv2.resize(img, (TILE // 2, TILE // 2), interpolation=cv2.INTER_AREA), 15, 3, 2)):
        mu = cv2.blur(im, (win, win)); var = cv2.blur(im * im, (win, win)) - mu * mu
        z = (im - mu) / np.sqrt(np.maximum(var, 1e-6))
        resp = np.abs(cv2.blur(z, (box, box)))
        out[name] = (float(resp.max()), local_max(resp, None if xy is None else (xy[0] // sc, xy[1] // sc), 8 // sc))
    return out


def task(args):
    cond, S, Ci, idx = args                       # Ci = -1 -> empty tile
    stones = cond == 'textured'
    rng = np.random.default_rng([c.SEED, 1 if stones else 2, S, Ci + 1, idx])
    grooves = stones and (idx % 2 == 0)
    refl = texture(rng, stones, grooves)
    xy, sign = (None, 0)
    if Ci >= 0:
        xy, sign = insert_object(refl, rng, C_LIST[Ci])
    img = expose(refl, S, rng)
    return (cond, S, Ci, idx, grooves, sign, gate_scores(img, xy))


# ------------------------------------------------------------------ analysis
def best_setting(obj_scores, empty_scores):
    """Largest threshold whose object-recall CP lower bound is >= 0.995 -> empty pass fraction at it."""
    obj = np.sort(obj_scores); n = len(obj)
    if c.clopper_pearson(n, n)[0] < 0.995:
        return dict(feasible=False, note=f'n={n} too small for a 99.5% lower bound')
    best_miss = 0                                  # most misses still allowed by the 99.5% lower bound
    while best_miss + 1 < n and c.clopper_pearson(n - best_miss - 1, n)[0] >= 0.995:
        best_miss += 1
    thr = obj[best_miss] - 1e-9                    # keeps every object scoring >= the (best_miss+1)-th lowest
    kept = int((obj_scores > thr).sum())
    passed = int((np.asarray(empty_scores) > thr).sum())
    return dict(feasible=True, threshold=float(thr), object_recall=c.prop(kept, n),
                empty_pass=c.prop(passed, len(empty_scores)),
                pass_=bool(passed / len(empty_scores) <= 0.30))


if __name__ == '__main__':
    t0 = time.time()
    tasks = []
    for cond in ('textured', 'noise_only'):
        for S in S_LIST:
            tasks += [(cond, S, -1, i) for i in range(N)]
            for Ci in range(len(C_LIST)):
                tasks += [(cond, S, Ci, i) for i in range(N)]
    print(f'{len(tasks)} tiles', flush=True)
    results = []
    with Pool(8) as pool:
        for k, r in enumerate(pool.imap_unordered(task, tasks, chunksize=8)):
            results.append(r)
            if k % 2000 == 0:
                print(k, f'{time.time() - t0:.0f}s', flush=True)

    summary = {}
    for cond in ('textured', 'noise_only'):
        for S in S_LIST:
            empty = [r for r in results if r[0] == cond and r[1] == S and r[2] == -1]
            for Ci, C in enumerate(C_LIST):
                objs = [r for r in results if r[0] == cond and r[1] == S and r[2] == Ci]
                cell = {}
                for g in GATES:
                    os_ = np.array([r[6][g][0] for r in objs]); es = np.array([r[6][g][0] for r in empty])
                    b = best_setting(os_, es)
                    if b.get('feasible'):
                        loc = np.array([r[6][g][1] for r in objs])
                        b['object_local_recall'] = c.prop(int((loc > b['threshold']).sum()), len(loc))
                        if cond == 'textured':
                            eg = np.array([r[6][g][0] for r in empty if r[4]]); en = np.array([r[6][g][0] for r in empty if not r[4]])
                            b['empty_pass_grooved'] = c.prop(int((eg > b['threshold']).sum()), len(eg))
                            b['empty_pass_ungrooved'] = c.prop(int((en > b['threshold']).sum()), len(en))
                    cell[g] = b
                ok = [g for g in GATES if cell[g].get('pass_')]
                best = min(GATES, key=lambda g: cell[g]['empty_pass']['value'] if cell[g].get('feasible') else 9)
                summary[f'{cond}|S={S}|C={C}'] = dict(gates=cell, best_gate=best,
                                                      best_empty_pass=cell[best]['empty_pass'],
                                                      passes=bool(ok), passing_gates=ok)
                print(cond, S, C, best, c.fmt(cell[best]['empty_pass']), 'PASS' if ok else 'fail', flush=True)

    # raw tile scores for later plotting / re-analysis
    raw = [dict(cond=r[0], S=r[1], C=(None if r[2] < 0 else C_LIST[r[2]]), idx=r[3], grooved=r[4], sign=r[5],
                scores={g: r[6][g][0] for g in GATES}) for r in results]
    c.save_json('x2_cheap_gate', dict(
        criterion='object recall CP-lower >= 99.5% AND empty-tile pass <= 30%', n_object_tiles_per_cell=N,
        n_empty_tiles_per_S=N, S=S_LIST, C=C_LIST, gates=GATES, summary=summary,
        runtime_s=round(time.time() - t0)))
    c.save_json('x2_cheap_gate_raw_scores', raw)

    # figure: best empty-pass fraction per cell (at the >=99.5% recall threshold)
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, cond in zip(axes, ('textured', 'noise_only')):
        M = np.array([[summary[f'{cond}|S={S}|C={C}']['best_empty_pass']['value'] for C in C_LIST] for S in S_LIST])
        im = ax.imshow(M * 100, vmin=0, vmax=100, cmap='Greys')
        for i in range(len(S_LIST)):
            for j in range(len(C_LIST)):
                ax.text(j, i, f'{100*M[i, j]:.0f}%', ha='center', va='center', color='tab:blue' if M[i, j] <= 0.3 else 'tab:red')
        ax.set_xticks(range(len(C_LIST)), [f'C={x}' for x in C_LIST]); ax.set_yticks(range(len(S_LIST)), [f'S={s} e-' for s in S_LIST])
        ax.set_title(f'{cond}: empty tiles passed at >=99.5% object recall (best gate)')
    fig.colorbar(im, ax=axes, label='% of empty tiles passed (pass <= 30%)')
    fig.savefig(c.FIGS / 'x2_gate_empty_pass.png', dpi=150, bbox_inches='tight')
    print('done', round(time.time() - t0), 's')
