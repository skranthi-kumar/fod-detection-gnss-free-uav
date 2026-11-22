"""Score the field test against hand-marked ground truth (original-frame pixel coordinates).

Ground truth was marked by eye on gridded frames BEFORE any scoring:
  seeded : clearly placed objects -> count for recall
  other  : ambiguous natural debris (white crumb patches, blue flecks, faint dark specks) -> a detection on them
           is neither a hit nor a false alarm (ignored)
A detection hits an object if the object's point lies inside the box grown by 12 px (original frame); one-to-one.
Every other detection inside the ROI is a false alarm.
Selection rule (fixed before scoring): on DEV frames (asphalt A12-A20) pick the (model, zoom, conf) with the highest
recall subject to <= 2 false alarms per m2 (ties -> fewer false alarms); report that ONE setting on TEST (B, C).
"""
import json
from pathlib import Path

import numpy as np
from scipy.stats import beta, chi2

HERE = Path(__file__).resolve().parent
S, O = 'seeded', 'other'
GT = {  # frame: list of (x, y, kind, label)
    # ---------------- DEV (asphalt, ~1.5 m)
    'A12': [(1098, 808, S, 'washer')],
    'A13': [(1117, 836, S, 'button'), (1450, 688, O, 'dark speck'), (1298, 1494, O, 'white fleck')],
    'A14': [(833, 1055, S, 'nut'), (598, 59, O, 'white bit')],
    'A15': [(804, 1058, S, 'nut'), (573, 67, O, 'white bit')],
    'A16': [(833, 1096, S, 'washer'), (775, 885, O, 'dark speck')],
    'A17': [], 'A18': [],
    'A19': [(731, 1135, S, 'needle'), (860, 1269, O, 'dark speck')],
    'A20': [(702, 1131, S, 'needle'), (827, 1260, O, 'dark speck')],
    # ---------------- TEST (asphalt, ~1.5 m: B1-B9, C3-C4; ~1.0 m: B10-B18)
    'B1': [(567, 1269, S, 'key head'), (894, 1336, S, 'white plastic'), (1336, 942, S, 'white bit'), (875, 836, S, 'dark bit'),
           (683, 1010, O, 'blue fleck'), (1375, 2048, O, 'white crumb patch')],
    'B2': [(548, 1212, S, 'key head'), (885, 1269, S, 'white plastic'), (1327, 865, S, 'white bit'), (852, 765, S, 'dark bit'),
           (667, 942, O, 'blue fleck'), (1375, 1990, O, 'white crumb patch')],
    'B3': [(837, 1196, S, 'key head'), (1135, 1279, S, 'white plastic'), (1548, 938, S, 'white bit'), (1121, 831, S, 'dark bit'),
           (1519, 1933, O, 'white crumb patch')],
    'B4': [(756, 1352, S, 'key head'), (1092, 1446, S, 'white plastic'), (1515, 1092, S, 'white bit'), (1058, 977, S, 'dark bit'),
           (885, 1112, O, 'blue fleck')],
    'B5': [(817, 1275, S, 'key head'), (1250, 1394, S, 'white plastic'), (1206, 856, O, 'dark speck'), (981, 1010, O, 'blue fleck')],
    'B6': [(881, 1523, S, 'white plastic'), (1356, 1165, S, 'white bit'), (881, 1044, O, 'dark speck')],
    'B9': [(833, 1067, S, 'white bit'), (544, 548, O, 'white crumb patch')],
    'B10': [(798, 962, S, 'white plastic'), (875, 1779, S, 'dark object'), (1163, 1487, S, 'ring'), (96, 1635, O, 'white fleck')],
    'B11': [(804, 1087, S, 'white plastic'), (875, 1881, S, 'dark object'), (1160, 1596, S, 'ring'), (121, 1746, O, 'white fleck'),
            (40, 40, O, 'white crumb patch')],
    'B12': [(529, 1346, S, 'dark object'), (812, 1100, S, 'ring')],
    'B13': [(606, 1290, S, 'dark object'), (55, 1162, O, 'white fleck')],
    'B14': [(696, 293, S, 'dark object')],
    'B15': [(692, 252, S, 'dark object')],
    'B16': [(992, 252, S, 'dark object')],
    'B17': [(862, 1106, S, 'nut'), (221, 1519, S, 'dark object')],
    'B18': [(852, 1106, S, 'nut'), (173, 1529, S, 'dark object')],
    'C3': [], 'C4': [],
}
DEV = [f for f in GT if f.startswith('A')]
TEST = [f for f in GT if not f.startswith('A')]
CONFS = [round(x, 2) for x in np.arange(0.10, 0.91, 0.05)]
GROW = 12


def cp(k, n):
    lo = 0.0 if k == 0 else beta.ppf(0.025, k, n - k + 1)
    hi = 1.0 if k == n else beta.ppf(0.975, k + 1, n - k)
    return [float(lo), float(hi)]


def pois(k):
    return [0.0 if k == 0 else float(chi2.ppf(0.025, 2 * k) / 2), float(chi2.ppf(0.975, 2 * k + 2) / 2)]


def score(frames, data, model, conf):
    hit = tot = fp = 0; area = 0.0; per_obj = []
    for f in frames:
        fr = data['frames'][f]; area += fr['area_m2']
        dets = [d for d in fr['dets'][model] if d['conf'] >= conf]
        used = [False] * len(dets)
        for (x, y, kind, lab) in GT[f]:
            got = False
            for j, d in enumerate(dets):
                b = d['box']
                if not used[j] and b[0] - GROW <= x <= b[2] + GROW and b[1] - GROW <= y <= b[3] + GROW:
                    used[j] = True; got = kind == S
                    if kind == S:
                        break
            if kind == S:
                tot += 1; hit += got; per_obj.append((f, lab, bool(got)))
        fp += sum(1 for u in used if not u)
    return dict(recall=hit / tot if tot else None, hits=hit, objects=tot, recall_ci95=cp(hit, tot) if tot else None,
                false_alarms=fp, area_m2=round(area, 2), fa_per_m2=fp / area, fa_per_m2_ci95=[v / area for v in pois(fp)],
                per_object=per_obj)


grid = []
for up in (1, 2, 3):
    data = json.load(open(HERE / f'out_up{up}' / 'detections.json'))
    for model in data['frames']['B1']['dets']:
        for conf in CONFS:
            grid.append(dict(zoom=up, model=model, conf=conf, dev=score(DEV, data, model, conf),
                             test=score(TEST, data, model, conf), _data=data))
ok = [g for g in grid if g['dev']['fa_per_m2'] <= 2.0]
best = max(ok, key=lambda g: (g['dev']['recall'], -g['dev']['fa_per_m2'], g['conf'])) if ok else None

# also: each model x zoom at its own dev-selected conf, for the comparison table
table = []
for up in (1, 2, 3):
    for model in ('day_model_YOLO11s', 'student_YOLO11n_P2'):
        cand = [g for g in ok if g['zoom'] == up and g['model'] == model]
        if cand:
            g = max(cand, key=lambda g: (g['dev']['recall'], -g['dev']['fa_per_m2'], g['conf']))
            table.append(g)

# breakdown of the selected setting on test: by condition
def breakdown(g):
    d = g['_data']; out = {}
    groups = {'shadow (B1, B2)': ['B1', 'B2'], 'sun, 1.5 m (B3-B6, B9)': ['B3', 'B4', 'B5', 'B6', 'B9'],
              'sun, 1.0 m (B10-B18)': [f'B{i}' for i in range(10, 19)], 'empty (C3, C4)': ['C3', 'C4']}
    for k, fs in groups.items():
        s = score(fs, d, g['model'], g['conf']); s.pop('per_object'); out[k] = s
    return out


def clean(g):
    return {k: v for k, v in g.items() if k != '_data'}


res = dict(rule='max dev recall s.t. dev false alarms <= 2 per m2; reported once on test',
           n_dev_objects=grid[0]['dev']['objects'], n_test_objects=grid[0]['test']['objects'],
           selected=clean(best) if best else None, selected_breakdown=breakdown(best) if best else None,
           per_model_zoom=[clean(g) for g in table],
           full_grid=[dict(zoom=g['zoom'], model=g['model'], conf=g['conf'],
                           dev_recall=g['dev']['recall'], dev_fa=g['dev']['fa_per_m2'],
                           test_recall=g['test']['recall'], test_fa=g['test']['fa_per_m2']) for g in grid])
json.dump(res, open(HERE / 'field_test_scores.json', 'w'), indent=1)
for g in table:
    print(f"zoom {g['zoom']} {g['model']:20s} conf {g['conf']:.2f} | DEV recall {g['dev']['hits']}/{g['dev']['objects']} FA/m2 {g['dev']['fa_per_m2']:.2f}"
          f" | TEST recall {g['test']['hits']}/{g['test']['objects']} = {100*g['test']['recall']:.0f}% FA/m2 {g['test']['fa_per_m2']:.2f}")
if best:
    print('SELECTED:', best['zoom'], best['model'], best['conf'])
    for k, v in breakdown(best).items():
        print('  ', k, f"recall {v['hits']}/{v['objects']}", f"FA {v['false_alarms']} over {v['area_m2']} m2")
    print('  misses:', [(f, l) for f, l, h in best['test']['per_object'] if not h])
