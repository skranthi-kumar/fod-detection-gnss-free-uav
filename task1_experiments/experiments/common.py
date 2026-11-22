"""Shared code for the night-FOD experiments X1-X7.

Reuses the split, loading and scoring logic of the earlier scripts (prep_and_train.py, evaluate.py):
  * split by whole 1,000-frame blocks (block mod 7 = 0 -> test, = 3 -> val, else train)
  * day model trained on Bright + Dim only; train = every 3rd frame, val = every 6th
  * scoring: conf 0.25, greedy one-to-one matching, IoU >= 0.5 (>= 0.3 for objects whose short side is < 8 px)

Everything that draws random numbers takes an explicit seed so every run is reproducible.
"""
from __future__ import annotations

import csv
import json
import os
import random
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from scipy.stats import beta, binomtest

# ----------------------------------------------------------------------------- paths
ROOT = Path(__file__).resolve().parents[1]                      # night_experiments/
VOC = Path(os.environ.get('ZOID_VOC', ROOT.parent / 'data/FODPascalVOCFormat-V.2.1/VOC2007'))   # extracted FOD-A
WORK = ROOT / 'work'
LOGS = ROOT / 'logs'
FIGS = ROOT / 'figures'
MODEL = ROOT / 'models'
CFGS = ROOT / 'cfgs'
DAY_WEIGHTS = MODEL / 'day_detector_best.pt'
for d in (WORK, LOGS, FIGS, MODEL, CFGS):
    d.mkdir(parents=True, exist_ok=True)

SEED = 0
CONF = 0.25
IMGSZ = 320
SMALL_PX = 8          # "small" object = short side <= 8 px; IoU threshold drops to 0.3 below 8 px


def seed_all(seed: int = SEED):
    random.seed(seed); np.random.seed(seed); torch.manual_seed(seed)


def device():
    if torch.cuda.is_available():
        return 'cuda:0'
    return 'mps' if torch.backends.mps.is_available() else 'cpu'


# ----------------------------------------------------------------------------- statistics
def clopper_pearson(k: int, n: int, alpha: float = 0.05):
    """Exact two-sided (1 - alpha) CI for a binomial proportion k/n."""
    if n == 0:
        return (None, None)
    lo = 0.0 if k == 0 else beta.ppf(alpha / 2, k, n - k + 1)
    hi = 1.0 if k == n else beta.ppf(1 - alpha / 2, k + 1, n - k)
    return (float(lo), float(hi))


def prop(k: int, n: int) -> dict:
    """Proportion with its 95% Clopper-Pearson interval."""
    lo, hi = clopper_pearson(int(k), int(n))
    return dict(value=(float(k) / n if n else None), ci95=[lo, hi], k=int(k), n=int(n))


def mcnemar_exact(a_hits: np.ndarray, b_hits: np.ndarray) -> dict:
    """Paired exact McNemar test on the same objects (supplementary to the CIs)."""
    a_hits, b_hits = np.asarray(a_hits, bool), np.asarray(b_hits, bool)
    b01 = int((~a_hits & b_hits).sum()); b10 = int((a_hits & ~b_hits).sum())
    p = binomtest(b10, b10 + b01, 0.5).pvalue if (b01 + b10) else 1.0
    return dict(only_a=b10, only_b=b01, p_value=float(p))


def save_json(name: str, obj) -> Path:
    def conv(o):
        if isinstance(o, (np.integer,)): return int(o)
        if isinstance(o, (np.floating,)): return float(o)
        if isinstance(o, np.ndarray): return o.tolist()
        if isinstance(o, Path): return str(o)
        raise TypeError(type(o))
    p = LOGS / f'{name}.json'
    p.write_text(json.dumps(obj, indent=1, default=conv))
    return p


# ----------------------------------------------------------------------------- split (same rule as prep_and_train.py)
def split_of(stem: str) -> str:
    b = int(stem) // 1000
    return 'test' if b % 7 == 0 else 'val' if b % 7 == 3 else 'train'


def yolo_label(stem: str) -> str:
    r = ET.parse(VOC / f'Annotations/{stem}.xml').getroot()
    W, H = float(r.find('size/width').text), float(r.find('size/height').text)
    out = []
    for o in r.findall('object'):
        b = o.find('bndbox'); x0, y0, x1, y1 = (float(b.find(k).text) for k in ('xmin', 'ymin', 'xmax', 'ymax'))
        out.append(f"0 {(x0+x1)/2/W:.6f} {(y0+y1)/2/H:.6f} {(x1-x0)/W:.6f} {(y1-y0)/H:.6f}")
    return '\n'.join(out)


def prepare_split() -> dict:
    """Builds work/{train,val,test_day,test_dark} (symlinked images + YOLO labels). Idempotent."""
    light = {r['File'][:-4]: int(r['Light']) for r in
             csv.DictReader(open(VOC / 'ImageSets/Main/CategorizationData/FOD_categorization_annotations.csv'))}
    sets = {'train': [], 'val': [], 'test_day': [], 'test_dark': []}
    for stem, l in sorted(light.items()):
        s = split_of(stem)
        if s == 'test':
            sets['test_dark' if l == 2 else 'test_day'].append(stem)
        elif l in (0, 1):
            sets[s].append(stem)
    sets['train'] = sets['train'][::3]
    sets['val'] = sets['val'][::6]
    for name, stems in sets.items():
        (WORK / name / 'images').mkdir(parents=True, exist_ok=True)
        (WORK / name / 'labels').mkdir(parents=True, exist_ok=True)
        for s in stems:
            dst = WORK / name / 'images' / f'{s}.jpg'
            if not dst.exists():
                os.symlink(VOC / f'JPEGImages/{s}.jpg', dst)
            lab = WORK / name / 'labels' / f'{s}.txt'
            if not lab.exists():
                lab.write_text(yolo_label(s))
    sizes = {k: len(v) for k, v in sets.items()}
    (WORK / 'split_sizes.json').write_text(json.dumps(sizes))
    (WORK / 'split_stems.json').write_text(json.dumps(sets))
    return sets


def stems_of(name: str) -> list[str]:
    return json.loads((WORK / 'split_stems.json').read_text())[name]


def load_rgb(stem: str) -> np.ndarray:
    return cv2.cvtColor(cv2.imread(str(VOC / f'JPEGImages/{stem}.jpg')), cv2.COLOR_BGR2RGB)


def load_gt_xyxy(stem: str) -> np.ndarray:
    r = ET.parse(VOC / f'Annotations/{stem}.xml').getroot()
    boxes = []
    for o in r.findall('object'):
        b = o.find('bndbox'); boxes.append([float(b.find(k).text) for k in ('xmin', 'ymin', 'xmax', 'ymax')])
    return np.array(boxes, float).reshape(-1, 4)


# ----------------------------------------------------------------------------- colour / image transforms
def srgb_to_linear(x: np.ndarray) -> np.ndarray:
    x = np.asarray(x, np.float64)
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(x: np.ndarray) -> np.ndarray:
    x = np.clip(np.asarray(x, np.float64), 0, 1)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def to_u8(srgb01: np.ndarray) -> np.ndarray:
    return np.clip(np.round(srgb01 * 255), 0, 255).astype(np.uint8)


def grey3(rgb_u8: np.ndarray) -> np.ndarray:
    """Same luma as evaluate.py; returned as 3 identical channels (== folded 1-channel first conv, see E1/X5)."""
    g = np.clip(rgb_u8.astype(np.float64) @ [0.299, 0.587, 0.114], 0, 255).astype(np.uint8)
    return np.stack([g] * 3, -1)


def shrink(rgb_u8: np.ndarray, f: float) -> np.ndarray:
    h, w = rgb_u8.shape[:2]
    small = cv2.resize(rgb_u8, (round(w / f), round(h / f)), interpolation=cv2.INTER_LINEAR)
    return cv2.resize(small, (w, h), interpolation=cv2.INTER_LINEAR)


def grey_world(lin: np.ndarray) -> np.ndarray:
    """Grey-world white balance in linear space, anchored on the green channel mean."""
    m = lin.reshape(-1, 3).mean(0) + 1e-12
    return lin * (m[1] / m)


# ----------------------------------------------------------------------------- sensor simulation (X3, X4)
QE_MONO = 0.70
QE_RGB = np.array([0.355, 0.54, 0.47])   # R, G, B peak QE for the IMX540 colour version (prompt; EMVA data)
READ_E = 2.3
FULL_WELL = 9600.0
ADC_BITS = 12
LUMA = np.array([0.2126, 0.7152, 0.0722])   # linear-light luminance (Rec. 709)

# RGGB mosaic: (0,0)=R (0,1)=G (1,0)=G (1,1)=B. OpenCV's Bayer code is checked by _bayer_selftest().
_BAYER_CODE = None


def _mosaic(lin3: np.ndarray) -> np.ndarray:
    h, w = lin3.shape[:2]
    m = np.empty((h, w), np.float64)
    m[0::2, 0::2] = lin3[0::2, 0::2, 0]
    m[0::2, 1::2] = lin3[0::2, 1::2, 1]
    m[1::2, 0::2] = lin3[1::2, 0::2, 1]
    m[1::2, 1::2] = lin3[1::2, 1::2, 2]
    return m


def _site_channel(h: int, w: int) -> np.ndarray:
    c = np.empty((h, w), np.int64)
    c[0::2, 0::2] = 0; c[0::2, 1::2] = 1; c[1::2, 0::2] = 1; c[1::2, 1::2] = 2
    return c


def _demosaic(m01: np.ndarray) -> np.ndarray:
    global _BAYER_CODE
    if _BAYER_CODE is None:
        _BAYER_CODE = _bayer_selftest()
    u16 = np.clip(np.round(m01 * 16384), 0, 65535).astype(np.uint16)   # headroom above 1.0 for noise
    rgb = cv2.cvtColor(u16, _BAYER_CODE)                               # bilinear demosaic
    return rgb.astype(np.float64) / 16384


def _bayer_selftest():
    """Pick the OpenCV Bayer code that turns our RGGB mosaic of a flat colour back into that colour."""
    flat = np.ones((16, 16, 3)) * np.array([0.9, 0.5, 0.2])
    m = _mosaic(flat)
    u16 = np.round(m * 16384).astype(np.uint16)
    for code in (cv2.COLOR_BayerBG2RGB, cv2.COLOR_BayerRG2RGB, cv2.COLOR_BayerGB2RGB, cv2.COLOR_BayerGR2RGB):
        out = cv2.cvtColor(u16, code)[4:-4, 4:-4].reshape(-1, 3).mean(0) / 16384
        if np.allclose(out, [0.9, 0.5, 0.2], atol=1e-3):
            return code
    raise RuntimeError('no OpenCV Bayer code reproduces an RGGB mosaic')


def sensor_sim(lin3: np.ndarray, S: float | None, rng: np.random.Generator, noise: bool = True) -> np.ndarray:
    """Colour (Bayer RGGB) global-shutter sensor at a given light level.

    lin3: linear-light RGB in [0, 1] (relative irradiance x reflectance as seen through each filter).
    S:    electrons per pixel that a MONO pixel (QE 0.70) would collect at the image's mean luminance.
          Each colour site collects S * (QE_c / QE_mono) * lin_c / mean_luminance electrons.
    Steps: mosaic -> Poisson shot noise + Gaussian read noise (2.3 e-) -> clip to full well (9,600 e-)
           -> 12-bit ADC -> divide by the per-channel scale (fixed gain that restores the original mean)
           -> bilinear demosaic.  Returns linear RGB (may slightly exceed 1 before the caller's gamma).
    S=None with noise=False gives the noise-free mosaic/demosaic reference.
    """
    h, w = lin3.shape[:2]
    mean_y = float((lin3.reshape(-1, 3) @ LUMA).mean()) + 1e-9
    mos = _mosaic(lin3)
    if not noise:
        return _demosaic(mos)
    ch = _site_channel(h, w)
    scale = S * (QE_RGB[ch] / QE_MONO) / mean_y            # electrons per unit linear value, per site
    e = rng.poisson(mos * scale).astype(np.float64) + rng.normal(0.0, READ_E, (h, w))
    # Black-level pedestal: real sensors digitise (signal + offset) and subtract the offset later, so read noise
    # below zero is kept (no upward bias in dark pixels). Only the full well clips.
    e = np.minimum(e, FULL_WELL)
    dn_per_e = (2 ** ADC_BITS - 1) / FULL_WELL
    e = np.round(e * dn_per_e) / dn_per_e                  # 12-bit quantisation (2.34 e- per DN)
    off = 0.5                                              # keep negatives through the uint16 demosaic
    return _demosaic(np.clip(e / scale + off, 0, None)) - off


def image_rng(stem: str, tag: int, seed: int = SEED) -> np.random.Generator:
    """Per-image generator: identical noise for the same (image, condition) in every run."""
    return np.random.default_rng([seed, int(stem), int(tag)])


# ----------------------------------------------------------------------------- detection scoring
def iou(a, b):
    x0, y0 = np.maximum(a[0], b[:, 0]), np.maximum(a[1], b[:, 1])
    x1, y1 = np.minimum(a[2], b[:, 2]), np.minimum(a[3], b[:, 3])
    inter = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1]) - inter)


def match(gt: np.ndarray, det: np.ndarray, size_div: float = 1.0):
    """Greedy one-to-one matching in GT order (as evaluate.py).
    IoU threshold 0.3 when the object's effective short side (short side / size_div) is < 8 px, else 0.5.
    Returns (effective short sides, hit flags, number of unmatched detections)."""
    used = np.zeros(len(det), bool); eff, hits = [], []
    for b in gt:
        s = min(b[2] - b[0], b[3] - b[1]) / size_div
        thr = 0.3 if s < SMALL_PX else 0.5
        hit = False
        if len(det):
            ious = iou(b, det); ious[used] = 0; j = int(ious.argmax())
            if ious[j] >= thr:
                used[j] = hit = True
        eff.append(s); hits.append(hit)
    return np.array(eff), np.array(hits, bool), int((~used).sum())


def run_detector(model, stems: list[str], transform=None, size_div: float = 1.0, batch: int = 64,
                 conf: float = CONF) -> dict:
    """Runs a YOLO model on in-memory transformed images. transform(rgb_u8, stem) -> rgb_u8.
    Returns per-object arrays (in a fixed order) and the false-positive count."""
    eff_all, hit_all, fp, n_det = [], [], 0, 0
    for i in range(0, len(stems), batch):
        chunk = stems[i:i + batch]
        imgs = []
        for s in chunk:
            a = load_rgb(s)
            if transform is not None:
                a = transform(a, s)
            imgs.append(cv2.cvtColor(a, cv2.COLOR_RGB2BGR))        # Ultralytics expects BGR arrays
        res = model.predict(imgs, imgsz=IMGSZ, conf=conf, device=device(), verbose=False)
        for s, r in zip(chunk, res):
            det = r.boxes.xyxy.cpu().numpy(); n_det += len(det)
            e, h, f = match(load_gt_xyxy(s), det, size_div)
            eff_all.append(e); hit_all.append(h); fp += f
    eff = np.concatenate(eff_all); hits = np.concatenate(hit_all)
    return dict(eff=eff, hits=hits, fp=fp, n_det=n_det)


def summarize(r: dict, small_px: float = SMALL_PX) -> dict:
    hits, eff = r['hits'], r['eff']; tp = int(hits.sum())
    sm = eff <= small_px
    return dict(recall=prop(tp, len(hits)),
                recall_small=prop(int(hits[sm].sum()), int(sm.sum())),
                precision=prop(tp, tp + r['fp']),
                false_positives=int(r['fp']))


def fmt(p: dict, pct: bool = True) -> str:
    if p['value'] is None:
        return 'n/a'
    k = 100 if pct else 1
    return f"{k*p['value']:.1f} [{k*p['ci95'][0]:.1f}, {k*p['ci95'][1]:.1f}] (n={p['n']})"


# ----------------------------------------------------------------------------- distillation (X6)
TEACHER = {'model': None, 'w_cls': 2.0, 'w_box': 1.0, 'T': 1.0}

from ultralytics.nn.tasks import DetectionModel  # noqa: E402
from ultralytics.models.yolo.detect import DetectionTrainer  # noqa: E402


class DistillDetectionModel(DetectionModel):
    """DetectionModel whose training loss adds logit distillation from TEACHER['model'] (if set).

    Distilled on the pyramid levels the student shares with the teacher (P3-P5; the student's extra P2 level
    has no teacher counterpart):
      * class logits: BCE between student logits and teacher sigmoid probabilities (all anchors)
      * box (DFL) logits: KL(teacher || student) over the 16-bin distance distributions, weighted per anchor
        by the teacher's max class probability (focuses on objects, not empty background)
    Weights w_cls=2, w_box=1 and T=1 are untuned choices, fixed before running.
    """

    def loss(self, batch, preds=None):
        if getattr(self, 'criterion', None) is None:
            self.criterion = self.init_criterion()
        if preds is None:
            preds = self.forward(batch['img'])
        loss, items = self.criterion(preds, batch)
        t_model = TEACHER['model']
        if t_model is None:
            return loss, items
        p = preds[1] if isinstance(preds, tuple) else preds
        with torch.no_grad():
            t = t_model(batch['img'].to(next(t_model.parameters()).dtype))
            t = t[1] if isinstance(t, tuple) else t
        ss = [f.shape[2] * f.shape[3] for f in p['feats']]
        ts = [f.shape[2] * f.shape[3] for f in t['feats']]
        assert ss[-len(ts):] == ts, (ss, ts)
        off = sum(ss[:len(ss) - len(ts)])
        s_cls, t_cls = p['scores'][:, :, off:], t['scores'].detach()
        s_box, t_box = p['boxes'][:, :, off:], t['boxes'].detach()
        B = s_cls.shape[0]; R = s_box.shape[1] // 4; T = TEACHER['T']
        l_cls = F.binary_cross_entropy_with_logits(s_cls.float(), t_cls.float().sigmoid())
        sp = F.log_softmax(s_box.float().view(B, 4, R, -1) / T, 2)
        tp = F.softmax(t_box.float().view(B, 4, R, -1) / T, 2)
        kl = (tp * (tp.clamp_min(1e-9).log() - sp)).sum(2).mean(1)          # (B, N)
        w = t_cls.float().sigmoid().amax(1)                                   # (B, N)
        l_box = (kl * w).sum() / w.sum().clamp_min(1e-6)
        kd = TEACHER['w_cls'] * l_cls + TEACHER['w_box'] * l_box * (T ** 2)
        # Ultralytics returns a per-component loss vector (box, cls, dfl) x batch and sums it in the trainer;
        # spread kd evenly so the SUM grows by exactly kd x batch (adding kd to each element would triple it).
        return loss + kd * B / loss.numel(), items


class DistillTrainer(DetectionTrainer):
    def get_model(self, cfg=None, weights=None, verbose=True):
        model = DistillDetectionModel(cfg, nc=self.data['nc'], ch=self.data['channels'], verbose=False)
        if weights:
            model.load(weights)
        return model
