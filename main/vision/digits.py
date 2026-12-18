"""Reads the 1-2 digit number printed on a bottle label or a platform card.

Pipeline: normalise crop -> Otsu threshold -> connected components (glyphs) -> k-NN on a
16x24 glyph bitmap (+ aspect ratio).  The k-NN model is trained from the synthetic dataset by
tools/train_digit_model.py.  If no model file exists, Tesseract is used when installed.
"""
from dataclasses import dataclass, field
from pathlib import Path
import re

import cv2
import numpy as np

try:
    import pytesseract
except ImportError:                                  # pragma: no cover
    pytesseract = None

NORM_H = 120
FEAT_W, FEAT_H = 16, 24
ASPECT_WEIGHT = 3.0
K = 5


@dataclass
class NumberRead:
    number: int = None
    conf: float = 0.0
    text: str = ""
    glyph_boxes: list = field(default_factory=list)


def extract_glyphs(crop_bgr):
    """Return list of (binary_glyph_uint8, (x, y, w, h)) sorted left to right, in NORM_H space."""
    if crop_bgr is None or crop_bgr.size == 0:
        return []
    g = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY) if crop_bgr.ndim == 3 else crop_bgr
    h, w = g.shape[:2]
    if h < 8 or w < 8:
        return []
    s = NORM_H / h
    g = cv2.resize(g, (max(8, int(round(w * s))), NORM_H),
                   interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_CUBIC)
    g = cv2.GaussianBlur(g, (3, 3), 0)
    _, bw = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    H, W = bw.shape
    n, lab, st, _ = cv2.connectedComponentsWithStats(bw, connectivity=8)
    comps = []
    for i in range(1, n):
        x, y, cw, ch, area = st[i]
        if ch < 0.30 * H or ch > 0.96 * H:
            continue
        if cw > 1.45 * ch or area < 0.12 * cw * ch:
            continue
        if x <= 0 or y <= 0 or x + cw >= W or y + ch >= H:     # touches border: card edge / shadow
            continue
        comps.append((x, y, cw, ch, i))
    glyphs = []
    for x, y, cw, ch, i in sorted(comps):
        mask = (lab[y:y + ch, x:x + cw] == i).astype(np.uint8) * 255
        if cw / ch > 1.0:                                     # two touching digits: split at thinnest column
            lo, hi = int(cw * 0.35), max(int(cw * 0.65), int(cw * 0.35) + 1)
            col = (mask[:, lo:hi] > 0).sum(axis=0)
            cut = lo + int(np.argmin(col))
            for part, off in ((mask[:, :cut], 0), (mask[:, cut:], cut)):
                if part.shape[1] >= 3 and (part > 0).any():
                    ys, xs = np.where(part > 0)
                    glyphs.append((part[ys.min():ys.max() + 1, xs.min():xs.max() + 1],
                                   (x + off + xs.min(), y + ys.min(), xs.max() - xs.min() + 1, ys.max() - ys.min() + 1)))
        else:
            glyphs.append((mask, (x, y, cw, ch)))
    return glyphs


def glyph_features(glyph):
    h, w = glyph.shape[:2]
    small = cv2.resize(glyph, (FEAT_W, FEAT_H), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
    return np.concatenate([small.ravel(), [ASPECT_WEIGHT * w / max(h, 1)]]).astype(np.float32)


class DigitReader:
    def __init__(self, model_path=None, vmin=1, vmax=20, use_tesseract=True):
        self.vmin, self.vmax = vmin, vmax
        self.use_tesseract = use_tesseract and pytesseract is not None
        self.X = self.y = None
        self.d_ref = 1.0
        if model_path and Path(model_path).exists():
            m = np.load(model_path)
            self.X, self.y, self.d_ref = m["X"].astype(np.float32), m["y"].astype(np.int16), float(m["d_ref"])

    @property
    def has_model(self):
        return self.X is not None

    def _classify(self, feat):
        d = np.sqrt(((self.X - feat) ** 2).sum(axis=1))
        idx = np.argsort(d)[:K]
        votes = {}
        for j in idx:
            votes[int(self.y[j])] = votes.get(int(self.y[j]), 0.0) + 1.0 / (d[j] + 1e-3)
        digit = max(votes, key=votes.get)
        share = votes[digit] / sum(votes.values())
        d1 = float(d[idx[0]])
        conf = share * (1.0 - min(0.6, d1 / (3.0 * self.d_ref)))
        return digit, float(conf), d1

    def _tesseract(self, crop):
        g = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        g = cv2.resize(g, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        _, th = cv2.threshold(cv2.GaussianBlur(g, (3, 3), 0), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        th = cv2.copyMakeBorder(th, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
        txt = pytesseract.image_to_string(th, config="--psm 7 -c tessedit_char_whitelist=0123456789")
        return re.sub(r"[^0-9]", "", txt)

    def read(self, crop_bgr):
        glyphs = extract_glyphs(crop_bgr)
        res = NumberRead(glyph_boxes=[b for _, b in glyphs])
        if self.has_model and 1 <= len(glyphs) <= len(str(self.vmax)):
            digits, confs = [], []
            for g, _ in glyphs:
                dgt, c, _ = self._classify(glyph_features(g))
                digits.append(str(dgt))
                confs.append(c)
            res.text = "".join(digits)
            res.conf = float(min(confs))
        elif not self.has_model and self.use_tesseract:
            res.text = self._tesseract(crop_bgr)
            res.conf = 0.6 if res.text else 0.0
        if res.text:
            val = int(res.text)
            if self.vmin <= val <= self.vmax and not (len(res.text) > 1 and res.text.startswith("0")):
                res.number = val
            else:
                res.number, res.conf = None, 0.0
        return res


def train_model(samples_X, samples_y, out_path):
    """Save a k-NN model. d_ref = median nearest-neighbour distance among training samples."""
    X = np.asarray(samples_X, np.float32)
    y = np.asarray(samples_y, np.int16)
    sub = np.random.default_rng(0).choice(len(X), size=min(len(X), 400), replace=False)
    ds = []
    for i in sub:
        d = np.sqrt(((X - X[i]) ** 2).sum(axis=1))
        d[i] = np.inf
        ds.append(d.min())
    d_ref = float(np.median(ds))
    np.savez_compressed(out_path, X=X, y=y, d_ref=d_ref)
    return d_ref
