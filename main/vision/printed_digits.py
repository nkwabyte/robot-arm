"""Printed 1-3 digit label reader for test vials and workbench drop spots (Raspberry Pi 5 fast path).

Pipeline:
  1. `extract_label_crop(vial_bgr)` isolates the white paper sticker on a glass vial.
  2. `segment_digits(label_bgr)` extracts 1-3 upright digit masks left-to-right (splitting touching digits).
  3. `PrintedDigitReader` classifies each 32x32 HOG glyph using upright-trained kNN (-24..+24 deg),
     distinguishing 6 vs 9 deterministically and validating decoded numbers against `valid_ids`.
"""
from pathlib import Path

import cv2
import numpy as np

from .handwritten import glyph_features, normalise_glyph

NORM_H = 96


def extract_label_crop(vial_bgr: np.ndarray) -> np.ndarray:
    """Locate the bright white label patch inside a vial bounding box crop."""
    if vial_bgr is None or vial_bgr.size == 0:
        return vial_bgr
    H, W = vial_bgr.shape[:2]
    if H < 0.75 * W:
        return vial_bgr

    y1, y2 = int(H * 0.14), int(H * 0.90)
    x1, x2 = int(W * 0.04), int(W * 0.96)
    band = vial_bgr[y1:y2, x1:x2]
    if band.size == 0:
        return vial_bgr

    hsv = cv2.cvtColor(band, cv2.COLOR_BGR2HSV)
    v_chan, s_chan = hsv[:, :, 2], hsv[:, :, 1]
    thr_v = max(135, int(np.percentile(v_chan, 70) * 0.85))
    white = ((v_chan >= thr_v) & (s_chan <= 65)).astype(np.uint8) * 255
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    n, _, st, _ = cv2.connectedComponentsWithStats(white, 8)
    bh, bw = band.shape[:2]
    best = None
    best_score = -1.0
    for i in range(1, n):
        lx, ly, lw, lh, area = [int(v) for v in st[i]]
        if lw < 0.25 * bw or lh < 0.08 * bh or lh > 0.75 * bh:
            continue
        if lw > 0.96 * bw and lh > 0.92 * bh:
            continue
        # Prefer centered rectangular patches in the middle third of the vial
        cx = (lx + lw / 2.0) / bw
        score = area * (1.0 - 0.6 * abs(cx - 0.5))
        if score > best_score:
            best_score = score
            best = (lx, ly, lw, lh)

    if best is None:
        return vial_bgr[int(H * 0.30):int(H * 0.82), x1:x2]

    lx, ly, lw, lh = best
    pad_x, pad_y = int(0.08 * lw) + 2, int(0.10 * lh) + 2
    cx1 = max(0, x1 + lx - pad_x)
    cy1 = max(0, y1 + ly - pad_y)
    cx2 = min(W, x1 + lx + lw + pad_x)
    cy2 = min(H, y1 + ly + lh + pad_y)
    return vial_bgr[cy1:cy2, cx1:cx2]


def find_text_crop(vial_bgr: np.ndarray):
    """Crop around the printed number itself: dark strokes on a lighter background, below the (dark) cap.

    The white-patch finder above can lock onto the bright liquid of a clear vial instead of the label (in Webots it
    did on nearly every frame, and the glass was then read as "1" or "3"). Looking for the digits directly found the
    label on 75 of 84 simulated vial crops at 30-60 cm with no wrong reads, but on real photos it sometimes catches
    a neighbouring vial, so read_vial_crops only trusts it together with the white-patch crop. Returns None when no
    digit-sized dark strokes are found."""
    if vial_bgr is None or vial_bgr.size == 0:
        return None
    H, W = vial_bgr.shape[:2]
    if H < 20 or W < 10:
        return None
    v = cv2.cvtColor(vial_bgr, cv2.COLOR_BGR2HSV)[:, :, 2].astype(np.float32)
    rows = v[:, int(W * 0.2):int(W * 0.8)].mean(axis=1)
    top = 0
    for y in range(int(H * 0.5)):                   # the cap: dark rows at the top of the box
        if rows[y] < 90:
            top = y + 1
    y0 = min(H - 5, top + max(2, int(H * 0.03)))
    x0, x1 = int(W * 0.08), int(W * 0.92)
    reg = v[y0:, x0:x1]
    bg = cv2.blur(reg, (max(3, (x1 - x0) // 3) | 1, max(3, H // 8) | 1))
    mask = ((bg - reg) > 35).astype(np.uint8)        # clearly darker than the surroundings
    n, _, st, _ = cv2.connectedComponentsWithStats(mask, 8)
    comps = [tuple(int(t) for t in st[i]) for i in range(1, n)]
    comps = [c for c in comps if 0.035 * H <= c[3] <= 0.25 * H and c[3] >= 4 and c[2] <= 0.6 * (x1 - x0) and c[4] >= 6
             and c[3] >= 0.8 * c[2]]               # digits are taller than wide (glass edges and the liquid line are not)
    comps = [c for c in comps if c[4] >= 0.08 * c[3] * c[3]]  # real strokes, not a thin glass edge
    if not comps:
        return None
    big = max(comps, key=lambda c: c[3] * 10 + c[4])
    cy, gh0 = big[1] + big[3] / 2, big[3]
    grp, left, right = [big], big[0], big[0] + big[2]
    rest = [c for c in comps if c is not big and abs(c[1] + c[3] / 2 - cy) < 0.35 * gh0 and abs(c[3] - gh0) < 0.3 * gh0]
    grown = True
    while grown:                                   # neighbouring digits of the same number, side by side
        grown = False
        for c in list(rest):
            if c[0] <= right + 0.8 * gh0 and c[0] + c[2] >= left - 0.8 * gh0:
                grp.append(c); rest.remove(c)
                left, right = min(left, c[0]), max(right, c[0] + c[2])
                grown = True
    gx1, gx2 = min(c[0] for c in grp), max(c[0] + c[2] for c in grp)
    gy1, gy2 = min(c[1] for c in grp), max(c[1] + c[3] for c in grp)
    gh = gy2 - gy1
    px, py = int(0.6 * gh) + 2, int(0.5 * gh) + 2
    X1, X2 = max(0, x0 + gx1 - px), min(W, x0 + gx2 + px)
    Y1, Y2 = max(0, y0 + gy1 - py), min(H, y0 + gy2 + py)
    return vial_bgr[Y1:Y2, X1:X2]


def read_vial_crops(read_label, vial_bgr: np.ndarray, valid_ids=None) -> tuple:
    """Read the number on one vial box with `read_label`, from two independent label crops.

    The white-patch crop (extract_label_crop) and the crop around the located digits (find_text_crop) are both
    read. When both give a number they must agree, otherwise there is no number for this frame (one of them is
    reading glass, liquid or a neighbouring vial; the track votes over many frames anyway). When only one gives a
    number it is used; when neither does, the fixed bands of a tall box are tried (the original fallback).

    Measured on 37 labelled real vial photos: 1 wrong read (as before), 32 correct (36 before). On 77 Webots vial
    crops at 30-60 cm: 0 wrong (20 before), 71 correct (8 before)."""
    if vial_bgr is None or vial_bgr.size == 0:
        return None, 0.0
    n1, c1 = read_label(extract_label_crop(vial_bgr), valid_ids=valid_ids)
    text = find_text_crop(vial_bgr)
    n2, c2 = read_label(text, valid_ids=valid_ids) if text is not None and text.size else (None, 0.0)
    if n1 is not None and n2 is not None:
        return (n1, max(c1, c2)) if n1 == n2 else (None, 0.0)
    if n2 is not None:
        return n2, c2
    if n1 is not None:
        return n1, c1
    H, W = vial_bgr.shape[:2]
    if H > 1.25 * W:
        for y0f, y1f in ((0.44, 0.78), (0.28, 0.64)):
            sub = vial_bgr[int(H * y0f):int(H * y1f), int(W * 0.16):int(W * 0.84)]
            num, conf = read_label(sub, valid_ids=valid_ids)
            if num is not None:
                return num, conf
    return None, 0.0


def _split_wide_glyph(
    mask: np.ndarray, x: int, y: int, cw: int, ch: int, depth: int = 0
) -> list[tuple[np.ndarray, tuple[int, int, int, int]]]:
    if cw / max(ch, 1) <= 1.05 or depth >= 2:
        return [(mask, (x, y, cw, ch))]
    lo = int(cw * 0.25)
    hi = max(lo + 1, int(cw * 0.75))
    col = (mask[:, lo:hi] > 0).sum(axis=0)
    cut = lo + int(np.argmin(col))
    parts = []
    for part, off in ((mask[:, :cut], 0), (mask[:, cut:], cut)):
        if part.shape[1] >= 4 and (part > 0).any():
            ys, xs = np.where(part > 0)
            px1, py1 = int(xs.min()), int(ys.min())
            px2, py2 = int(xs.max()) + 1, int(ys.max()) + 1
            pw, ph = px2 - px1, py2 - py1
            sub = part[py1:py2, px1:px2]
            parts.extend(_split_wide_glyph(sub, x + off + px1, y + py1, pw, ph, depth + 1))
    return parts or [(mask, (x, y, cw, ch))]


def segment_digits(label_bgr: np.ndarray, max_digits: int = 3) -> list[np.ndarray]:
    """Extract 1..3 upright digit binary masks (left-to-right) from a label crop."""
    if label_bgr is None or label_bgr.size == 0:
        return []
    g = cv2.cvtColor(label_bgr, cv2.COLOR_BGR2GRAY) if label_bgr.ndim == 3 else label_bgr
    h, w = g.shape[:2]
    if h < 10 or w < 8:
        return []

    s = NORM_H / float(h)
    up = max(2.0, s) if h < NORM_H else s
    nw = max(10, int(round(w * up)))
    nh = max(NORM_H, int(round(h * up)))
    g_norm = cv2.resize(g, (nw, nh), interpolation=cv2.INTER_AREA if up < 1.0 else cv2.INTER_CUBIC)
    g_proc = cv2.GaussianBlur(g_norm, (3, 3), 0) if up <= 1.0 else g_norm
    _, bw = cv2.threshold(g_proc, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    if float((bw > 0).mean()) > 0.55:
        bw = cv2.adaptiveThreshold(g_proc, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, 25, 14)

    H, W = bw.shape
    n, lab, st, _ = cv2.connectedComponentsWithStats(bw, 8)
    raw_comps = []
    for i in range(1, n):
        x, y, cw, ch, area = [int(v) for v in st[i]]
        if ch < 0.10 * H or ch > 0.94 * H or cw < 3:
            continue
        if ch > 2.6 * cw and (x < 0.14 * W or x + cw > 0.86 * W):
            continue
        if cw > 2.6 * ch or area < 0.10 * cw * ch:
            continue
        if (x == 0 or y == 0 or x + cw >= W or y + ch >= H) and (area > 0.35 * cw * ch or ch > 2.2 * cw):
            continue
        mask = (lab[y:y + ch, x:x + cw] == i).astype(np.uint8) * 255
        raw_comps.extend(_split_wide_glyph(mask, x, y, cw, ch))

    if not raw_comps:
        return []

    raw_comps.sort(key=lambda item: item[1][0])
    groups: list[list[tuple[np.ndarray, tuple[int, int, int, int]]]] = []
    used: set[int] = set()
    for i, c in enumerate(raw_comps):
        if i in used:
            continue
        grp = [c]
        used.add(i)
        for j in range(i + 1, len(raw_comps)):
            if j in used or len(grp) >= max_digits:
                continue
            _, last_box = grp[-1]
            _, cur_box = raw_comps[j]
            hh = max(last_box[3], cur_box[3])
            gap = cur_box[0] - (last_box[0] + last_box[2])
            dy = abs((last_box[1] + last_box[3] / 2.0) - (cur_box[1] + cur_box[3] / 2.0))
            if abs(last_box[3] - cur_box[3]) <= 0.40 * hh and dy <= 0.35 * hh and -0.25 * hh <= gap <= 1.15 * hh:
                grp.append(raw_comps[j])
                used.add(j)
        groups.append(grp)

    best_grp = max(groups, key=lambda g_list: sum(box[2] * box[3] for _, box in g_list))
    return [m for m, _ in best_grp]


_CNN_LABELS = [str(d) for d in range(10)] + ["x"]


class PrintedDigitReader:
    """Fast upright 1-3 digit reader for printed vial labels (distinguishes 6 vs 9)."""

    def __init__(self, model_path=None, valid_ids=None, min_conf: float = 0.55, k: int = 5):
        self.k = k
        self.min_conf = float(min_conf)
        self.valid_ids = set(int(v) for v in valid_ids) if valid_ids else None
        self.X = self.y = None
        self.knn = None
        self._net = None
        self.labels: list[str] = []
        mp = Path(model_path) if model_path is not None else None
        if mp is not None and mp.exists():
            if mp.suffix.lower() == ".onnx":
                self._net = cv2.dnn.readNetFromONNX(str(mp))
                self.labels = list(_CNN_LABELS)
            else:
                d = np.load(str(mp), allow_pickle=False)
                self.X, self.y = d["X"].astype(np.float32), d["y"].astype(str)
                if len(self.X):
                    self._fit()

    def _fit(self) -> None:
        self.labels = sorted(set(self.y.tolist()))
        ids = np.array([self.labels.index(v) for v in self.y], np.float32)
        self.knn = cv2.ml.KNearest_create()
        self.knn.train(self.X, cv2.ml.ROW_SAMPLE, ids)

    @property
    def ready(self) -> bool:
        return self._net is not None or self.knn is not None

    def read_glyph(self, mask: np.ndarray) -> tuple[str | None, float]:
        if not self.ready:
            return None, 0.0
        g = normalise_glyph(mask)
        if g is None:
            return None, 0.0
        if self._net is not None:
            blob = (g.astype(np.float32) * (1.0 / 255.0))[None, None, :, :]
            self._net.setInput(blob)
            logits = self._net.forward().ravel().astype(np.float32)
            exps = np.exp(logits - float(np.max(logits)))
            probs = exps / float(np.sum(exps))
            idx = int(np.argmax(probs))
            lab = self.labels[idx]
            if lab == "x":
                return None, 0.0
            return lab, float(probs[idx])
        feat = glyph_features(g)[None, :]
        _, _, nb, dist = self.knn.findNearest(feat, self.k)
        if float(dist.ravel()[0]) > 9.5:
            return None, 0.0
        votes: dict[str, int] = {}
        for idx in nb.ravel().astype(int):
            lab = self.labels[idx]
            votes[lab] = votes.get(lab, 0) + 1
        lab, cnt = max(votes.items(), key=lambda kv: kv[1])
        if lab == "x":
            return None, 0.0
        return lab, cnt / float(self.k)

    def read_label(self, label_bgr: np.ndarray, valid_ids=None) -> tuple[int | None, float]:
        if not self.ready or label_bgr is None or label_bgr.size == 0:
            return None, 0.0
        glyphs = segment_digits(label_bgr)
        if not glyphs:
            return None, 0.0
        digits: list[str] = []
        confs: list[float] = []
        for mask in glyphs:
            ch, conf = self.read_glyph(mask)
            if ch is None or conf < self.min_conf:
                return None, 0.0
            digits.append(ch)
            confs.append(conf)
        num = int("".join(digits))
        if valid_ids is False:
            allowed = None
        elif valid_ids is not None:
            allowed = set(int(v) for v in valid_ids)
        else:
            allowed = self.valid_ids
        if allowed and num not in allowed:
            return None, 0.0
        return num, round(float(min(confs)), 3)

    def read_vial(self, vial_bgr: np.ndarray, valid_ids=None) -> tuple[int | None, float]:
        return read_vial_crops(self.read_label, vial_bgr, valid_ids)
