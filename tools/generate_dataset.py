#!/usr/bin/env python3
"""
Generate a synthetic dataset from the supplied sample-bottle photo.

The photo (data/assets/bottle_source.jpg) shows a clear glass vial with a black cap and a white
label reading "12".  This tool re-renders that label with every number from 1 to 20 and
places the bottle into many randomised camera frames (640x480 by default, like the robot's
webcam) with different backgrounds, lighting, blur, noise, tilt and distance.

Outputs (under --out, default ./data/dataset):
  reference/bottle_01.png ... bottle_20.png   clean numbered bottle images
  bottle_sheet_1_20.jpg                       contact sheet of the 20 references
  images/{train,val,test}/*.jpg               synthetic camera frames
  labels/{train,val,test}/*.txt               YOLO labels (class = number - 1, 20 classes)
  data.yaml                                   Ultralytics YOLO dataset file
  annotations.csv                             one row per bottle (box + label box + number)
  platform/images/*.jpg, platform/annotations.json
                                              frames of a platform with numbered slot markers
  dataset_summary.json                        counts per number and per split

Everything is generated from the one photo; real-camera accuracy must still be checked on the
robot (see README).
"""
import argparse
import csv
import json
import random
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "data" / "assets" / "bottle_source.jpg"

# ---- geometry measured on the 1046x1503 source photo (label shows "12") -------------------
LABEL_BOX = (366, 889, 677, 1097)       # x1, y1, x2, y2 of the white label
DIGIT_CENTER = (527, 1001)              # centre of the printed number
DIGIT_HEIGHT = 121                      # glyph height in px
BODY_BOX = (272, 6, 772, 1498)          # crop used as the bottle sprite (with small margin)
ORIG_DIGIT_REGION = (425, 925, 635, 1075)

FONT_CANDIDATES = [
    "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
    "/usr/share/fonts/liberation/LiberationSans-Bold.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf",
    "C:/Windows/Fonts/arialbd.ttf",
    "/Library/Fonts/Arial Bold.ttf",
    "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
]


def find_font():
    for p in FONT_CANDIDATES:
        if Path(p).exists():
            return p
    raise SystemExit("No bold sans-serif font found. Install fonts-liberation or fonts-dejavu.")


class BottleFactory:
    """Builds the bottle sprite for any label number from the single source photo."""

    def __init__(self):
        img = cv2.imread(str(SRC))
        if img is None:
            raise SystemExit(f"Cannot read {SRC}")
        self.photo = img
        self.H, self.W = img.shape[:2]
        font_path = find_font()
        # choose font size so that digits are DIGIT_HEIGHT px tall
        probe = ImageFont.truetype(font_path, 100)
        bb = probe.getbbox("8")
        self.font = ImageFont.truetype(font_path, int(round(100 * DIGIT_HEIGHT / (bb[3] - bb[1]))))
        self.clean = self._remove_digits(img)
        self.silhouette = self._silhouette(img)
        self.opaque_static = self._opaque_mask(img)

    # -- preparation -------------------------------------------------------------------------
    def _remove_digits(self, img):
        x1, y1, x2, y2 = ORIG_DIGIT_REGION
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        mask = np.zeros(g.shape, np.uint8)
        mask[y1:y2, x1:x2] = (g[y1:y2, x1:x2] < 150).astype(np.uint8) * 255
        mask = cv2.dilate(mask, np.ones((9, 9), np.uint8))
        return cv2.inpaint(img, mask, 6, cv2.INPAINT_TELEA)

    def _silhouette(self, img):
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        bg = (g >= 247).astype(np.uint8)
        # flood-fill the background from the image corner
        ff = bg.copy()
        mask = np.zeros((self.H + 2, self.W + 2), np.uint8)
        cv2.floodFill(ff, mask, (2, self.H // 2), 2)
        background = (ff == 2)
        sil = (~background).astype(np.uint8)
        sil = cv2.morphologyEx(sil, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        # keep only the bottle area (drop JPEG specks elsewhere)
        keep = np.zeros_like(sil)
        x1, y1, x2, y2 = BODY_BOX
        keep[y1:y2, x1:x2] = sil[y1:y2, x1:x2]
        # fill holes inside
        cnts, _ = cv2.findContours(keep, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = np.zeros_like(keep)
        if cnts:
            c = max(cnts, key=cv2.contourArea)
            cv2.drawContours(out, [c], -1, 1, -1)
        return out.astype(np.float32)

    def _opaque_mask(self, img):
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        op = (g < 120).astype(np.uint8)          # black cap
        op = cv2.morphologyEx(op, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        # the cap is a solid body: fill it
        cap = np.zeros_like(op)
        x1, y1, x2, y2 = 276, 8, 772, 256
        cap[y1:y2, x1:x2] = op[y1:y2, x1:x2]
        cnts, _ = cv2.findContours(cap, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        capf = np.zeros_like(cap)
        if cnts:
            cv2.drawContours(capf, [max(cnts, key=cv2.contourArea)], -1, 1, -1)
        # the paper label is opaque too
        lab = np.zeros_like(cap)
        lx1, ly1, lx2, ly2 = LABEL_BOX
        cv2.rectangle(lab, (lx1 + 12, ly1), (lx2 - 12, ly2), 1, -1)
        cv2.rectangle(lab, (lx1, ly1 + 12), (lx2, ly2 - 12), 1, -1)
        for cx, cy in [(lx1 + 12, ly1 + 12), (lx2 - 12, ly1 + 12), (lx1 + 12, ly2 - 12), (lx2 - 12, ly2 - 12)]:
            cv2.circle(lab, (cx, cy), 12, 1, -1)
        op = np.clip(capf + lab, 0, 1).astype(np.float32)
        return cv2.GaussianBlur(op, (0, 0), 1.5)

    # -- rendering ---------------------------------------------------------------------------
    def render_digits(self, base, number, jitter=0.0):
        """Draw `number` on the label of `base` (BGR uint8). Returns a new image."""
        text = str(number)
        layer = Image.new("L", (self.W, self.H), 0)
        d = ImageDraw.Draw(layer)
        bb = d.textbbox((0, 0), text, font=self.font)
        w, h = bb[2] - bb[0], bb[3] - bb[1]
        cx, cy = DIGIT_CENTER
        cx += jitter * random.uniform(-6, 6)
        cy += jitter * random.uniform(-6, 6)
        d.text((cx - w / 2 - bb[0], cy - h / 2 - bb[1]), text, font=self.font, fill=255)
        m = np.asarray(layer, dtype=np.float32) / 255.0
        m = cv2.GaussianBlur(m, (0, 0), 1.1)[..., None]
        ink = np.array([16, 16, 18], np.float32)
        out = base.astype(np.float32) * (1 - m) + ink * m
        return np.clip(out, 0, 255).astype(np.uint8)

    def numbered(self, number, jitter=0.0):
        return self.render_digits(self.clean, number, jitter)

    def sprite(self, number, target_h=520, jitter=0.0):
        """Return (bgr, opaque, silhouette, label_box, bottle_box) cropped & scaled to target_h."""
        x1, y1, x2, y2 = BODY_BOX
        bgr = self.numbered(number, jitter)[y1:y2, x1:x2]
        op = self.opaque_static[y1:y2, x1:x2]
        # the printed digits are opaque as well
        g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        digits = np.zeros_like(op)
        lx1, ly1, lx2, ly2 = LABEL_BOX
        digits[ly1 - y1:ly2 - y1, lx1 - x1:lx2 - x1] = 1.0
        op = np.maximum(op, digits * (g < 200).astype(np.float32))
        sil = self.silhouette[y1:y2, x1:x2]
        s = target_h / bgr.shape[0]
        size = (int(round(bgr.shape[1] * s)), target_h)
        bgr = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        op = cv2.resize(op, size, interpolation=cv2.INTER_AREA)
        sil = cv2.resize(sil, size, interpolation=cv2.INTER_AREA)
        lb = [(LABEL_BOX[0] - x1) * s, (LABEL_BOX[1] - y1) * s, (LABEL_BOX[2] - x1) * s, (LABEL_BOX[3] - y1) * s]
        return bgr, op, sil, lb

    def label_patch(self, number):
        """Label face only (used as the numbered cards on the platform)."""
        lx1, ly1, lx2, ly2 = LABEL_BOX
        return self.numbered(number)[ly1:ly2, lx1:lx2].copy()


# ---- background / scene ---------------------------------------------------------------------
def smooth_noise(h, w, scale, rng):
    small = rng.random((max(2, h // scale + 2), max(2, w // scale + 2))).astype(np.float32)
    return cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC)


def make_background(W, H, rng, kind=None):
    kind = kind or rng.choice(["table", "table", "mat", "lab", "dark", "wood"])
    horizon = int(rng.uniform(0.22, 0.5) * H)
    img = np.zeros((H, W, 3), np.float32)
    wall = np.array(rng.uniform(0.35, 0.9, 3), np.float32)
    if kind == "lab":
        floor = np.array(rng.uniform(0.82, 0.97, 3), np.float32)
    elif kind == "dark":
        floor = np.array(rng.uniform(0.05, 0.22, 3), np.float32)
    elif kind == "mat":
        base = rng.uniform(0.15, 0.7)
        floor = np.array([base * rng.uniform(0.7, 1.3) for _ in range(3)], np.float32)
    elif kind == "wood":
        floor = np.array([rng.uniform(0.45, 0.65), rng.uniform(0.3, 0.45), rng.uniform(0.15, 0.3)], np.float32)[::-1]
    else:
        floor = np.array(rng.uniform(0.3, 0.8, 3), np.float32)
    img[:horizon] = wall
    img[horizon:] = floor
    tex = smooth_noise(H, W, 40, rng)[..., None] * 0.25 + smooth_noise(H, W, 8, rng)[..., None] * 0.08
    img += tex - 0.16
    if kind == "wood":
        grain = smooth_noise(H, W, 3, rng)
        grain = cv2.resize(grain[:, : W // 12], (W, H), interpolation=cv2.INTER_LINEAR)
        img[horizon:] += (grain[horizon:, :, None] - 0.5) * 0.18
    # distractor shapes (some deliberately dark/boxy so the detector must be selective)
    for _ in range(int(rng.integers(0, 6))):
        x, y = int(rng.integers(0, W)), int(rng.integers(0, H))
        w, h = int(rng.integers(15, 140)), int(rng.integers(15, 120))
        colour = rng.uniform(0.0, 1.0, 3) if rng.random() < 0.7 else np.full(3, rng.uniform(0.0, 0.15))
        layer = np.zeros((H, W), np.float32)
        if rng.random() < 0.6:
            cv2.rectangle(layer, (x, y), (x + w, y + h), 1.0, -1)
        else:
            cv2.ellipse(layer, (x, y), (w // 2, h // 2), 0, 0, 360, 1.0, -1)
        layer = cv2.GaussianBlur(layer, (0, 0), rng.uniform(0.5, 3.0))[..., None]
        img = img * (1 - layer) + colour.astype(np.float32) * layer
    return np.clip(img, 0, 1), horizon


def warp_sprite(bgr, op, sil, label_box, out_h, angle, keystone, rng):
    """Scale to out_h, rotate, apply slight keystone. Returns warped arrays + transform."""
    h0, w0 = bgr.shape[:2]
    s = out_h / h0
    w1 = int(round(w0 * s))
    src = np.float32([[0, 0], [w0, 0], [w0, h0], [0, h0]])
    dst = np.float32([[0, 0], [w1, 0], [w1, out_h], [0, out_h]])
    k = keystone * w1
    dst[0, 0] += k
    dst[1, 0] -= k
    dst[2, 0] -= k * 0.3
    dst[3, 0] += k * 0.3
    # rotation about the centre
    c = dst.mean(0)
    th = np.deg2rad(angle)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]], np.float32)
    dst = (dst - c) @ R.T + c
    mn = dst.min(0)
    dst -= mn
    out_w, out_hh = int(np.ceil(dst[:, 0].max())) + 2, int(np.ceil(dst[:, 1].max())) + 2
    M = cv2.getPerspectiveTransform(src, dst)
    bgr_w = cv2.warpPerspective(bgr, M, (out_w, out_hh), flags=cv2.INTER_AREA if s < 1 else cv2.INTER_LINEAR,
                                borderValue=(254, 254, 254))
    op_w = cv2.warpPerspective(op, M, (out_w, out_hh), flags=cv2.INTER_LINEAR)
    sil_w = cv2.warpPerspective(sil, M, (out_w, out_hh), flags=cv2.INTER_LINEAR)
    lb = np.float32([[label_box[0], label_box[1]], [label_box[2], label_box[1]],
                     [label_box[2], label_box[3]], [label_box[0], label_box[3]]]).reshape(-1, 1, 2)
    lb_w = cv2.perspectiveTransform(lb, M).reshape(-1, 2)
    return bgr_w, op_w, sil_w, lb_w


def composite(frame, sprite, x, y, rng):
    """Alpha/multiply-composite a warped bottle sprite onto frame (float 0..1) at top-left x, y."""
    bgr, op, sil, _ = sprite
    h, w = bgr.shape[:2]
    H, W = frame.shape[:2]
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(W, x + w), min(H, y + h)
    if x1 <= x0 or y1 <= y0:
        return frame
    sx0, sy0 = x0 - x, y0 - y
    roi = frame[y0:y1, x0:x1]
    photo = bgr[sy0:sy0 + (y1 - y0), sx0:sx0 + (x1 - x0)].astype(np.float32) / 255.0
    A = op[sy0:sy0 + (y1 - y0), sx0:sx0 + (x1 - x0), None]
    S = sil[sy0:sy0 + (y1 - y0), sx0:sx0 + (x1 - x0), None]
    S = np.clip(S, 0, 1)
    mult = np.clip(photo / 0.996, 0, 1)          # clear glass: darkens whatever is behind it
    inside = A * photo + (1 - A) * roi * mult
    frame[y0:y1, x0:x1] = roi * (1 - S) + inside * S
    return frame


def draw_shadow(frame, cx, base_y, width, rng):
    H, W = frame.shape[:2]
    layer = np.zeros((H, W), np.float32)
    cv2.ellipse(layer, (int(cx), int(base_y)), (int(width * 0.65), max(2, int(width * 0.14))), 0, 0, 360, 1.0, -1)
    layer = cv2.GaussianBlur(layer, (0, 0), max(1.0, width * 0.06))
    frame *= (1 - rng.uniform(0.25, 0.55) * layer)[..., None]
    return frame


def photometric(frame, rng, strong=False):
    gain = rng.uniform(0.55, 1.25)
    gamma = rng.uniform(0.8, 1.25)
    cast = rng.uniform(0.9, 1.1, 3).astype(np.float32)
    f = np.clip(frame * gain, 0, 1) ** gamma * cast
    H, W = f.shape[:2]
    yy, xx = np.mgrid[0:H, 0:W]
    vign = 1 - 0.25 * ((xx - W / 2) ** 2 / (W / 2) ** 2 + (yy - H / 2) ** 2 / (H / 2) ** 2) * rng.uniform(0, 1)
    f = f * vign[..., None]
    if rng.random() < 0.7:
        f = cv2.GaussianBlur(f, (0, 0), rng.uniform(0.3, 1.8 if not strong else 2.4))
    if rng.random() < 0.2:
        L = int(rng.integers(5, 15))
        k = np.zeros((L, L), np.float32)
        k[L // 2, :] = 1 / L
        M = cv2.getRotationMatrix2D((L / 2 - 0.5, L / 2 - 0.5), rng.uniform(0, 180), 1)
        k = cv2.warpAffine(k, M, (L, L))
        k /= max(k.sum(), 1e-6)
        f = cv2.filter2D(f, -1, k)
    f = f + rng.normal(0, rng.uniform(0.0, 0.025), f.shape).astype(np.float32)
    return np.clip(f, 0, 1)


def bbox_of(mask, thr=0.35):
    ys, xs = np.where(mask > thr)
    if len(xs) == 0:
        return None
    return xs.min(), ys.min(), xs.max() + 1, ys.max() + 1


class NumberPool:
    """Balanced draw of numbers 1..20."""

    def __init__(self, rng, lo=1, hi=20):
        self.rng, self.lo, self.hi, self.pool = rng, lo, hi, []

    def next(self):
        if not self.pool:
            self.pool = list(self.rng.permutation(np.arange(self.lo, self.hi + 1)))
        return int(self.pool.pop())


def generate_frame(factory, rng, numbers, W=640, H=480, strong=False, bg_kind=None):
    frame, horizon = make_background(W, H, rng, bg_kind)
    placed = []          # (x1,y1,x2,y2)
    records = []
    for number in numbers:
        for _ in range(60):
            h = float(np.exp(rng.uniform(np.log(95), np.log(400))))
            r = rng.uniform(0.35, 1.3)                 # camera height / bottle height
            base_y = horizon + h * r
            if base_y > H - 3 or base_y - h < 2:
                continue
            angle = rng.normal(0, 3.5)
            keystone = rng.uniform(-0.03, 0.03)
            bgr, op, sil, lb = factory.sprite(number, target_h=520, jitter=1.0)
            sp = warp_sprite(bgr, op, sil, lb, int(round(h)), angle, keystone, rng)
            sh, sw = sp[0].shape[:2]
            x = int(rng.uniform(4, W - sw - 4)) if W - sw - 8 > 0 else 0
            y = int(round(base_y - h))
            box = bbox_of(sp[2])
            if box is None:
                continue
            gb = (x + box[0], y + box[1], x + box[2], y + box[3])
            if any(not (gb[2] + 6 < p[0] or gb[0] - 6 > p[2] or gb[3] < p[1] or gb[1] > p[3]) for p in placed):
                continue
            if gb[0] < 1 or gb[1] < 1 or gb[2] > W - 1 or gb[3] > H - 1:
                continue
            placed.append(gb)
            frame = draw_shadow(frame, x + sw / 2, gb[3] - 2, gb[2] - gb[0], rng)
            frame = composite(frame, sp, x, y, rng)
            lbox = sp[3]
            records.append({
                "number": number,
                "box": [int(gb[0]), int(gb[1]), int(gb[2]), int(gb[3])],
                "label_box": [int(x + lbox[:, 0].min()), int(y + lbox[:, 1].min()),
                              int(x + lbox[:, 0].max()), int(y + lbox[:, 1].max())],
            })
            break
    frame = photometric(frame, rng, strong)
    return frame, records


def generate_platform_frame(factory, rng, W=640, H=480):
    frame, horizon = make_background(W, H, rng, rng.choice(["table", "mat", "wood", "lab"]))
    n_cards = int(rng.integers(3, 7))
    start = int(rng.integers(1, 20 - n_cards + 2))
    nums = list(range(start, start + n_cards))
    card_w = int(rng.uniform(70, 150))
    gap = int(card_w * rng.uniform(0.15, 0.5))
    total = n_cards * card_w + (n_cards - 1) * gap
    if total > W - 20:
        card_w = (W - 20 - (n_cards - 1) * gap) // n_cards
        total = n_cards * card_w + (n_cards - 1) * gap
    card_h = int(card_w * 0.668)
    x0 = int(rng.uniform(5, max(6, W - total - 5)))
    y0 = int(np.clip(horizon + rng.uniform(10, 120), 20, H - card_h - 40))
    board = np.zeros((H, W), np.float32)
    cv2.rectangle(board, (x0 - 12, y0 - 14), (x0 + total + 12, y0 + card_h + 26), 1.0, -1)
    colour = rng.uniform(0.05, 0.5, 3).astype(np.float32)
    frame = frame * (1 - board[..., None]) + colour * board[..., None]
    marks = []
    for i, n in enumerate(nums):
        patch = factory.label_patch(n)
        patch = cv2.resize(patch, (card_w, card_h), interpolation=cv2.INTER_AREA)
        cx = x0 + i * (card_w + gap)
        frame[y0:y0 + card_h, cx:cx + card_w] = patch.astype(np.float32) / 255.0
        marks.append({"number": n, "box": [cx, y0, cx + card_w, y0 + card_h]})
    frame = photometric(frame, rng)
    return frame, marks


def save_jpg(path, frame, rng):
    q = int(rng.integers(60, 96))
    cv2.imwrite(str(path), (frame * 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, q])


def yolo_line(cls, box, W, H):
    x1, y1, x2, y2 = box
    return f"{cls} {(x1 + x2) / 2 / W:.6f} {(y1 + y2) / 2 / H:.6f} {(x2 - x1) / W:.6f} {(y2 - y1) / H:.6f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="data/dataset")
    ap.add_argument("--train", type=int, default=480, help="training frames")
    ap.add_argument("--val", type=int, default=120, help="validation frames")
    ap.add_argument("--test", type=int, default=100, help="held-out test frames")
    ap.add_argument("--platform", type=int, default=40, help="platform marker frames")
    ap.add_argument("--negatives", type=float, default=0.05, help="fraction of frames with no bottle")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    args = ap.parse_args()

    random.seed(args.seed)
    rng = np.random.default_rng(args.seed)
    out = Path(args.out)
    for sub in ["reference", "platform/images"] + [f"{k}/{s}" for k in ("images", "labels") for s in ("train", "val", "test")]:
        (out / sub).mkdir(parents=True, exist_ok=True)
    factory = BottleFactory()

    # 1) clean references 1..20 + contact sheet
    tiles = []
    for n in range(1, 21):
        img = factory.numbered(n)
        small = cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2), interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(out / "reference" / f"bottle_{n:02d}.png"), small)
        tiles.append(cv2.resize(img, (140, 200), interpolation=cv2.INTER_AREA))
    rows = [np.hstack(tiles[i * 5:(i + 1) * 5]) for i in range(4)]
    cv2.imwrite(str(out / "bottle_sheet_1_20.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 92])

    # 2) detection frames
    pool = NumberPool(rng)
    rows_csv, counts = [], {"train": {}, "val": {}, "test": {}}
    total = args.train + args.val + args.test
    split_of = ["val"] * args.val + ["train"] * args.train + ["test"] * args.test
    rng.shuffle(split_of)
    for i in range(total):
        split = split_of[i]
        if rng.random() < args.negatives:
            k = 0
        else:
            k = int(rng.choice([1, 1, 2, 2, 3]))
        numbers = [pool.next() for _ in range(k)]
        frame, recs = generate_frame(factory, rng, numbers, args.width, args.height)
        name = f"frame_{i:04d}"
        save_jpg(out / "images" / split / f"{name}.jpg", frame, rng)
        lines = []
        for r in recs:
            lines.append(yolo_line(r["number"] - 1, r["box"], args.width, args.height))
            counts[split][r["number"]] = counts[split].get(r["number"], 0) + 1
            rows_csv.append([split, f"images/{split}/{name}.jpg", r["number"], r["number"] - 1, *r["box"], *r["label_box"]])
        (out / "labels" / split / f"{name}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))

    with open(out / "annotations.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["split", "image", "number", "class_id", "x1", "y1", "x2", "y2", "label_x1", "label_y1", "label_x2", "label_y2"])
        w.writerows(rows_csv)

    (out / "data.yaml").write_text(
        "path: .\ntrain: images/train\nval: images/val\ntest: images/test\nnc: 20\nnames:\n"
        + "".join(f"  {i}: '{i + 1}'\n" for i in range(20)))

    # 3) platform marker frames
    plat = []
    for i in range(args.platform):
        frame, marks = generate_platform_frame(factory, rng, args.width, args.height)
        name = f"platform_{i:03d}.jpg"
        save_jpg(out / "platform" / "images" / name, frame, rng)
        plat.append({"image": f"platform/images/{name}", "markers": marks})
    (out / "platform" / "annotations.json").write_text(json.dumps(plat, indent=1))

    summary = {
        "source_photo": "data/assets/bottle_source.jpg (label originally '12')",
        "numbers": "1..20", "frame_size": [args.width, args.height], "seed": args.seed,
        "frames": {"train": args.train, "val": args.val, "test": args.test, "platform": args.platform},
        "instances_per_number": {s: {str(k): counts[s].get(k, 0) for k in range(1, 21)} for s in counts},
        "instances_total": {s: sum(counts[s].values()) for s in counts},
    }
    (out / "dataset_summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps({k: summary[k] for k in ("frames", "instances_total")}))


if __name__ == "__main__":
    main()
