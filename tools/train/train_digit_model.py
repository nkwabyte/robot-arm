#!/usr/bin/env python3
"""Train the label-number reader (k-NN on glyph bitmaps) from the generated dataset.

    python tools/train_digit_model.py --dataset data/dataset --out output/models/digit_knn.npz

Uses the ground-truth label boxes of the *train* split to harvest glyph samples, then reports
reading accuracy on the *val* split (also from ground-truth label boxes, so this isolates the
number reader; end-to-end detection is measured by tools/evaluate_detector.py).
"""
import argparse
import csv
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from generate_dataset import BottleFactory  # noqa: E402
from main.vision.digits import DigitReader, extract_glyphs, glyph_features, train_model  # noqa: E402


def crop_label(img, box, margin=0.08):
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    x1, x2 = int(x1 - margin * w), int(x2 + margin * w)
    y1, y2 = int(y1 - margin * h), int(y2 + margin * h)
    H, W = img.shape[:2]
    return img[max(0, y1):min(H, y2), max(0, x1):min(W, x2)]


def synth_label(factory, number, rng):
    """A randomly degraded label image (size, tilt, blur, noise, lighting) for extra glyph samples."""
    patch = factory.label_patch(number)
    pad = int(0.1 * patch.shape[0])
    col = [int(c) for c in rng.integers(0, 255, 3)]
    img = cv2.copyMakeBorder(patch, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=col)
    h, w = img.shape[:2]
    M = cv2.getRotationMatrix2D((w / 2, h / 2), rng.normal(0, 4), 1.0)
    M[0, 1] += rng.uniform(-0.08, 0.08)
    img = cv2.warpAffine(img, M, (w, h), borderValue=col, flags=cv2.INTER_LINEAR)
    h_out = int(rng.uniform(22, 80))
    img = cv2.resize(img, (int(h_out * w / h), h_out), interpolation=cv2.INTER_AREA)
    img = img.astype(np.float32) * rng.uniform(0.5, 1.2)
    sigma = rng.uniform(0.0, 1.5) * h_out / 50
    if sigma > 0.2:
        img = cv2.GaussianBlur(img, (0, 0), sigma)
    img += rng.normal(0, rng.uniform(0, 5), img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def rows(dataset, split):
    with open(Path(dataset) / "annotations.csv") as f:
        for r in csv.DictReader(f):
            if r["split"] == split:
                yield r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", default="data/dataset")
    ap.add_argument("--out", default="output/models/digit_knn.npz")
    ap.add_argument("--augment", type=int, default=40, help="extra synthetic label renders per number")
    ap.add_argument("--seed", type=int, default=3)
    args = ap.parse_args()
    X, y, skipped = [], [], 0
    if args.augment:
        rng = np.random.default_rng(args.seed)
        factory = BottleFactory()
        for number in range(1, 21):
            text = str(number)
            for _ in range(args.augment):
                glyphs = extract_glyphs(synth_label(factory, number, rng))
                if len(glyphs) == len(text):
                    for (g, _), ch in zip(glyphs, text):
                        X.append(glyph_features(g))
                        y.append(int(ch))
        print(f"synthetic glyph samples: {len(X)}")
    for r in rows(args.dataset, "train"):
        img = cv2.imread(str(Path(args.dataset) / r["image"]))
        box = [int(r[k]) for k in ("label_x1", "label_y1", "label_x2", "label_y2")]
        if (box[3] - box[1]) < 22:                 # too small to read reliably
            skipped += 1
            continue
        text = str(int(r["number"]))
        glyphs = extract_glyphs(crop_label(img, box))
        if len(glyphs) != len(text):
            skipped += 1
            continue
        for (g, _), ch in zip(glyphs, text):
            X.append(glyph_features(g))
            y.append(int(ch))
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    d_ref = train_model(X, y, args.out)
    print(f"trained on {len(X)} glyphs from {len(X) - skipped} labels (skipped {skipped}); d_ref={d_ref:.3f}")

    reader = DigitReader(args.out)
    ok = tot = 0
    wrong = []
    for r in rows(args.dataset, "val"):
        img = cv2.imread(str(Path(args.dataset) / r["image"]))
        box = [int(r[k]) for k in ("label_x1", "label_y1", "label_x2", "label_y2")]
        if (box[3] - box[1]) < 22:
            continue
        tot += 1
        res = reader.read(crop_label(img, box))
        if res.number == int(r["number"]):
            ok += 1
        else:
            wrong.append((r["image"], r["number"], res.text))
    print(f"val label reading (ground-truth boxes, labels >=22px tall): {ok}/{tot} = {100 * ok / max(tot, 1):.1f}%")
    for w in wrong[:10]:
        print("  wrong:", w)


if __name__ == "__main__":
    main()
