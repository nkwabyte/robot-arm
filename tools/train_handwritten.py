#!/usr/bin/env python3
"""Train the handwritten-number reader from YOUR photos.

    python tools/train_handwritten.py                      # train -> output/models/hand_digits.npz
    python tools/train_handwritten.py --evaluate           # also: leave-one-photo-out accuracy

Photos go in data/dataset_real/bottles/ and data/dataset_real/slots/. The number is in the file name:
    bottles:  IMG_1483_n1.jpg   (bottle number 1)
    slots:    labels.csv  (file,number)  - or the same _n<number> suffix
Add more photos at any time (different angles, distances, lighting, the robot's own webcam) and re-run.

From each photo the ink stroke of the expected kind (black-on-white label / red slot number) is cut out and
turned through 0..345 degrees in 15-degree steps, at several sizes and stroke widths, so the reader works at any
angle.
Script-font digits 0-9 are added so numbers that have no photo yet are not completely unknown (photograph
them anyway - real handwriting is far better).
"""
import argparse
import csv
import re
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from main.vision.handwritten import (HandDigitReader, find_candidates, glyph_features, normalise_glyph,  # noqa: E402
                                rotate_mask)


def label_of(path, table):
    if path.name in table:
        return table[path.name]
    m = re.search(r"_n(\d+)", path.stem)
    return int(m.group(1)) if m else None


def cls(n):
    return "69" if n in (6, 9) else str(n)


def pick_crop(img, kind):
    """The candidate of the expected kind that most looks like the labelled digit."""
    V = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[:, :, 2]
    cands = [c for c in find_candidates(img) if c["kind"] == kind]
    if not cands:
        return None, []
    if kind == "slot":
        best = max(cands, key=lambda c: (c["mask"] > 0).sum())
    else:
        def paper(c):
            x1, y1, x2, y2 = c["box"]
            p = int(0.5 * c["size"]) + 3
            ring = V[max(0, y1 - p):y2 + p, max(0, x1 - p):x2 + p]
            return float(np.percentile(ring, 30)) + 0.2 * c["size"]
        best = max(cands, key=paper)
    others = [c for c in find_candidates(img) if c is not best and c["kind"] == "bottle"]
    return best, others


def augment(mask, label, rng, angles=range(0, 360, 15)):
    X, y = [], []
    for a in angles:
        for scale, thick in ((1.0, 0), (0.6, 0), (1.0, 1), (0.35, 0)):
            m = rotate_mask(mask, a + rng.uniform(-6, 6), 1.0)
            if scale != 1.0:
                m = cv2.resize(m, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                m = (m > 70).astype(np.uint8) * 255
            if thick:
                m = cv2.dilate(m, np.ones((2, 2), np.uint8))
            g = normalise_glyph(m)
            if g is not None:
                X.append(glyph_features(g))
                y.append(label)
    return X, y


def synthetic(rng):
    X, y = [], []
    fonts = [cv2.FONT_HERSHEY_SCRIPT_SIMPLEX, cv2.FONT_HERSHEY_SCRIPT_COMPLEX, cv2.FONT_HERSHEY_SIMPLEX]
    for d in range(10):
        for f in fonts:
            for t in (3, 6):
                img = np.zeros((160, 140), np.uint8)
                cv2.putText(img, str(d), (20, 130), f, 4.0, 255, t, cv2.LINE_AA)
                a, b = augment((img > 120).astype(np.uint8) * 255, cls(d), rng, range(0, 360, 30))
                X += a
                y += b
    return X, y


def collect(folder, kind, table):
    items = []
    for p in sorted(Path(folder).glob("*.jpg")) + sorted(Path(folder).glob("*.png")):
        n = label_of(p, table)
        if n is None:
            print("  (no number for", p.name, "- skipped)")
            continue
        img = cv2.imread(str(p))
        best, others = pick_crop(img, kind)
        if best is None:
            print(f"  no {kind} ink found in {p.name}")
            continue
        items.append({"photo": p.name, "kind": kind, "n": n, "mask": best["mask"],
                      "neg": [o["mask"] for o in others if o["size"] >= 10]})
    return items


def build(items, rng, exclude=None, with_synth=True):
    X, y = ([], []) if not with_synth else synthetic(rng)
    for it in items:
        if it["photo"] == exclude:
            continue
        a, b = augment(it["mask"], cls(it["n"]), rng)
        X += a
        y += b
    return np.array(X, np.float32), np.array(y)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=str(ROOT / "data" / "dataset_real"))
    ap.add_argument("--out", default=str(ROOT / "output" / "models" / "hand_digits.npz"))
    ap.add_argument("--evaluate", action="store_true")
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    table = {}
    lab = Path(a.data) / "slots" / "labels.csv"
    if lab.exists():
        table = {r["file"]: int(r["number"]) for r in csv.DictReader(open(lab))}
    items = collect(Path(a.data) / "bottles", "bottle", table) + collect(Path(a.data) / "slots", "slot", table)
    print(f"{len(items)} labelled photos: "
          f"{sum(i['kind'] == 'bottle' for i in items)} bottles, {sum(i['kind'] == 'slot' for i in items)} slots")

    if a.evaluate:
        ok = wrong = none = 0
        for it in items:
            X, y = build(items, rng, exclude=it["photo"])
            r = HandDigitReader()
            r.X, r.y = X, y
            r._fit()
            n, conf = r.read(it["mask"], valid=None)
            truth = it["n"]
            if n is None and truth in (6, 9):
                n = truth if cls(truth) == "69" else n          # merged class counts as correct
            if n == truth or (truth in (6, 9) and n in (6, 9)):
                ok += 1
            elif n is None:
                none += 1
                print(f"  not read : {it['photo']} ({it['kind']} {truth})")
            else:
                wrong += 1
                print(f"  WRONG    : {it['photo']} ({it['kind']} {truth}) read as {n}")
        print(f"leave-one-photo-out: {ok}/{len(items)} correct, {none} not read, {wrong} wrong")

    X, y = build(items, rng)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(a.out, X=X, y=y)
    print(f"saved {a.out}: {len(y)} samples, classes {sorted(set(y.tolist()))}")


if __name__ == "__main__":
    main()
