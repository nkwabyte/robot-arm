#!/usr/bin/env python3
"""Measure the classical detector on a dataset split (default: held-out 'test').

    python tools/evaluate_detector.py --dataset data/dataset --split test

Reports, over ground-truth bottles: detection recall (IoU >= 0.5), number accuracy among detected
bottles, and false positives.  Results are broken down by bottle height in pixels because small,
distant bottles have unreadable labels.  Platform frames are scored separately.
"""
import argparse
import csv
import json
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from main.vision.digits import DigitReader  # noqa: E402
from main.vision import ClassicalDetector, iou  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", default="data/dataset")
    ap.add_argument("--split", default="test")
    ap.add_argument("--model", default="output/models/digit_knn.npz")
    ap.add_argument("--min-height", type=int, default=150, help="'readable range' threshold in px")
    args = ap.parse_args()
    ds = Path(args.dataset)
    det = ClassicalDetector(DigitReader(args.model))

    gt = defaultdict(list)
    n_frames = set()
    with open(ds / "annotations.csv") as f:
        for r in csv.DictReader(f):
            if r["split"] == args.split:
                gt[r["image"]].append((int(r["number"]), [int(r[k]) for k in ("x1", "y1", "x2", "y2")]))
    imgs = sorted((ds / "images" / args.split).glob("*.jpg"))
    stats = defaultdict(lambda: {"gt": 0, "found": 0, "num_ok": 0, "found_unlabeled": 0})
    fp_confirmed = fp_cap_only = 0
    t0 = time.time()
    for p in imgs:
        rel = f"images/{args.split}/{p.name}"
        frame = cv2.imread(str(p))
        bottles, markers = det.detect(frame)
        matched = set()
        for number, box in gt.get(rel, []):
            h = box[3] - box[1]
            key = "near (>= %dpx)" % args.min_height if h >= args.min_height else "far (< %dpx)" % args.min_height
            for k in (key, "all"):
                stats[k]["gt"] += 1
            best, bi = 0.5, None
            for i, b in enumerate(bottles):
                s = iou(box, b["box"])
                if s >= best:
                    best, bi = s, i
            if bi is not None:
                matched.add(bi)
                b = bottles[bi]
                for k in (key, "all"):
                    stats[k]["found"] += 1
                    if b["number"] is None:
                        stats[k]["found_unlabeled"] += 1
                    elif b["number"] == number:
                        stats[k]["num_ok"] += 1
        for i, b in enumerate(bottles):
            if i not in matched:
                if b["number"] is None:
                    fp_cap_only += 1
                else:
                    fp_confirmed += 1
    dt = (time.time() - t0) / max(len(imgs), 1)
    print(f"split={args.split}: {len(imgs)} frames, {dt * 1000:.0f} ms/frame on this machine")
    for k in sorted(stats):
        s = stats[k]
        print(f"  {k:>14}: bottles={s['gt']:3d}  detected={s['found']:3d} ({100 * s['found'] / max(s['gt'], 1):.0f}%)  "
              f"correct number={s['num_ok']:3d} ({100 * s['num_ok'] / max(s['found'], 1):.0f}% of detected, "
              f"{100 * s['num_ok'] / max(s['gt'], 1):.0f}% of all)  detected-without-number={s['found_unlabeled']}")
    print(f"  false positives: confirmed-with-number={fp_confirmed}, cap-only (no number)={fp_cap_only}")

    pj = ds / "platform" / "annotations.json"
    if pj.exists():
        plat = json.loads(pj.read_text())
        tot = found = ok = fp = 0
        for item in plat:
            frame = cv2.imread(str(ds / item["image"]))
            _, markers = det.detect(frame)
            used = set()
            for m in item["markers"]:
                tot += 1
                for i, d in enumerate(markers):
                    if i not in used and iou(m["box"], d["box"]) >= 0.4:
                        used.add(i)
                        found += 1
                        ok += d["number"] == m["number"]
                        break
            fp += len(markers) - len(used)
        print(f"platform markers: {tot}, detected={found} ({100 * found / max(tot, 1):.0f}%), "
              f"correct number={ok} ({100 * ok / max(found, 1):.0f}% of detected), false markers={fp}")


if __name__ == "__main__":
    main()
