#!/usr/bin/env python3
"""Build a YOLOv8 dataset (classes: 0 bottle_label, 1 slot_number) from YOUR photos, labelled automatically by
the ink detector, so a YOLOv8n model can later replace the ink detector (vision.detector = "yolo").

  # 1) collect images: the real photos already in data/dataset_real/, plus frames recorded from the robot camera
  python tools/make_yolo_dataset.py --record 300 --every 0.5            # saves camera frames to data/dataset_yolo/raw/
  # 2) auto-label every image (open data/dataset_yolo/preview/ and delete images whose boxes are wrong!)
  python tools/make_yolo_dataset.py --label
  # 3) train on a PC with a GPU (pip install ultralytics), then copy the result to the robot
  python tools/train_yolo.py --data data/dataset_yolo/data.yaml --out output/models/labels_yolo.pt --epochs 80
  # 4) on the Pi 5: config.json -> "vision": {"detector": "yolo", "yolo_model": "output/models/labels_yolo.pt"}
  #    tip: export to NCNN for ~2-3x faster CPU inference: yolo export model=output/models/labels_yolo.pt format=ncnn

The handwritten number reader and ByteTrack stay the same: YOLO only proposes the boxes. Check the previews -
an automatic label is only as good as the ink detector, so a quick manual review is what makes the model better
than the detector that labelled it.
"""
import argparse
import random
import shutil
import sys
import time
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from main.vision.handwritten import find_candidates  # noqa: E402
from main.core.settings import load_config  # noqa: E402

OUT = ROOT / "data" / "dataset_yolo"
CLASSES = ["bottle_label", "slot_number"]


def record(n, every):
    cfg = load_config()
    from main.vision import CameraSource
    cam = CameraSource(cfg)
    raw = OUT / "raw"
    raw.mkdir(parents=True, exist_ok=True)
    for k in range(n):
        ok, frame = cam.read()
        if ok:
            cv2.imwrite(str(raw / f"cam_{int(time.time() * 1000)}.jpg"), frame)
        print(f"\r{k + 1}/{n}", end="", flush=True)
        time.sleep(every)
    cam.release()
    print()


def label(val_frac, pad):
    imgs = sorted([*(ROOT / "data" / "dataset_real").rglob("*.jpg"), *(OUT / "raw").glob("*.jpg")])
    if not imgs:
        sys.exit("no images found")
    random.Random(0).shuffle(imgs)
    for sub in ("images/train", "images/val", "labels/train", "labels/val", "preview"):
        shutil.rmtree(OUT / sub, ignore_errors=True)
        (OUT / sub).mkdir(parents=True)
    n_val = max(1, int(len(imgs) * val_frac))
    counts = [0, 0]
    for k, p in enumerate(imgs):
        img = cv2.imread(str(p))
        if img is None:
            continue
        H, W = img.shape[:2]
        split = "val" if k < n_val else "train"
        lines, prev = [], img.copy()
        for c in find_candidates(img, 8):
            cls = 1 if c["kind"] == "slot" else 0
            x1, y1, x2, y2 = c["box"]
            m = int(pad * max(x2 - x1, y2 - y1))
            x1, y1, x2, y2 = max(0, x1 - m), max(0, y1 - m), min(W, x2 + m), min(H, y2 + m)
            lines.append(f"{cls} {(x1 + x2) / 2 / W:.6f} {(y1 + y2) / 2 / H:.6f} {(x2 - x1) / W:.6f} {(y2 - y1) / H:.6f}")
            counts[cls] += 1
            cv2.rectangle(prev, (x1, y1), (x2, y2), (0, 0, 255) if cls else (0, 200, 0), 2)
        name = f"{p.parent.name}_{p.stem}"
        cv2.imwrite(str(OUT / "images" / split / f"{name}.jpg"), img)
        (OUT / "labels" / split / f"{name}.txt").write_text("\n".join(lines))
        cv2.imwrite(str(OUT / "preview" / f"{name}.jpg"), prev)
    (OUT / "data.yaml").write_text(f"path: {OUT}\ntrain: images/train\nval: images/val\nnames: {CLASSES}\n")
    print(f"{len(imgs)} images ({n_val} val): {counts[0]} bottle labels, {counts[1]} slot numbers -> {OUT/'data.yaml'}")
    print(f"Review {OUT/'preview'} and delete wrong image/label pairs before training.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--record", type=int, help="record N frames from the robot camera")
    ap.add_argument("--every", type=float, default=0.5)
    ap.add_argument("--label", action="store_true", help="auto-label all images into a YOLO dataset")
    ap.add_argument("--val", type=float, default=0.2)
    ap.add_argument("--pad", type=float, default=0.25, help="box padding around the ink, as a fraction")
    a = ap.parse_args()
    if a.record:
        record(a.record, a.every)
    if a.label:
        label(a.val, a.pad)
    if not (a.record or a.label):
        ap.print_help()
