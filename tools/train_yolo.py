#!/usr/bin/env python3
"""Train a YOLOv8n detector, then point config.json at it.

  pip install ultralytics
  # handwritten set-up (recommended): label boxes from your photos first with tools/make_yolo_dataset.py
  python tools/train_yolo.py --data data/dataset_yolo/data.yaml --out models/labels_yolo.pt --epochs 80
     -> config.json  "vision": {"detector": "yolo", "yolo_model": "models/labels_yolo.pt"}
  # printed-label set-up (classic): generated dataset, classes 1..20
  python tools/train_yolo.py --data ../bottle_dataset_1_20/data.yaml --epochs 60   -> models/bottle_yolo.pt
(Training is best done on a PC with a GPU; the Pi only runs inference.  Not run in this delivery.)
"""
import argparse, shutil
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--data", required=True)
ap.add_argument("--epochs", type=int, default=60)
ap.add_argument("--imgsz", type=int, default=640)
ap.add_argument("--model", default="yolov8n.pt")
ap.add_argument("--out", default="models/bottle_yolo.pt")
a = ap.parse_args()
from ultralytics import YOLO
res = YOLO(a.model).train(data=a.data, epochs=a.epochs, imgsz=a.imgsz, project="runs", name="bottle", exist_ok=True)
best = Path(res.save_dir) / "weights" / "best.pt"
Path("models").mkdir(exist_ok=True)
shutil.copy(best, a.out)
print("saved", a.out)
