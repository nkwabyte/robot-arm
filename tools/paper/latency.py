#!/usr/bin/env python3
"""Export each model to ONNX and time it the way the robot runs it: OpenCV DNN on the CPU, 3 threads.
Run with nothing else busy. This is the development Mac's CPU, NOT the Raspberry Pi 5.
Output: output/results/paper/latency.json"""
import json
import platform
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.paper.detector_cv import SEG, SEG_SIZE, WORK  # noqa: E402

cv2.setNumThreads(3)
D = WORK / "onnx"
D.mkdir(parents=True, exist_ok=True)
nets = {}
for n in SEG:
    m = SEG[n]()
    m.load_state_dict(torch.load(WORK / f"{n}_s0_f0.pt", map_location="cpu"))
    torch.onnx.export(m.eval(), torch.zeros(1, 3, SEG_SIZE, SEG_SIZE), str(D / f"{n}.onnx"), opset_version=12, dynamo=False)
    nets[n] = (D / f"{n}.onnx", SEG_SIZE, sum(p.numel() for p in m.parameters()))
from tools.train.train_ssdlite import build_ssdlite_model  # noqa: E402
nets["ssdlite"] = (ROOT / "output/models/vial_detector_ssd.onnx", 320, sum(p.numel() for p in build_ssdlite_model(False).parameters()))
from ultralytics import YOLO  # noqa: E402
for n in ("yolo11n", "yolo26n"):
    y = YOLO(str(WORK / "yolo" / f"{n}_s0_f0" / "weights" / "last.pt"))
    nets[n] = (Path(y.export(format="onnx", imgsz=640, opset=12, simplify=True)), 640, sum(p.numel() for p in y.model.parameters()))
out = {"cpu": platform.processor() + " " + platform.platform(), "threads": 3, "models": {}}
for n, (p, size, params) in nets.items():
    net, x = cv2.dnn.readNetFromONNX(str(p)), np.random.rand(1, 3, size, size).astype(np.float32)
    t = []
    for i in range(60):
        net.setInput(x)
        t0 = time.perf_counter()
        net.forward()
        t.append((time.perf_counter() - t0) * 1000)
    t = t[10:]
    out["models"][n] = {"input": size, "params_m": round(params / 1e6, 2), "onnx_mb": round(p.stat().st_size / 1e6, 1), "ms_median": round(float(np.median(t)), 1), "ms_p95": round(float(np.percentile(t, 95)), 1)}
    print(n, out["models"][n], flush=True)
(ROOT / "output/results/paper/latency.json").write_text(json.dumps(out, indent=1))
