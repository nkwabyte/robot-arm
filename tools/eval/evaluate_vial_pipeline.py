#!/usr/bin/env python3
"""End-to-end 3-stage evaluation: ONNX YOLO -> 3-layer DigitCNN -> WorkbenchOverlay.

Runs on:
  1. Real held-out test images (`data/dataset_vial_yolo/images/test/`)
  2. Real workbench image (`data/assets/workbench.jpg`) composited with stamped vials
     (`"6"`, `"26"`, `"407"`) and a real `ood` distractor (inhaler/lip balm cutout)

Usage:
    uv run --no-sync python tools/evaluate_vial_pipeline.py --out output/e2e_vial_pipeline.jpg
"""
from __future__ import annotations

import argparse
import json
import random
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from main.vision.printed_digits import PrintedDigitReader  # noqa: E402
from main.vision.vial_detector import OnnxBoxBackend, TrackedVialDetector  # noqa: E402
from main.vision import annotate  # noqa: E402
from main.vision.workbench import WorkbenchOverlay  # noqa: E402
from tools.data.build_workbench_dataset import (  # noqa: E402
    _augment_sprite,
    _extract_train_sprites,
    _load_bottle_source_template,
    _paste_rgba,
    _stamp_bottle_label,
)


def _iou(a: list[int], b: list[int]) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    iw, ih = max(0, ix2 - ix1), max(0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    ua = max(1, (a[2] - a[0]) * (a[3] - a[1])) + max(1, (b[2] - b[0]) * (b[3] - b[1])) - inter
    return inter / float(ua)


def _load_gt_boxes(img_path: Path) -> list[tuple[str, list[int]]]:
    lbl = img_path.parent.parent.parent / "labels" / img_path.parent.name / f"{img_path.stem}.txt"
    im = cv2.imread(str(img_path))
    H, W = im.shape[:2]
    names = {0: "vial", 1: "ood"}
    out = []
    if lbl.exists():
        for line in lbl.read_text(encoding="utf-8").splitlines():
            parts = line.strip().split()
            if len(parts) != 5:
                continue
            cls = names.get(int(parts[0]), "unknown")
            xc, yc, bw, bh = [float(x) for x in parts[1:]]
            out.append((
                cls,
                [
                    int(round((xc - bw / 2.0) * W)),
                    int(round((yc - bh / 2.0) * H)),
                    int(round((xc + bw / 2.0) * W)),
                    int(round((yc + bh / 2.0) * H)),
                ],
            ))
    return out


def build_workbench_composite(rng_seed: int = 17) -> tuple[np.ndarray, list[tuple[str, list[int]]]]:
    """Place stamped vials ('6', '26', '407') + OOD cutout onto uncropped workbench.jpg."""
    rng = random.Random(rng_seed)
    wb = cv2.imread(str(ROOT / "data" / "assets" / "workbench.jpg"))
    assert wb is not None, "Missing data/assets/workbench.jpg"
    canvas = wb.copy()
    H, W = canvas.shape[:2]

    tmpl = _load_bottle_source_template(ROOT / "data" / "assets" / "bottle_source.jpg")
    assert tmpl is not None, "Missing data/assets/bottle_source.jpg"
    _, oods = _extract_train_sprites(ROOT / "data" / "dataset" / "RobotArm.v1i.coco-segmentation")

    placements: list[tuple[str, list[int]]] = []
    # Positions along lower/side perimeter where camera sees bottles cleanly without covering most grid nodes
    vial_specs = [
        ("6", int(W * 0.06), int(H * 0.56), int(H * 0.25)),
        ("26", int(W * 0.78), int(H * 0.55), int(H * 0.26)),
        ("407", int(W * 0.43), int(H * 0.67), int(H * 0.25)),
    ]
    for label_txt, px, py, th in vial_specs:
        sp = _stamp_bottle_label(tmpl, label_txt)
        sp = _augment_sprite(sp, th, rng)
        box = _paste_rgba(canvas, sp, px, py, rng)
        if box is not None:
            placements.append((f"vial:{label_txt}", list(box)))

    if oods:
        ood_sp = _augment_sprite(oods[0], int(H * 0.24), rng)
        box = _paste_rgba(canvas, ood_sp, int(W * 0.05), int(H * 0.14), rng)
        if box is not None:
            placements.append(("ood", list(box)))
    return canvas, placements


def evaluate_all(out_vis: Path, vial_onnx: Path, digit_onnx: Path, map_path: Path) -> dict:
    wb_map = json.loads(map_path.read_text(encoding="utf-8"))
    vids = wb_map["valid_ids"]

    from main.core.settings import load_config
    imgsz = int(load_config()["vision"].get("yolo_imgsz", 416))
    backend = OnnxBoxBackend(vial_onnx, imgsz=imgsz, conf=0.35)
    reader = PrintedDigitReader(digit_onnx, valid_ids=vids, min_conf=0.55)
    overlay = WorkbenchOverlay(map_path)

    # 1. Real test split verification & timing
    test_imgs = sorted((ROOT / "data" / "dataset_vial_yolo" / "images" / "test").glob("*"))
    real_summary = []
    stage1_times_ms = []
    ood_fp = 0
    vial_gt_total = 0
    vial_tp = 0

    for p in test_imgs:
        im = cv2.imread(str(p))
        gt = _load_gt_boxes(p)
        t0 = time.perf_counter()
        preds = backend.predict(im)
        stage1_times_ms.append((time.perf_counter() - t0) * 1000.0)

        gt_vials = [b for k, b in gt if k == "vial"]
        gt_oods = [b for k, b in gt if k == "ood"]
        pr_vials = [d["box"] for d in preds if d["kind"] == "vial"]
        vial_gt_total += len(gt_vials)
        for g in gt_vials:
            if any(_iou(g, pr) >= 0.5 for pr in pr_vials):
                vial_tp += 1
        for o in gt_oods:
            if any(_iou(o, pr) >= 0.4 for pr in pr_vials):
                ood_fp += 1

        real_summary.append({
            "image": p.name,
            "gt": gt,
            "preds": preds,
        })

    # 2. End-to-end 3-stage pipeline on workbench composite
    scene, placements = build_workbench_composite()
    detector = TrackedVialDetector(
        backend,
        reader,
        {"number_vote_min": 3, "number_vote_window": 7, "number_audit_every": 25, "bottle_height_cm": 6.0},
        f_px=554.0,
    )
    t_s12 = []
    bottles = markers = oods = []
    for _ in range(3):
        t0 = time.perf_counter()
        bottles, markers, oods = detector.observe(scene)
        t_s12.append((time.perf_counter() - t0) * 1000.0)

    # Measure Stage 2 single-crop latency separately
    s2_times = []
    if bottles:
        bx1, by1, bx2, by2 = bottles[0]["box"]
        crop = scene[max(0, by1):by2, max(0, bx1):bx2]
        for _ in range(5):
            t0 = time.perf_counter()
            reader.read_vial(crop)
            s2_times.append((time.perf_counter() - t0) * 1000.0)

    t0 = time.perf_counter()
    locked = overlay.auto_lock(scene)
    stage3_lock_ms = (time.perf_counter() - t0) * 1000.0

    target_id = next((b["stable_number"] for b in bottles if b.get("stable_number") == 26), 26)
    vis = overlay.draw_overlay(scene, target_id=target_id)
    vis = annotate(vis, {"bottles": bottles, "markers": markers, "ood": oods}, "EVAL 3-STAGE")

    out_vis.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_vis), vis)

    return {
        "real_test_vial_tp": f"{vial_tp}/{vial_gt_total}",
        "real_test_ood_to_vial_fp": ood_fp,
        "stage1_onnx_ms_mean": round(float(np.mean(stage1_times_ms)), 2),
        "stage2_cnn_ms_mean": round(float(np.mean(s2_times)), 2) if s2_times else None,
        "stage3_lock_ms": round(stage3_lock_ms, 2),
        "workbench_locked": locked,
        "workbench_inliers": overlay.inliers,
        "workbench_reproj_rmse_px": round(overlay.reproj_rmse, 2),
        "composite_bottles": [
            {"id": b.get("stable_number"), "conf": round(float(b.get("ocr_conf", 0.0)), 3), "box": b["box"]}
            for b in bottles
        ],
        "composite_oods": oods,
        "real_summary": real_summary,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="output/e2e_vial_pipeline.jpg")
    ap.add_argument("--vial-model", default="output/models/vial_detector.onnx")
    ap.add_argument("--digit-model", default="output/models/printed_digits.onnx")
    ap.add_argument("--map", default="data/workbench_map.json")
    a = ap.parse_args()

    res = evaluate_all(Path(a.out), Path(a.vial_model), Path(a.digit_model), Path(a.map))
    print(json.dumps({k: v for k, v in res.items() if k != "real_summary"}, indent=2))
    print("Real test images:")
    for item in res["real_summary"]:
        print(f"  {item['image']}: preds={[(p['kind'], round(p['score'], 3), p['box']) for p in item['preds']]}")


if __name__ == "__main__":
    main()
