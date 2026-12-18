#!/usr/bin/env python3
"""Evaluate and visualize Stage 1 (`vial` vs `ood`) + Stage 2 (printed digit OCR) on camera frames.

Usage:
    uv run --no-sync python tools/test_vial_frame.py --source data/dataset_vial_ood_yolo/images/test_hard_ood \
        --labels-dir data/dataset_vial_ood_yolo/labels/test_hard_ood --out output/hard_ood_eval.jpg
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from main.vision.printed_digits import PrintedDigitReader  # noqa: E402
from main.vision.vial_detector import OnnxBoxBackend  # noqa: E402


def _iou(a: list[int], b: list[int]) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter <= 0:
        return 0.0
    ua = max(1, (a[2] - a[0]) * (a[3] - a[1])) + max(1, (b[2] - b[0]) * (b[3] - b[1])) - inter
    return inter / float(ua)


def _load_gt(lbl_path: Path, w: int, h: int) -> list[tuple[str, list[int]]]:
    names = {0: "vial", 1: "ood"}
    out = []
    if not lbl_path.exists():
        return out
    for line in lbl_path.read_text(encoding="utf-8").splitlines():
        parts = line.strip().split()
        if len(parts) != 5:
            continue
        cls = names.get(int(parts[0]), "unknown")
        xc, yc, bw, bh = [float(x) for x in parts[1:]]
        out.append((
            cls,
            [
                int(round((xc - bw / 2.0) * w)),
                int(round((yc - bh / 2.0) * h)),
                int(round((xc + bw / 2.0) * w)),
                int(round((yc + bh / 2.0) * h)),
            ],
        ))
    return out


def annotate_frame(
    img: np.ndarray,
    preds: list[dict],
    reader: PrintedDigitReader | None = None,
) -> tuple[np.ndarray, list[dict]]:
    vis = img.copy()
    H, W = vis.shape[:2]
    enriched = []
    for d in preds:
        x1, y1, x2, y2 = d["box"]
        kind = d["kind"]
        score = float(d["score"])
        num = None
        if kind == "vial" and reader is not None and reader.ready:
            crop = img[max(0, y1) : min(H, y2), max(0, x1) : min(W, x2)]
            num, _ = reader.read_vial(crop, valid_ids=False)
        enriched.append({**d, "number": num})

        if kind == "vial":
            col = (0, 210, 0)
            tag = f"VIAL #{num} ({score:.2f})" if num is not None else f"VIAL ({score:.2f})"
        else:
            col = (0, 0, 240)
            tag = f"OOD ({score:.2f})"
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
        cv2.putText(vis, tag, (x1, max(16, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
    return vis, enriched


def evaluate_source(
    source: Path,
    vial_model: Path,
    digit_model: Path | None = None,
    labels_dir: Path | None = None,
    conf: float = 0.35,
    imgsz: int = 512,
    out_path: Path | None = None,
) -> dict:
    backend = OnnxBoxBackend(vial_model, imgsz=imgsz, conf=conf)
    reader = PrintedDigitReader(digit_model) if digit_model and digit_model.exists() else None

    if source.is_dir():
        imgs = sorted(p for p in source.glob("*") if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
    else:
        imgs = [source]

    vial_gt = vial_tp = ood_gt = ood_tp = ood_to_vial_fp = bg_to_vial_fp = 0
    total_vial_preds = total_ood_preds = 0
    vis_tiles: list[np.ndarray] = []

    for p in imgs:
        im = cv2.imread(str(p))
        if im is None:
            continue
        preds = backend.predict(im)
        vis, enriched = annotate_frame(im, preds, reader)
        if len(vis_tiles) < 8:
            vis_tiles.append(cv2.resize(vis, (420, 315)))

        pr_vials = [d["box"] for d in enriched if d["kind"] == "vial"]
        pr_oods = [d["box"] for d in enriched if d["kind"] == "ood"]
        total_vial_preds += len(pr_vials)
        total_ood_preds += len(pr_oods)

        if labels_dir is not None:
            H, W = im.shape[:2]
            gt = _load_gt(labels_dir / f"{p.stem}.txt", W, H)
            g_vials = [b for k, b in gt if k == "vial"]
            g_oods = [b for k, b in gt if k == "ood"]
            vial_gt += len(g_vials)
            ood_gt += len(g_oods)
            for gv in g_vials:
                if any(_iou(gv, pv) >= 0.45 for pv in pr_vials):
                    vial_tp += 1
            for go in g_oods:
                if any(_iou(go, po) >= 0.45 for po in pr_oods):
                    ood_tp += 1
                if any(_iou(go, pv) >= 0.40 for pv in pr_vials):
                    ood_to_vial_fp += 1
            for pv in pr_vials:
                if not any(_iou(gv, pv) >= 0.30 for gv in g_vials) and not any(_iou(go, pv) >= 0.40 for go in g_oods):
                    bg_to_vial_fp += 1

    if out_path is not None and vis_tiles:
        cols = min(4, len(vis_tiles))
        rows = (len(vis_tiles) + cols - 1) // cols
        blank = np.zeros_like(vis_tiles[0])
        while len(vis_tiles) < rows * cols:
            vis_tiles.append(blank)
        grid = np.vstack([np.hstack(vis_tiles[r * cols : (r + 1) * cols]) for r in range(rows)])
        out_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_path), grid)

    return {
        "images": len(imgs),
        "pred_vials": total_vial_preds,
        "pred_oods": total_ood_preds,
        "vial_tp": vial_tp,
        "vial_gt": vial_gt,
        "vial_recall": round(vial_tp / vial_gt, 4) if vial_gt else None,
        "ood_tp": ood_tp,
        "ood_gt": ood_gt,
        "ood_recall": round(ood_tp / ood_gt, 4) if ood_gt else None,
        "ood_to_vial_fp": ood_to_vial_fp,
        "bg_to_vial_fp": bg_to_vial_fp,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source", type=Path, default=ROOT / "data" / "dataset_vial_ood_yolo" / "images" / "test")
    ap.add_argument("--labels-dir", type=Path, default=None)
    ap.add_argument("--vial-model", type=Path, default=ROOT / "output" / "models" / "vial_detector.onnx")
    ap.add_argument("--digit-model", type=Path, default=ROOT / "output" / "models" / "printed_digits.onnx")
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--imgsz", type=int, default=512)
    ap.add_argument("--out", type=Path, default=None)
    a = ap.parse_args()

    res = evaluate_source(a.source, a.vial_model, a.digit_model, a.labels_dir, a.conf, a.imgsz, a.out)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
