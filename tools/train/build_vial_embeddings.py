#!/usr/bin/env python3
"""Export frozen MobileNetV2 ONNX feature extractor and build the few-shot Vial/DOD prototype bank.

Usage:
    uv run --no-sync python tools/build_vial_embeddings.py --evaluate
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn
from torchvision.models import MobileNet_V2_Weights, mobilenet_v2

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from main.vision.vial_embedder import IMAGENET_MEAN, IMAGENET_STD, VialEmbedVerifier, _letterbox_rgb  # noqa: E402


class _MobileNetV2Embedder(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        base = mobilenet_v2(weights=MobileNet_V2_Weights.DEFAULT)
        self.features = base.features
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.flat = nn.Flatten(1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.flat(self.pool(self.features(x)))


def _extract_split_crops(split_dir: Path) -> tuple[list[np.ndarray], list[np.ndarray]]:
    vials, dods = [], []
    for img_p in sorted((split_dir / "images").glob("*")):
        im = cv2.imread(str(img_p))
        if im is None:
            continue
        H, W = im.shape[:2]
        lbl_p = split_dir / "labels" / f"{img_p.stem}.txt"
        if not lbl_p.is_file():
            continue
        for line in lbl_p.read_text(encoding="utf-8").splitlines():
            parts = line.strip().split()
            if not parts:
                continue
            cid = int(parts[0])
            xs = [float(x) * W for x in parts[1::2]]
            ys = [float(y) * H for y in parts[2::2]]
            x1, y1 = max(0, int(round(min(xs)))), max(0, int(round(min(ys))))
            x2, y2 = min(W, int(round(max(xs)))), min(H, int(round(max(ys))))
            crop = im[y1:y2, x1:x2]
            if crop.shape[0] < 12 or crop.shape[1] < 8:
                continue
            if cid == 0:
                dods.append(crop)
            else:
                vials.append(crop)
    return vials, dods


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dataset", default="data/dataset_vial_dod")
    ap.add_argument("--out-onnx", default="output/models/vial_embedder.onnx")
    ap.add_argument("--out-bank", default="output/models/vial_embeddings.npz")
    ap.add_argument("--imgsz", type=int, default=128)
    ap.add_argument("--top-k", type=int, default=3)
    ap.add_argument("--evaluate", action="store_true")
    a = ap.parse_args()

    out_onnx = ROOT / a.out_onnx
    out_bank = ROOT / a.out_bank
    out_onnx.parent.mkdir(parents=True, exist_ok=True)
    out_bank.parent.mkdir(parents=True, exist_ok=True)

    pt_model = _MobileNetV2Embedder().eval()
    dummy = torch.zeros(1, 3, a.imgsz, a.imgsz, dtype=torch.float32)
    torch.onnx.export(
        pt_model,
        dummy,
        str(out_onnx),
        dynamo=False,
        opset_version=12,
        do_constant_folding=True,
        input_names=["image"],
        output_names=["embedding"],
    )

    ds_dir = ROOT / a.dataset
    train_vials, train_dods = _extract_split_crops(ds_dir / "train")
    assert train_vials and train_dods, f"Missing train crops in {ds_dir / 'train'}"

    # Parity check on first real vial crop
    verifier = VialEmbedVerifier(out_onnx, imgsz=a.imgsz, top_k=a.top_k)
    rgb = _letterbox_rgb(train_vials[0], a.imgsz).astype(np.float32) / 255.0
    blob = np.transpose((rgb - IMAGENET_MEAN) / IMAGENET_STD, (2, 0, 1))[None, :, :, :].astype(np.float32)
    with torch.no_grad():
        pt_vec = pt_model(torch.from_numpy(blob)).numpy().ravel()
        pt_vec = pt_vec / max(float(np.linalg.norm(pt_vec)), 1e-8)
    dnn_vec = verifier.embed(train_vials[0])
    max_diff = float(np.max(np.abs(pt_vec - dnn_vec)))
    print(f"Exported {out_onnx} ({out_onnx.stat().st_size // 1024} KB), PyTorch/cv2.dnn max_diff={max_diff:.2e}")
    assert max_diff < 1e-4, f"Unexpected ONNX parity mismatch: {max_diff}"

    # Prototype bank strictly from real train split + horizontal flips (no val/test leakage)
    vial_embs = []
    for c in train_vials:
        vial_embs.append(verifier.embed(c))
        vial_embs.append(verifier.embed(cv2.flip(c, 1)))
    dod_embs = []
    for c in train_dods:
        dod_embs.append(verifier.embed(c))
        dod_embs.append(verifier.embed(cv2.flip(c, 1)))

    vial_mat = np.asarray(vial_embs, dtype=np.float32)
    dod_mat = np.asarray(dod_embs, dtype=np.float32)

    # Calibrate thresholds from valid + 10th-percentile LOOCV train distributions (clean upright vials)
    val_vials, val_dods = _extract_split_crops(ds_dir / "valid")
    loocv_vial_sims, loocv_margins = [], []
    for i in range(len(train_vials)):
        keep = [j for j in range(len(vial_mat)) if j not in (2 * i, 2 * i + 1)]
        q = vial_mat[2 * i]
        vs = np.sort(np.sum(vial_mat[keep] * q, axis=1))[::-1]
        vsim = float(np.mean(vs[: min(a.top_k, len(vs))]))
        osim = float(np.max(np.sum(dod_mat * q, axis=1)))
        loocv_vial_sims.append(vsim)
        loocv_margins.append(vsim - osim)

    val_v_sims, val_v_margins = [], []
    for c in val_vials:
        q = verifier.embed(c)
        vs = np.sort(np.sum(vial_mat * q, axis=1))[::-1]
        vsim = float(np.mean(vs[: min(a.top_k, len(vs))]))
        osim = float(np.max(np.sum(dod_mat * q, axis=1)))
        val_v_sims.append(vsim)
        val_v_margins.append(vsim - osim)

    min_vial_sim = round(max(0.55, min(float(np.percentile(loocv_vial_sims, 10)), min(val_v_sims)) - 0.10), 3)
    min_margin = round(max(0.05, min(float(np.percentile(loocv_margins, 10)), min(val_v_margins)) - 0.08), 3)

    np.savez_compressed(
        str(out_bank),
        vial_embs=vial_mat,
        dod_embs=dod_mat,
        min_vial_sim=np.array([min_vial_sim], dtype=np.float32),
        min_margin=np.array([min_margin], dtype=np.float32),
        imgsz=np.array([a.imgsz], dtype=np.int32),
    )
    print(
        f"Saved bank -> {out_bank} ({vial_mat.shape[0]} vial / {dod_mat.shape[0]} dod embs), "
        f"min_vial_sim={min_vial_sim}, min_margin={min_margin}"
    )

    if a.evaluate:
        ev = VialEmbedVerifier(out_onnx, out_bank, top_k=a.top_k)
        for split in ("valid", "test"):
            vs, ds = _extract_split_crops(ds_dir / split)
            v_ok = sum(1 for c in vs if ev.verify(c)["is_vial"])
            d_rej = sum(1 for c in ds if not ev.verify(c)["is_vial"])
            v_res = [ev.verify(c) for c in vs]
            d_res = [ev.verify(c) for c in ds]
            print(f"[{split}] vials accepted: {v_ok}/{len(vs)} ({v_res})")
            print(f"[{split}] DODs rejected:  {d_rej}/{len(ds)} ({d_res})")

        ood_dir = ROOT / "data" / "ood_web"
        if ood_dir.is_dir():
            ood_files = sorted(p for p in ood_dir.rglob("*") if p.suffix.lower() in (".jpg", ".jpeg", ".png", ".webp"))
            if ood_files:
                rej = 0
                for p in ood_files:
                    im = cv2.imread(str(p))
                    if im is None:
                        continue
                    if not ev.verify(im)["is_vial"]:
                        rej += 1
                print(f"[unseen ood_web] rejected as non-vial: {rej}/{len(ood_files)} ({100.0 * rej / len(ood_files):.1f}%)")


if __name__ == "__main__":
    main()
