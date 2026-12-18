#!/usr/bin/env python3
"""Train, export, and benchmark SSDLite320-MobileNetV3-Large as the backup Stage 1 detector.

Reads strictly from the real Roboflow 2-class dataset (`data/dataset_vial_dod/{train,valid,test}`),
trains SSDLite320-MobileNetV3-Large with two-phase transfer learning on MPS/CPU/CUDA, bakes
normalization + anchor decoding + softmax directly into an ONNX graph matching YOLO Layout B
`(1, 6, 3234)` so existing `OnnxBoxBackend` runs it with zero PyTorch on Raspberry Pi 5, and
writes evaluation plots + metrics under `output/results/backup_ssdlite320_mobilenetv3/`.
"""
import argparse
import csv
from datetime import date
import json
import math
import random
import sys
import time
from functools import partial
from pathlib import Path

import cv2
import matplotlib
import numpy as np
import torch
import torch.nn as nn
from torchvision.models.detection import (
    SSDLite320_MobileNet_V3_Large_Weights,
    _utils as det_utils,
    ssdlite320_mobilenet_v3_large,
)
from torchvision.models.detection.anchor_utils import DefaultBoxGenerator
from torchvision.models.detection.image_list import ImageList
from torchvision.models.detection.ssdlite import SSDLiteClassificationHead

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from main.vision.vial_detector import OnnxBoxBackend, _letterbox  # noqa: E402

IMGSZ = 320
NAMES = ["DOD", "Vial"]
DEFAULT_DATASET = ROOT / "data" / "dataset_vial_dod"
DEFAULT_PT = ROOT / "output" / "models" / "vial_detector_ssd.pt"
DEFAULT_ONNX = ROOT / "output" / "models" / "vial_detector_ssd.onnx"
DEFAULT_RESULTS = ROOT / "output" / "results" / "backup_ssdlite320_mobilenetv3"
VERSIONS_JSON = ROOT / "output" / "results" / "versions.json"


def _seed_everything(seed: int = 42) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


def _select_device(requested: str) -> torch.device:
    req = requested.strip().lower()
    if req in ("", "auto"):
        if torch.cuda.is_available():
            return torch.device("cuda")
        if getattr(torch.backends, "mps", None) and torch.backends.mps.is_available():
            return torch.device("mps")
        return torch.device("cpu")
    if req == "mps" and not (getattr(torch.backends, "mps", None) and torch.backends.mps.is_available()):
        print("[ssdlite] MPS requested but unavailable; falling back to CPU.")
        return torch.device("cpu")
    return torch.device(req)


def load_yolo_split(dataset_dir: Path, split: str) -> list[dict]:
    """Load real images and boxes, letterboxed into 320x320 matching `OnnxBoxBackend`."""
    img_dir = dataset_dir / split / "images"
    lbl_dir = dataset_dir / split / "labels"
    samples: list[dict] = []
    if not img_dir.is_dir():
        return samples

    for img_path in sorted(img_dir.glob("*")):
        if img_path.suffix.lower() not in (".jpg", ".jpeg", ".png", ".bmp"):
            continue
        bgr = cv2.imread(str(img_path))
        if bgr is None:
            continue
        H, W = bgr.shape[:2]
        padded_bgr, scale, px, py = _letterbox(bgr, IMGSZ)

        lbl_path = lbl_dir / f"{img_path.stem}.txt"
        boxes_lb: list[list[float]] = []
        labels_ssd: list[int] = []
        boxes_orig: list[list[float]] = []
        labels_yolo: list[int] = []
        if lbl_path.is_file():
            for line in lbl_path.read_text(encoding="utf-8").splitlines():
                parts = line.strip().split()
                if len(parts) < 5:
                    continue
                cls_id = int(parts[0])
                coords = [float(x) for x in parts[1:]]
                if len(coords) == 4:
                    xc, yc, bw, bh = coords
                    ox1 = max(0.0, (xc - bw / 2.0) * W)
                    oy1 = max(0.0, (yc - bh / 2.0) * H)
                    ox2 = min(float(W), (xc + bw / 2.0) * W)
                    oy2 = min(float(H), (yc + bh / 2.0) * H)
                elif len(coords) >= 6 and len(coords) % 2 == 0:
                    xs = coords[0::2]
                    ys = coords[1::2]
                    ox1 = max(0.0, min(xs) * W)
                    oy1 = max(0.0, min(ys) * H)
                    ox2 = min(float(W), max(xs) * W)
                    oy2 = min(float(H), max(ys) * H)
                else:
                    continue
                if ox2 - ox1 < 4.0 or oy2 - oy1 < 4.0:
                    continue
                lx1 = max(0.0, ox1 * scale + px)
                ly1 = max(0.0, oy1 * scale + py)
                lx2 = min(float(IMGSZ), ox2 * scale + px)
                ly2 = min(float(IMGSZ), oy2 * scale + py)
                if lx2 - lx1 < 4.0 or ly2 - ly1 < 4.0:
                    continue
                boxes_lb.append([lx1, ly1, lx2, ly2])
                labels_ssd.append(cls_id + 1)  # 0=background, 1=DOD, 2=Vial
                boxes_orig.append([ox1, oy1, ox2, oy2])
                labels_yolo.append(cls_id)

        samples.append({
            "path": img_path,
            "orig_bgr": bgr,
            "lb_bgr": padded_bgr,
            "boxes_lb": np.array(boxes_lb, dtype=np.float32).reshape(-1, 4),
            "labels_ssd": np.array(labels_ssd, dtype=np.int64),
            "boxes_orig": np.array(boxes_orig, dtype=np.float32).reshape(-1, 4),
            "labels_yolo": np.array(labels_yolo, dtype=np.int64),
        })
    return samples


def _augment_letterboxed(sample: dict, rng: random.Random) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Apply geometric and photometric augmentation in 320x320 letterbox space."""
    img = sample["lb_bgr"].copy()
    boxes = sample["boxes_lb"].copy()
    labels = sample["labels_ssd"].copy()

    # 1. Random horizontal flip (p=0.5)
    if rng.random() < 0.5:
        img = cv2.flip(img, 1)
        if len(boxes) > 0:
            x1 = boxes[:, 0].copy()
            x2 = boxes[:, 2].copy()
            boxes[:, 0] = IMGSZ - x2
            boxes[:, 2] = IMGSZ - x1

    # 2. Random scale-and-translate with grey (114) border padding
    if len(boxes) > 0:
        s = rng.uniform(0.70, 1.15)
        new_sz = max(64, int(round(IMGSZ * s)))
        resized = cv2.resize(img, (new_sz, new_sz), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((IMGSZ, IMGSZ, 3), 114, dtype=np.uint8)
        base_x = (IMGSZ - new_sz) // 2
        base_y = (IMGSZ - new_sz) // 2
        tx = int(round(rng.uniform(-0.10, 0.10) * IMGSZ))
        ty = int(round(rng.uniform(-0.10, 0.10) * IMGSZ))
        ox = base_x + tx
        oy = base_y + ty

        dst_x1 = max(0, ox)
        dst_y1 = max(0, oy)
        dst_x2 = min(IMGSZ, ox + new_sz)
        dst_y2 = min(IMGSZ, oy + new_sz)
        src_x1 = dst_x1 - ox
        src_y1 = dst_y1 - oy
        src_x2 = src_x1 + (dst_x2 - dst_x1)
        src_y2 = src_y1 + (dst_y2 - dst_y1)
        if dst_x2 > dst_x1 and dst_y2 > dst_y1:
            canvas[dst_y1:dst_y2, dst_x1:dst_x2] = resized[src_y1:src_y2, src_x1:src_x2]

        orig_areas = np.maximum(1.0, (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])) * (s * s)
        tboxes = boxes.copy()
        tboxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]] * s + ox, 0.0, float(IMGSZ))
        tboxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]] * s + oy, 0.0, float(IMGSZ))
        tw = tboxes[:, 2] - tboxes[:, 0]
        th = tboxes[:, 3] - tboxes[:, 1]
        keep = (tw >= 8.0) & (th >= 8.0) & ((tw * th) / orig_areas >= 0.40)
        if np.any(keep):
            img = canvas
            boxes = tboxes[keep]
            labels = labels[keep]

    # 3. Mild photometric jitter
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV).astype(np.float32)
    hsv[:, :, 0] = (hsv[:, :, 0] + rng.uniform(-6.0, 6.0)) % 180.0
    hsv[:, :, 1] = np.clip(hsv[:, :, 1] * rng.uniform(0.80, 1.20), 0.0, 255.0)
    hsv[:, :, 2] = np.clip(hsv[:, :, 2] * rng.uniform(0.80, 1.20), 0.0, 255.0)
    img = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)

    contrast = rng.uniform(0.82, 1.18)
    if abs(contrast - 1.0) > 0.01:
        img = np.clip((img.astype(np.float32) - 127.5) * contrast + 127.5, 0.0, 255.0).astype(np.uint8)

    if rng.random() < 0.15:
        img = cv2.GaussianBlur(img, (3, 3), 0.6)

    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    chw = np.transpose(rgb, (2, 0, 1)).copy()
    return chw, boxes, labels


def _to_chw_tensor(bgr: np.ndarray) -> torch.Tensor:
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    return torch.from_numpy(np.transpose(rgb, (2, 0, 1)).copy())


def build_ssdlite_model(pretrained_backbone: bool = True) -> nn.Module:
    """Create SSDLite320-MobileNetV3-Large for 2 classes (+ background = 3) with vial-tuned anchors."""
    weights = SSDLite320_MobileNet_V3_Large_Weights.DEFAULT if pretrained_backbone else None
    model = ssdlite320_mobilenet_v3_large(weights=weights)
    model.anchor_generator = DefaultBoxGenerator([[2, 3]] * 6, scales=[0.10, 0.16, 0.24, 0.36, 0.54, 0.76, 1.0])
    model.proposal_matcher = det_utils.SSDMatcher(0.40)
    in_channels = det_utils.retrieve_out_channels(model.backbone, (IMGSZ, IMGSZ))
    num_anchors = model.anchor_generator.num_anchors_per_location()
    norm_layer = partial(nn.BatchNorm2d, eps=0.001, momentum=0.03)
    model.head.classification_head = SSDLiteClassificationHead(
        in_channels, num_anchors, num_classes=3, norm_layer=norm_layer
    )
    return model


def _compute_anchors_xyxy(model: nn.Module) -> torch.Tensor:
    was_training = model.training
    dev = next(model.parameters()).device
    model.eval()
    with torch.no_grad():
        dummy = torch.zeros(1, 3, IMGSZ, IMGSZ, device=dev)
        feats = list(model.backbone(dummy).values())
        anchors = model.anchor_generator(ImageList(dummy, [(IMGSZ, IMGSZ)]), feats)[0].detach().cpu()
    if was_training:
        model.train()
    return anchors


class SSDLiteOnnxWrapper(nn.Module):
    """Wrap SSDLite backbone + head + anchor decoder into YOLO Layout B `(1, 6, 3234)`."""

    def __init__(self, model: nn.Module, anchors_xyxy: torch.Tensor) -> None:
        super().__init__()
        self.backbone = model.backbone
        self.head = model.head
        ax1, ay1, ax2, ay2 = anchors_xyxy[:, 0], anchors_xyxy[:, 1], anchors_xyxy[:, 2], anchors_xyxy[:, 3]
        aw = ax2 - ax1
        ah = ay2 - ay1
        axc = ax1 + 0.5 * aw
        ayc = ay1 + 0.5 * ah
        self.register_buffer("axc", axc.view(1, -1))
        self.register_buffer("ayc", ayc.view(1, -1))
        self.register_buffer("aw", aw.view(1, -1))
        self.register_buffer("ah", ah.view(1, -1))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = x * 2.0 - 1.0
        feats = list(self.backbone(x).values())
        out = self.head(feats)
        reg = out["bbox_regression"]
        logits = out["cls_logits"]
        dx = reg[:, :, 0] / 10.0
        dy = reg[:, :, 1] / 10.0
        dw = torch.clamp(reg[:, :, 2] / 5.0, max=math.log(1000.0 / 16.0))
        dh = torch.clamp(reg[:, :, 3] / 5.0, max=math.log(1000.0 / 16.0))
        pxc = dx * self.aw + self.axc
        pyc = dy * self.ah + self.ayc
        pw = torch.exp(dw) * self.aw
        ph = torch.exp(dh) * self.ah
        probs = torch.softmax(logits, dim=-1)[:, :, 1:]  # drop background class 0
        boxes = torch.stack([pxc, pyc, pw, ph], dim=-1)
        return torch.cat([boxes, probs], dim=-1).transpose(1, 2)


def _decode_raw_layout_b(arr: np.ndarray, orig_shape: tuple[int, int], conf: float = 0.35, iou_nms: float = 0.45) -> list[dict]:
    """Decode `(1, 6, N)` SSDLite/YOLO Layout B output back into original image coordinates."""
    H, W = orig_shape
    scale = min(IMGSZ / float(W), IMGSZ / float(H))
    nw, nh = int(round(W * scale)), int(round(H * scale))
    pad_x, pad_y = (IMGSZ - nw) // 2, (IMGSZ - nh) // 2

    if arr.ndim == 3:
        arr = arr[0]
    arr = arr.T  # (N, 6)
    scores_mat = arr[:, 4:]
    cls_ids = np.argmax(scores_mat, axis=1)
    confs = scores_mat[np.arange(len(arr)), cls_ids]
    keep = confs >= conf
    if not np.any(keep):
        return []

    rects, scores, cids = [], [], []
    for (xc, yc, bw, bh), sc, cid in zip(arr[keep, :4], confs[keep], cls_ids[keep]):
        x1 = (xc - bw / 2.0 - pad_x) / scale
        y1 = (yc - bh / 2.0 - pad_y) / scale
        rects.append([int(round(x1)), int(round(y1)), int(round(bw / scale)), int(round(bh / scale))])
        scores.append(float(sc))
        cids.append(int(cid))

    idxs = cv2.dnn.NMSBoxes(rects, scores, conf, iou_nms)
    out: list[dict] = []
    for idx in np.asarray(idxs).ravel():
        rx, ry, rw, rh = rects[int(idx)]
        bx1, by1 = max(0, rx), max(0, ry)
        bx2, by2 = min(W, rx + rw), min(H, ry + rh)
        if bx2 - bx1 >= 6 and by2 - by1 >= 6:
            cid = cids[int(idx)]
            out.append({
                "cls_id": cid,
                "label": NAMES[cid],
                "kind": "ood" if cid == 0 else "vial",
                "box": [bx1, by1, bx2, by2],
                "score": round(scores[int(idx)], 4),
            })
    return out


def _box_iou(a: list[int] | np.ndarray, b: list[int] | np.ndarray) -> float:
    ix1, iy1 = max(float(a[0]), float(b[0])), max(float(a[1]), float(b[1]))
    ix2, iy2 = min(float(a[2]), float(b[2])), min(float(a[3]), float(b[3]))
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    if inter <= 0.0:
        return 0.0
    ua = max(1.0, (float(a[2]) - float(a[0])) * (float(a[3]) - float(a[1])))
    ub = max(1.0, (float(b[2]) - float(b[0])) * (float(b[3]) - float(b[1])))
    return inter / max(1.0, ua + ub - inter)


def _compute_ap(recalls: np.ndarray, precisions: np.ndarray) -> float:
    mrec = np.concatenate(([0.0], recalls, [1.0]))
    mpre = np.concatenate(([1.0], precisions, [0.0]))
    mpre = np.flip(np.maximum.accumulate(np.flip(mpre)))
    x = np.linspace(0.0, 1.0, 101)
    trap_fn = getattr(np, "trapezoid", None) or getattr(np, "trapz")
    return float(trap_fn(np.interp(x, mrec, mpre), x))


def evaluate_predictions(
    samples: list[dict],
    preds_hi_per_img: list[list[dict]],
    preds_ap_per_img: list[list[dict]] | None = None,
    iou_match: float = 0.50,
) -> dict:
    """Compute operating-point recall/F1/FP + AP@50 for a dataset split."""
    if preds_ap_per_img is None:
        preds_ap_per_img = preds_hi_per_img

    # AP@50 per class from low-threshold predictions
    ap_by_cls: dict[str, float] = {}
    for cid, cname in enumerate(NAMES):
        gt_by_img: dict[int, list[np.ndarray]] = {}
        matched_by_img: dict[int, list[bool]] = {}
        total_gt = 0
        det_rows: list[tuple[float, int, list[int]]] = []
        for idx, (s, preds) in enumerate(zip(samples, preds_ap_per_img)):
            gboxes = [b for b, l in zip(s["boxes_orig"], s["labels_yolo"]) if int(l) == cid]
            gt_by_img[idx] = gboxes
            matched_by_img[idx] = [False] * len(gboxes)
            total_gt += len(gboxes)
            for p in preds:
                p_cid = p.get("cls_id", 0 if p.get("kind") == "ood" else 1)
                if p_cid == cid:
                    det_rows.append((float(p["score"]), idx, p["box"]))
        if total_gt == 0:
            ap_by_cls[cname] = 1.0 if not det_rows else 0.0
            continue
        det_rows.sort(key=lambda r: r[0], reverse=True)
        tp = np.zeros(len(det_rows), dtype=np.float32)
        fp = np.zeros(len(det_rows), dtype=np.float32)
        for di, (_, img_idx, pbox) in enumerate(det_rows):
            best_iou, best_gi = 0.0, -1
            for gi, gbox in enumerate(gt_by_img[img_idx]):
                if matched_by_img[img_idx][gi]:
                    continue
                val = _box_iou(pbox, gbox)
                if val > best_iou:
                    best_iou, best_gi = val, gi
            if best_iou >= iou_match and best_gi >= 0:
                tp[di] = 1.0
                matched_by_img[img_idx][best_gi] = True
            else:
                fp[di] = 1.0
        tp_cum = np.cumsum(tp)
        fp_cum = np.cumsum(fp)
        recalls = tp_cum / float(total_gt)
        precisions = tp_cum / np.maximum(tp_cum + fp_cum, 1e-9)
        ap_by_cls[cname] = round(_compute_ap(recalls, precisions), 4)

    # Operating point metrics (at conf=0.35)
    vial_gt = vial_tp = ood_gt = ood_tp = dod_to_vial_fp = bg_to_vial_fp = 0
    total_vial_preds = total_ood_preds = 0
    ious: list[float] = []
    confs: list[float] = []

    for s, preds in zip(samples, preds_hi_per_img):
        gt_vials = [b for b, l in zip(s["boxes_orig"], s["labels_yolo"]) if int(l) == 1]
        gt_oods = [b for b, l in zip(s["boxes_orig"], s["labels_yolo"]) if int(l) == 0]
        vial_gt += len(gt_vials)
        ood_gt += len(gt_oods)

        pr_vials = [p for p in preds if p.get("kind") == "vial" or p.get("cls_id") == 1]
        pr_oods = [p for p in preds if p.get("kind") == "ood" or p.get("cls_id") == 0]
        total_vial_preds += len(pr_vials)
        total_ood_preds += len(pr_oods)

        matched_v = set()
        for pv in pr_vials:
            best_i, best_idx = 0.0, -1
            for gi, gv in enumerate(gt_vials):
                if gi in matched_v:
                    continue
                v = _box_iou(pv["box"], gv)
                if v > best_i:
                    best_i, best_idx = v, gi
            if best_i >= iou_match and best_idx >= 0:
                matched_v.add(best_idx)
                vial_tp += 1
                ious.append(best_i)
                confs.append(float(pv["score"]))
            elif any(_box_iou(pv["box"], go) >= iou_match for go in gt_oods):
                dod_to_vial_fp += 1
            else:
                bg_to_vial_fp += 1

        matched_o = set()
        for po in pr_oods:
            best_i, best_idx = 0.0, -1
            for gi, go in enumerate(gt_oods):
                if gi in matched_o:
                    continue
                v = _box_iou(po["box"], go)
                if v > best_i:
                    best_i, best_idx = v, gi
            if best_i >= iou_match and best_idx >= 0:
                matched_o.add(best_idx)
                ood_tp += 1
                ious.append(best_i)
                confs.append(float(po["score"]))

    vial_rec = vial_tp / max(1, vial_gt)
    ood_rec = ood_tp / max(1, ood_gt)
    total_tp = vial_tp + ood_tp
    total_preds = total_vial_preds + total_ood_preds
    total_gt = vial_gt + ood_gt
    precision = total_tp / max(1, total_preds)
    recall = total_tp / max(1, total_gt)
    f1 = (2.0 * precision * recall / (precision + recall)) if (precision + recall) > 0 else 0.0

    return {
        "images": len(samples),
        "ap50_dod": ap_by_cls["DOD"],
        "ap50_vial": ap_by_cls["Vial"],
        "mAP50": round(float(np.mean(list(ap_by_cls.values()))), 4),
        "precision": round(precision, 4),
        "recall": round(recall, 4),
        "f1": round(f1, 4),
        "vial_gt": vial_gt,
        "vial_tp": vial_tp,
        "vial_recall": round(vial_rec, 4),
        "ood_gt": ood_gt,
        "ood_tp": ood_tp,
        "ood_recall": round(ood_rec, 4),
        "dod_to_vial_fp": dod_to_vial_fp,
        "bg_to_vial_fp": bg_to_vial_fp,
        "mean_iou": round(float(np.mean(ious)) if ious else 0.0, 4),
        "mean_conf": round(float(np.mean(confs)) if confs else 0.0, 4),
    }


def _eval_wrapper_torch(wrapper: SSDLiteOnnxWrapper, samples: list[dict], conf: float = 0.35) -> dict:
    wrapper.eval()
    dev = next(wrapper.parameters()).device
    preds_hi, preds_ap = [], []
    with torch.no_grad():
        for s in samples:
            inp = _to_chw_tensor(s["lb_bgr"]).unsqueeze(0).to(dev)
            raw = wrapper(inp).detach().cpu().numpy()
            preds_hi.append(_decode_raw_layout_b(raw, s["orig_bgr"].shape[:2], conf=conf, iou_nms=0.45))
            preds_ap.append(_decode_raw_layout_b(raw, s["orig_bgr"].shape[:2], conf=0.05, iou_nms=0.45))
    return evaluate_predictions(samples, preds_hi, preds_ap)


def _eval_onnx_backend(backend: OnnxBoxBackend, samples: list[dict], embedder=None) -> tuple[dict, list[list[dict]]]:
    preds_hi: list[list[dict]] = []
    for s in samples:
        raw = backend.predict(s["orig_bgr"])
        if embedder is not None and getattr(embedder, "ready", False):
            H, W = s["orig_bgr"].shape[:2]
            filtered = []
            for d in raw:
                if d["kind"] == "vial":
                    bx1, by1, bx2, by2 = d["box"]
                    crop = s["orig_bgr"][max(0, by1):min(H, by2), max(0, bx1):min(W, bx2)]
                    if crop.size > 0 and not embedder.verify(crop)["is_vial"]:
                        nd = dict(d)
                        nd["kind"] = "ood"
                        nd["cls_id"] = 0
                        filtered.append(nd)
                        continue
                filtered.append(d)
            preds_hi.append(filtered)
        else:
            preds_hi.append(raw)

    old_conf = backend.conf
    backend.conf = 0.05
    preds_ap = [backend.predict(s["orig_bgr"]) for s in samples]
    backend.conf = old_conf
    return evaluate_predictions(samples, preds_hi, preds_ap), preds_hi


def _plot_curves(history: list[dict], out_path: Path) -> None:
    epochs = [r["epoch"] for r in history]
    loss_tot = [r["loss_total"] for r in history]
    loss_cls = [r["loss_cls"] for r in history]
    loss_box = [r["loss_box"] for r in history]

    val_rows = [r for r in history if r.get("val_mAP50") is not None]
    vep = [r["epoch"] for r in val_rows]
    vmap = [r["val_mAP50"] for r in val_rows]
    vf1 = [r["val_f1"] for r in val_rows]
    vvrec = [r["val_vial_recall"] for r in val_rows]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
    ax1.plot(epochs, loss_tot, label="total loss", linewidth=2)
    ax1.plot(epochs, loss_cls, label="classification loss", alpha=0.85)
    ax1.plot(epochs, loss_box, label="bbox regression loss", alpha=0.85)
    ax1.set_title("SSDLite320-MobileNetV3 Training Losses")
    ax1.set_xlabel("Epoch")
    ax1.set_ylabel("Loss")
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    if val_rows:
        ax2.plot(vep, vmap, marker="o", label="val mAP@50", linewidth=2)
        ax2.plot(vep, vf1, marker="s", label="val F1 (@0.35)")
        ax2.plot(vep, vvrec, marker="^", linestyle="--", label="val Vial recall (@0.35)")
    ax2.set_title("Validation Metrics on data/dataset_vial_dod/valid")
    ax2.set_xlabel("Epoch")
    ax2.set_ylabel("Score")
    ax2.set_ylim(-0.02, 1.05)
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=140)
    plt.close(fig)


def _save_prediction_montage(samples: list[dict], preds_per_img: list[list[dict]], out_path: Path) -> None:
    tiles = []
    for s, preds in zip(samples, preds_per_img):
        vis = s["orig_bgr"].copy()
        for p in preds:
            x1, y1, x2, y2 = p["box"]
            col = (0, 210, 0) if p["kind"] == "vial" else (0, 0, 240)
            tag = f"{p['label']} {p['score']:.2f}"
            cv2.rectangle(vis, (x1, y1), (x2, y2), col, 3)
            cv2.putText(vis, tag, (x1, max(24, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.75, col, 2, cv2.LINE_AA)
        cv2.putText(vis, s["path"].name, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        tiles.append(cv2.resize(vis, (420, 560)))
    if not tiles:
        return
    montage = np.hstack(tiles)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), montage)


def train_and_export(args: argparse.Namespace) -> dict:
    _seed_everything(args.seed)
    device = _select_device(args.device)
    dataset_dir = Path(args.data)

    train_samples = load_yolo_split(dataset_dir, "train")
    valid_samples = load_yolo_split(dataset_dir, "valid")
    test_samples = load_yolo_split(dataset_dir, "test")
    if not train_samples or not valid_samples:
        raise FileNotFoundError(f"Expected non-empty train/valid splits under {dataset_dir}")

    print(
        f"[ssdlite] Device={device} | Dataset={dataset_dir} | "
        f"train={len(train_samples)} val={len(valid_samples)} test={len(test_samples)}"
    )

    model = build_ssdlite_model(pretrained_backbone=not args.no_pretrained).to(device)
    anchors_xyxy = _compute_anchors_xyxy(model)
    wrapper = SSDLiteOnnxWrapper(model, anchors_xyxy).to(device)

    warmup_epochs = min(args.warmup_epochs, args.epochs)
    rng = random.Random(args.seed)

    # Phase 1: freeze backbone (eval BN), train classification/regression head
    for p in model.backbone.parameters():
        p.requires_grad = False
    optimizer = torch.optim.AdamW(
        [p for p in model.head.parameters() if p.requires_grad],
        lr=args.lr_head,
        weight_decay=1e-4,
    )
    scheduler = None

    best_key = (-1.0, -999.0, -1.0, -1.0)
    best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
    best_epoch = 0
    best_val_metrics: dict = {}
    history: list[dict] = []
    t_start = time.perf_counter()

    for epoch in range(1, args.epochs + 1):
        if epoch == warmup_epochs + 1 and warmup_epochs < args.epochs:
            for p in model.backbone.parameters():
                p.requires_grad = True
            optimizer = torch.optim.AdamW(
                [
                    {"params": list(model.backbone.parameters()), "lr": args.lr_backbone},
                    {"params": list(model.head.parameters()), "lr": args.lr_head * 0.5},
                ],
                weight_decay=1e-4,
            )
            scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
                optimizer, T_max=max(1, args.epochs - warmup_epochs), eta_min=1e-5
            )

        model.train()
        if epoch <= warmup_epochs:
            model.backbone.eval()

        # Build augmented samples for this epoch
        epoch_items = []
        for _ in range(args.repeats):
            for s in train_samples:
                chw, boxes, labels = _augment_letterboxed(s, rng)
                if len(boxes) > 0:
                    epoch_items.append((chw, boxes, labels))
        rng.shuffle(epoch_items)

        tot_l = cls_l = box_l = 0.0
        steps = 0
        for i in range(0, len(epoch_items), args.batch):
            chunk = epoch_items[i:i + args.batch]
            if len(chunk) < 2:
                continue
            imgs = [torch.from_numpy(c[0]).to(device) for c in chunk]
            tgts = [
                {
                    "boxes": torch.from_numpy(c[1]).to(device),
                    "labels": torch.from_numpy(c[2]).to(device),
                }
                for c in chunk
            ]
            optimizer.zero_grad(set_to_none=True)
            losses = model(imgs, tgts)
            loss = sum(losses.values())
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 5.0)
            optimizer.step()

            tot_l += float(loss.item())
            cls_l += float(losses["classification"].item())
            box_l += float(losses["bbox_regression"].item())
            steps += 1

        if scheduler is not None:
            scheduler.step()

        row = {
            "epoch": epoch,
            "loss_total": round(tot_l / max(1, steps), 4),
            "loss_cls": round(cls_l / max(1, steps), 4),
            "loss_box": round(box_l / max(1, steps), 4),
        }

        if epoch % 5 == 0 or epoch == args.epochs:
            val_m = _eval_wrapper_torch(wrapper, valid_samples, conf=args.conf)
            row["val_mAP50"] = val_m["mAP50"]
            row["val_f1"] = val_m["f1"]
            row["val_vial_recall"] = val_m["vial_recall"]
            row["val_dod_recall"] = val_m["ood_recall"]
            row["val_dod_to_vial_fp"] = val_m["dod_to_vial_fp"]
            row["val_mean_iou"] = val_m["mean_iou"]

            key = (val_m["mAP50"], -float(val_m["dod_to_vial_fp"]), val_m["f1"], val_m["mean_iou"])
            if key > best_key:
                best_key = key
                best_epoch = epoch
                best_val_metrics = val_m
                best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}

            if epoch % 10 == 0 or epoch == args.epochs:
                print(
                    f"  ep {epoch:3d}/{args.epochs} | loss={row['loss_total']:.4f} "
                    f"(cls={row['loss_cls']:.3f}, box={row['loss_box']:.3f}) | "
                    f"val mAP50={val_m['mAP50']:.3f} F1={val_m['f1']:.3f} "
                    f"vial={val_m['vial_tp']}/{val_m['vial_gt']} "
                    f"dod={val_m['ood_tp']}/{val_m['ood_gt']} fp={val_m['dod_to_vial_fp']} iou={val_m['mean_iou']:.3f}"
                )
        history.append(row)

    duration_s = round(time.perf_counter() - t_start, 2)
    model.load_state_dict(best_state)
    model.cpu().eval()

    # Save best PyTorch checkpoint
    pt_path = Path(args.pt_out)
    pt_path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(
        {
            "state_dict": best_state,
            "best_epoch": best_epoch,
            "best_val": best_val_metrics,
            "imgsz": IMGSZ,
            "names": NAMES,
            "version": args.version,
        },
        pt_path,
    )

    # Export ONNX with baked normalization + anchor decode + softmax + Layout B transpose
    anchors_cpu = _compute_anchors_xyxy(model)
    cpu_wrapper = SSDLiteOnnxWrapper(model, anchors_cpu).cpu().eval()
    onnx_path = Path(args.onnx_out)
    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    dummy_in = torch.rand(1, 3, IMGSZ, IMGSZ)
    torch.onnx.export(
        cpu_wrapper,
        dummy_in,
        str(onnx_path),
        opset_version=13,
        input_names=["images"],
        output_names=["output0"],
        dynamo=False,
    )

    meta_path = onnx_path.with_suffix(".json")
    meta_path.write_text(
        json.dumps(
            {
                "names": NAMES,
                "imgsz": IMGSZ,
                "architecture": "ssdlite320_mobilenet_v3_large",
                "dataset": str((dataset_dir / "data.yaml").relative_to(ROOT)),
                "checkpoint": pt_path.name,
                "version": args.version,
            },
            indent=2,
        ) + "\n",
        encoding="utf-8",
    )

    # Parity check against OpenCV DNN + CPU latency benchmark
    backend = OnnxBoxBackend(onnx_path, imgsz=IMGSZ, conf=args.conf, iou=0.45)
    test_inp = np.random.rand(1, 3, IMGSZ, IMGSZ).astype(np.float32)
    backend.net.setInput(test_inp)
    cv_out = backend.net.forward()
    with torch.no_grad():
        pt_out = cpu_wrapper(torch.from_numpy(test_inp)).numpy()
    box_max_diff_px = float(np.max(np.abs(cv_out[:, :4] - pt_out[:, :4])))
    prob_max_diff = float(np.max(np.abs(cv_out[:, 4:] - pt_out[:, 4:])))
    if prob_max_diff >= 2e-4 or box_max_diff_px >= 5e-3:
        raise RuntimeError(
            f"ONNX/PyTorch parity failed: prob_max_diff={prob_max_diff:.6e}, box_max_diff_px={box_max_diff_px:.6e}"
        )

    sample_frame = test_samples[0]["orig_bgr"] if test_samples else valid_samples[0]["orig_bgr"]
    for _ in range(3):
        backend.predict(sample_frame)
    t_lat = []
    for _ in range(20):
        t0 = time.perf_counter()
        backend.predict(sample_frame)
        t_lat.append((time.perf_counter() - t0) * 1000.0)
    mean_lat_ms = round(float(np.mean(t_lat)), 2)

    train_m, _ = _eval_onnx_backend(backend, train_samples)
    val_m, val_preds = _eval_onnx_backend(backend, valid_samples)
    test_m, test_preds = _eval_onnx_backend(backend, test_samples)

    # Optional check with existing VialEmbedVerifier if artifacts exist
    emb_test_m = None
    em_path = ROOT / "output" / "models" / "vial_embedder.onnx"
    eb_path = ROOT / "output" / "models" / "vial_embeddings.npz"
    if em_path.is_file() and eb_path.is_file():
        from main.vision.vial_embedder import VialEmbedVerifier  # noqa: E402
        embedder = VialEmbedVerifier(em_path, eb_path)
        if embedder.ready:
            emb_test_m, _ = _eval_onnx_backend(backend, test_samples, embedder=embedder)

    # Load Stage 1 primary metrics for side-by-side comparison if available
    primary_cmp = None
    if VERSIONS_JSON.is_file():
        try:
            vers = json.loads(VERSIONS_JSON.read_text(encoding="utf-8"))
            v7 = next((r for r in reversed(vers) if r.get("version") == "v7_yolo11n_640_vial_dod_refined"), None)
            if v7:
                primary_cmp = {
                    "version": v7["version"],
                    "imgsz": v7["imgsz"],
                    "onnx_mb": v7.get("artifacts_mb", {}).get("vial_detector.onnx"),
                    "real_val": v7.get("evaluation", {}).get("real_val"),
                    "real_test": v7.get("evaluation", {}).get("real_test"),
                    "onnx_calibration": v7.get("onnx_calibration"),
                }
        except Exception:
            primary_cmp = None

    results_dir = Path(args.results_dir)
    results_dir.mkdir(parents=True, exist_ok=True)
    charts_dir = results_dir / "charts"
    samples_dir = results_dir / "samples"
    _plot_curves(history, charts_dir / "training_curves.png")
    _save_prediction_montage(valid_samples, val_preds, samples_dir / "val_predictions.jpg")
    _save_prediction_montage(test_samples, test_preds, samples_dir / "test_predictions.jpg")

    fieldnames = [
        "epoch",
        "loss_total",
        "loss_cls",
        "loss_box",
        "val_mAP50",
        "val_f1",
        "val_vial_recall",
        "val_dod_recall",
        "val_dod_to_vial_fp",
        "val_mean_iou",
    ]
    with (results_dir / "results.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in history:
            writer.writerow({k: row.get(k, "") for k in fieldnames})

    onnx_mb = round(onnx_path.stat().st_size / (1024.0 * 1024.0), 2)
    pt_mb = round(pt_path.stat().st_size / (1024.0 * 1024.0), 2)
    summary = {
        "version": args.version,
        "date": str(date.today()),
        "architecture": "ssdlite320_mobilenet_v3_large",
        "anchors": {"scales": [0.10, 0.16, 0.24, 0.36, 0.54, 0.76, 1.0], "matcher_iou": 0.40},
        "imgsz": IMGSZ,
        "epochs": args.epochs,
        "best_epoch": best_epoch,
        "duration_sec": duration_s,
        "device": str(device),
        "conf": args.conf,
        "prob_max_diff": round(prob_max_diff, 8),
        "box_max_diff_px": round(box_max_diff_px, 6),
        "cpu_latency_ms": mean_lat_ms,
        "artifacts_mb": {
            "vial_detector_ssd.pt": pt_mb,
            "vial_detector_ssd.onnx": onnx_mb,
        },
        "evaluation": {
            "real_train": train_m,
            "real_val": val_m,
            "real_test": test_m,
            "real_test_with_embedder": emb_test_m,
        },
        "primary_comparison": primary_cmp,
    }
    (results_dir / "metrics.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    # Write concise markdown archive report
    readme_lines = [
        f"# `{args.version}` — Backup Stage 1 Detector (`SSDLite320-MobileNetV3-Large`)",
        "",
        f"- **Date:** {summary['date']} | **Device:** `{device}` | **Duration:** `{duration_s} s` (`best_epoch={best_epoch}/{args.epochs}`)",
        f"- **Dataset:** `{dataset_dir.relative_to(ROOT)}/data.yaml` (`11` train, `3` valid, `2` test; `nc=2: ['DOD', 'Vial']`)",
        f"- **Anchors & Matcher:** Custom vial-matched scales `[0.10, 0.16, 0.24, 0.36, 0.54, 0.76, 1.0]`, `SSDMatcher(0.40)`",
        f"- **ONNX Parity (`cv2.dnn` vs PyTorch):** `prob_max_diff={prob_max_diff:.2e}`, `box_max_diff_px={box_max_diff_px:.2e}` | **CPU Latency:** `{mean_lat_ms} ms` | **Size:** `{onnx_mb} MB`",
        "",
        "## Split Evaluation (`OnnxBoxBackend`, `conf=" + f"{args.conf}`)",
        "",
        "| Split | mAP@50 | F1 | Vial Recall | DOD Recall | DOD→Vial FP | Mean IoU |",
        "|---|---:|---:|---:|---:|---:|---:|",
        f"| Train | `{train_m['mAP50']}` | `{train_m['f1']}` | `{train_m['vial_tp']}/{train_m['vial_gt']}` (`{train_m['vial_recall']*100:.1f}%`) | `{train_m['ood_tp']}/{train_m['ood_gt']}` (`{train_m['ood_recall']*100:.1f}%`) | **{train_m['dod_to_vial_fp']}** | `{train_m['mean_iou']}` |",
        f"| Valid | `{val_m['mAP50']}` | `{val_m['f1']}` | `{val_m['vial_tp']}/{val_m['vial_gt']}` (`{val_m['vial_recall']*100:.1f}%`) | `{val_m['ood_tp']}/{val_m['ood_gt']}` (`{val_m['ood_recall']*100:.1f}%`) | **{val_m['dod_to_vial_fp']}** | `{val_m['mean_iou']}` |",
        f"| Test (unseen) | `{test_m['mAP50']}` | `{test_m['f1']}` | `{test_m['vial_tp']}/{test_m['vial_gt']}` (`{test_m['vial_recall']*100:.1f}%`) | `{test_m['ood_tp']}/{test_m['ood_gt']}` (`{test_m['ood_recall']*100:.1f}%`) | **{test_m['dod_to_vial_fp']}** | `{test_m['mean_iou']}` |",
    ]
    if emb_test_m is not None:
        readme_lines.append(
            f"| Test + Embedder | `{emb_test_m['mAP50']}` | `{emb_test_m['f1']}` | `{emb_test_m['vial_tp']}/{emb_test_m['vial_gt']}` (`{emb_test_m['vial_recall']*100:.1f}%`) | `{emb_test_m['ood_tp']}/{emb_test_m['ood_gt']}` (`{emb_test_m['ood_recall']*100:.1f}%`) | **{emb_test_m['dod_to_vial_fp']}** | `{emb_test_m['mean_iou']}` |"
        )
    if primary_cmp:
        p_test = primary_cmp.get("real_test") or {}
        readme_lines += [
            "",
            "## Comparison vs. Primary Detector (`v7_yolo11n_640_vial_dod_refined`)",
            "",
            "| Metric | Primary (`YOLO11n@640`) | Backup (`SSDLite320-MobileNetV3`) |",
            "|---|---:|---:|",
            f"| ONNX Size | `{primary_cmp.get('onnx_mb', '—')} MB` | `{onnx_mb} MB` |",
            f"| Input Size | `{primary_cmp.get('imgsz', 640)}px` | `{IMGSZ}px` |",
            f"| Test Vial Recall | `{p_test.get('vial_recall', 1.0)*100:.1f}%` | `{test_m['vial_recall']*100:.1f}%` |",
            f"| Test DOD→Vial FP | **{p_test.get('dod_to_vial_fp', 0)}** | **{test_m['dod_to_vial_fp']}** |",
        ]
    readme_lines += [
        "",
        "## Artifacts",
        "- Training curves: `charts/training_curves.png`",
        "- Validation predictions: `samples/val_predictions.jpg`",
        "- Test predictions: `samples/test_predictions.jpg`",
        "- Epoch log & metrics: `results.csv`, `metrics.json`",
        "",
    ]
    (results_dir / "README.md").write_text("\n".join(readme_lines), encoding="utf-8")

    print(
        f"\n[ssdlite] Done in {duration_s:.1f}s (best_epoch={best_epoch}) | "
        f"ONNX={onnx_mb} MB | prob_diff={prob_max_diff:.2e} | box_diff={box_max_diff_px:.2e}px | CPU={mean_lat_ms:.1f} ms"
    )
    print(f"[ssdlite] val : {val_m}")
    print(f"[ssdlite] test: {test_m}")
    if emb_test_m is not None:
        print(f"[ssdlite] test (+embedder): {emb_test_m}")
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", default=str(DEFAULT_DATASET), help="path to dataset_vial_dod directory")
    ap.add_argument("--epochs", type=int, default=140)
    ap.add_argument("--warmup-epochs", type=int, default=20)
    ap.add_argument("--batch", type=int, default=6)
    ap.add_argument("--repeats", type=int, default=8, help="augmented passes per train image per epoch")
    ap.add_argument("--lr-head", type=float, default=1.5e-3)
    ap.add_argument("--lr-backbone", type=float, default=2.5e-4)
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--device", default="mps", help="mps, cpu, cuda, or auto")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--no-pretrained", action="store_true", help="skip COCO weights download")
    ap.add_argument("--pt-out", default=str(DEFAULT_PT))
    ap.add_argument("--onnx-out", default=str(DEFAULT_ONNX))
    ap.add_argument("--results-dir", default=str(DEFAULT_RESULTS))
    ap.add_argument("--version", default="backup_ssdlite320_mobilenetv3_vial_dod")
    args = ap.parse_args()
    train_and_export(args)


if __name__ == "__main__":
    main()
