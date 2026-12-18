#!/usr/bin/env python3
"""Train a lightweight 3-conv-layer grayscale digit CNN on MPS and export ONNX for Pi 5.

Targets upright 1-3 digit printed chemical vial labels (`0-9` + negative `'x'` class),
taking `32x32` normalised glyphs produced by `main.vision.handwritten.normalise_glyph`.

Usage:
    uv run --no-sync python tools/train_printed_cnn.py --device mps --epochs 25 --evaluate
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from main.vision.handwritten import GLYPH, normalise_glyph, rotate_mask  # noqa: E402
from main.vision.printed_digits import extract_label_crop, segment_digits  # noqa: E402
from tools.train.train_printed_digits import (  # noqa: E402
    FONTS,
    _bottle_source_digits,
    _render_digit_mask,
    evaluate,
)

CLASSES = [str(d) for d in range(10)] + ["x"]

_TTF_CANDIDATES = (
    "/System/Library/Fonts/Helvetica.ttc",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
    "/System/Library/Fonts/Menlo.ttc",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
)


class DigitCNN(nn.Module):
    """Compact 3-conv-layer grayscale digit classifier: (N, 1, 32, 32) -> (N, 11)."""

    def __init__(self, num_classes: int = len(CLASSES)) -> None:
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv2d(1, 16, kernel_size=3, padding=1, bias=False),
            nn.BatchNorm2d(16),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2),
            nn.Conv2d(16, 32, kernel_size=3, padding=1, bias=False),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2),
            nn.Conv2d(32, 64, kernel_size=3, padding=1, bias=False),
            nn.BatchNorm2d(64),
            nn.ReLU(inplace=True),
            nn.AvgPool2d(8),
        )
        self.classifier = nn.Sequential(
            nn.Flatten(1),
            nn.Dropout(0.15),
            nn.Linear(64, num_classes),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.classifier(self.features(x))


def _load_pil_fonts() -> list:
    try:
        from PIL import ImageFont
    except ImportError:
        return []
    loaded = []
    for path in _TTF_CANDIDATES:
        p = Path(path)
        if not p.exists():
            continue
        for size in (28, 36, 44):
            try:
                loaded.append(ImageFont.truetype(str(p), size=size))
            except Exception:
                pass
    return loaded


def _render_ttf_digit(d: int, font) -> np.ndarray:
    from PIL import Image, ImageDraw

    img = Image.new("L", (64, 64), 0)
    draw = ImageDraw.Draw(img)
    draw.text((16, 10), str(d), fill=255, font=font)
    arr = np.asarray(img, dtype=np.uint8)
    ys, xs = np.where(arr > 80)
    if len(xs) == 0:
        return _render_digit_mask(d, cv2.FONT_HERSHEY_SIMPLEX, 1.3, 3)
    return arr[ys.min():ys.max() + 1, xs.min():xs.max() + 1]


def _augment_glyph_mask(mask: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Apply realistic label print / bottle-curve / lighting perturbations to a binary mask."""
    h, w = mask.shape[:2]
    # Cylindrical foreshortening on curved bottles
    ax = float(rng.uniform(0.55, 1.05))
    ay = float(rng.uniform(0.90, 1.08))
    nw = max(4, int(round(w * ax)))
    nh = max(6, int(round(h * ay)))
    m = cv2.resize(mask, (nw, nh), interpolation=cv2.INTER_AREA if ax < 1.0 else cv2.INTER_LINEAR)

    angle = float(rng.uniform(-24.0, 24.0))
    scale = float(rng.uniform(0.85, 1.15))
    m = rotate_mask(m, angle, scale)

    op = rng.random()
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2, 2))
    if op < 0.25:
        m = cv2.dilate(m, k, iterations=1)
    elif op < 0.45:
        m = cv2.erode(m, k, iterations=1)

    # Slight blur + threshold jitter or small glare notch
    if rng.random() < 0.40:
        m = cv2.GaussianBlur(m, (3, 3), sigmaX=float(rng.uniform(0.4, 0.9)))
    if rng.random() < 0.20 and min(m.shape) >= 12:
        mh, mw = m.shape
        gx = int(rng.integers(0, max(1, mw - 4)))
        gy = int(rng.integers(0, max(1, mh - 4)))
        m[gy:gy + int(rng.integers(2, 5)), gx:gx + int(rng.integers(2, 5))] = 0
    return (m > 90).astype(np.uint8) * 255


def _negative_mask(rng: np.random.Generator) -> np.ndarray:
    m = np.zeros((32, 32), np.uint8)
    kind = int(rng.integers(0, 4))
    if kind == 0:
        # Thin border bar or staple / scratch
        if rng.random() < 0.5:
            cv2.line(m, (2, int(rng.integers(4, 28))), (29, int(rng.integers(4, 28))), 255, int(rng.integers(1, 3)))
        else:
            cv2.line(m, (int(rng.integers(4, 28)), 2), (int(rng.integers(4, 28)), 29), 255, int(rng.integers(1, 3)))
    elif kind == 1:
        # Random label corner / slash fragment
        pts = rng.integers(3, 29, size=(3, 2))
        cv2.polylines(m, [pts], False, 255, int(rng.integers(1, 3)))
    elif kind == 2:
        # Speckled noise clusters (must stay away from looking like clean '1'/'0')
        for _ in range(int(rng.integers(3, 8))):
            cv2.circle(m, (int(rng.integers(4, 28)), int(rng.integers(4, 28))), int(rng.integers(1, 3)), 255, -1)
    else:
        # Rotated 90-deg bar or bracket
        cv2.rectangle(m, (4, 6), (27, 25), 255, 1)
    return m


def _real_vial_digits(roboflow_train_dir: Path, real_bottles_dir: Path) -> list[tuple[np.ndarray, str]]:
    """Extract upright digit masks from Roboflow train vials and real bottle photos."""
    samples: list[tuple[np.ndarray, str]] = []
    if (roboflow_train_dir / "images").is_dir() and (roboflow_train_dir / "labels").is_dir():
        for img_p in sorted((roboflow_train_dir / "images").iterdir()):
            if not img_p.is_file():
                continue
            im = cv2.imread(str(img_p))
            if im is None:
                continue
            H, W = im.shape[:2]
            lbl_p = roboflow_train_dir / "labels" / f"{img_p.stem}.txt"
            if not lbl_p.is_file():
                continue
            for line in lbl_p.read_text(encoding="utf-8").splitlines():
                parts = line.strip().split()
                if not parts:
                    continue
                cid = int(parts[0])
                if cid not in (1, 2, 3):
                    continue
                xs = [float(x) * W for x in parts[1::2]]
                ys = [float(y) * H for y in parts[2::2]]
                x1, y1 = max(0, int(min(xs))), max(0, int(min(ys)))
                x2, y2 = min(W, int(max(xs))), min(H, int(max(ys)))
                crop = im[y1:y2, x1:x2]
                if crop.size == 0:
                    continue
                lbl = extract_label_crop(crop)
                masks = segment_digits(lbl)
                if len(masks) == 1:
                    samples.append((masks[0], str(cid)))

    if real_bottles_dir.is_dir():
        for img_p in sorted(real_bottles_dir.glob("*.jpg")):
            m = re.search(r"_n(\d+)", img_p.name)
            if not m:
                continue
            num_str = m.group(1)
            im = cv2.imread(str(img_p))
            if im is None:
                continue
            lbl = extract_label_crop(im)
            masks = segment_digits(lbl)
            if len(masks) == len(num_str):
                for mask, ch in zip(masks, num_str):
                    samples.append((mask, ch))
    return samples


def build_cnn_dataset(
    bottle_path: Path, n_per_digit: int = 1800, seed: int = 7
) -> tuple[np.ndarray, np.ndarray]:
    """Generate normalised (N, 1, 32, 32) float32 glyphs and int64 class indices."""
    rng = np.random.default_rng(seed)
    pil_fonts = _load_pil_fonts()

    # Pre-render base masks per digit (0..9)
    base_masks: dict[int, list[np.ndarray]] = {d: [] for d in range(10)}
    for d in range(10):
        for font in FONTS:
            for sc in (0.9, 1.15, 1.4):
                for th in (1, 2, 3):
                    base_masks[d].append(_render_digit_mask(d, font, sc, th))
        for pf in pil_fonts:
            base_masks[d].append(_render_ttf_digit(d, pf))

    real_crops: dict[int, list[np.ndarray]] = {d: [] for d in range(10)}
    if bottle_path.exists():
        for patch, lab in _bottle_source_digits(bottle_path):
            if lab.isdigit():
                real_crops[int(lab)].append((patch > 90).astype(np.uint8) * 255)
    for patch, lab in _real_vial_digits(
        ROOT / "data" / "dataset" / "RobotArm.v1i.yolo26" / "train",
        ROOT / "data" / "dataset_real" / "bottles",
    ):
        if lab.isdigit():
            real_crops[int(lab)].append((patch > 90).astype(np.uint8) * 255)

    X_list: list[np.ndarray] = []
    y_list: list[int] = []

    for d in range(10):
        pool = base_masks[d]
        n_real = min(len(real_crops[d]) * 120, n_per_digit // 4) if real_crops[d] else 0
        for _ in range(n_per_digit - n_real):
            src = pool[int(rng.integers(0, len(pool)))]
            g = normalise_glyph(_augment_glyph_mask(src, rng))
            if g is not None:
                X_list.append(g)
                y_list.append(d)
        for _ in range(n_real):
            src = real_crops[d][int(rng.integers(0, len(real_crops[d])))]
            g = normalise_glyph(_augment_glyph_mask(src, rng))
            if g is not None:
                X_list.append(g)
                y_list.append(d)

    neg_idx = CLASSES.index("x")
    for _ in range(n_per_digit):
        g = normalise_glyph(_negative_mask(rng))
        if g is not None:
            X_list.append(g)
            y_list.append(neg_idx)

    X = np.asarray(X_list, dtype=np.float32)[:, None, :, :] / 255.0
    y = np.asarray(y_list, dtype=np.int64)
    perm = rng.permutation(len(y))
    return X[perm], y[perm]


def train_and_export(
    bottle_path: Path,
    out_onnx: Path,
    out_pt: Path | None = None,
    device_name: str = "mps",
    epochs: int = 25,
    batch_size: int = 128,
    n_per_digit: int = 1800,
    seed: int = 7,
) -> dict:
    """Train 3-layer DigitCNN and export ONNX (opset 12, cv2.dnn compatible)."""
    t0 = time.perf_counter()
    if device_name == "mps" and not torch.backends.mps.is_available():
        device_name = "cpu"
    device = torch.device(device_name)

    torch.manual_seed(seed)
    X, y = build_cnn_dataset(bottle_path, n_per_digit=n_per_digit, seed=seed)
    split = int(0.9 * len(y))
    X_tr, y_tr = torch.from_numpy(X[:split]), torch.from_numpy(y[:split])
    X_va, y_va = torch.from_numpy(X[split:]), torch.from_numpy(y[split:])

    tr_loader = DataLoader(TensorDataset(X_tr, y_tr), batch_size=batch_size, shuffle=True)
    va_loader = DataLoader(TensorDataset(X_va, y_va), batch_size=batch_size, shuffle=False)

    model = DigitCNN().to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=2.5e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(1, epochs))
    loss_fn = nn.CrossEntropyLoss(label_smoothing=0.05)

    best_acc = -1.0
    best_state = None

    for ep in range(1, epochs + 1):
        model.train()
        for xb, yb in tr_loader:
            xb, yb = xb.to(device), yb.to(device)
            opt.zero_grad(set_to_none=True)
            loss = loss_fn(model(xb), yb)
            loss.backward()
            opt.step()
        sched.step()

        model.eval()
        correct = total = 0
        with torch.no_grad():
            for xb, yb in va_loader:
                pred = model(xb.to(device)).argmax(dim=1).cpu()
                correct += int((pred == yb).sum().item())
                total += len(yb)
        val_acc = correct / max(1, total)
        if val_acc >= best_acc:
            best_acc = val_acc
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
        if ep in (1, 5, 10, 15, 20, epochs):
            print(f"epoch {ep:2d}/{epochs}  val_acc={val_acc:.4f}  best={best_acc:.4f}")

    assert best_state is not None
    model_cpu = DigitCNN().eval()
    model_cpu.load_state_dict(best_state)

    out_onnx.parent.mkdir(parents=True, exist_ok=True)
    if out_pt is not None:
        out_pt.parent.mkdir(parents=True, exist_ok=True)
        torch.save({"state_dict": best_state, "classes": CLASSES}, out_pt)

    dummy = torch.zeros(1, 1, GLYPH, GLYPH, dtype=torch.float32)
    torch.onnx.export(
        model_cpu,
        dummy,
        str(out_onnx),
        dynamo=False,
        opset_version=12,
        do_constant_folding=True,
        input_names=["glyph"],
        output_names=["logits"],
    )

    # Parity check with OpenCV cv2.dnn
    net = cv2.dnn.readNetFromONNX(str(out_onnx))
    sample = X_va[:1].numpy()
    with torch.no_grad():
        pt_logits = model_cpu(torch.from_numpy(sample)).numpy().ravel()
    net.setInput(sample)
    dnn_logits = net.forward().ravel()
    max_diff = float(np.max(np.abs(pt_logits - dnn_logits)))

    return {
        "device": device_name,
        "samples": len(y),
        "val_acc": best_acc,
        "params": sum(p.numel() for p in model_cpu.parameters()),
        "onnx_bytes": out_onnx.stat().st_size,
        "pt_dnn_max_diff": max_diff,
        "elapsed_s": time.perf_counter() - t0,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--bottle", default="data/assets/bottle_source.jpg")
    ap.add_argument("--out", default="output/models/printed_digits.onnx")
    ap.add_argument("--out-pt", default="output/models/printed_digits.pt")
    ap.add_argument("--map", default="data/workbench_map.json")
    ap.add_argument("--device", default="mps")
    ap.add_argument("--epochs", type=int, default=25)
    ap.add_argument("--n-per-digit", type=int, default=1800)
    ap.add_argument("--evaluate", action="store_true")
    a = ap.parse_args()

    stats = train_and_export(
        Path(a.bottle),
        Path(a.out),
        Path(a.out_pt),
        device_name=a.device,
        epochs=a.epochs,
        n_per_digit=a.n_per_digit,
    )
    print(
        f"Saved 3-layer DigitCNN -> {a.out} ({stats['onnx_bytes'] // 1024} KB, "
        f"{stats['params']} params, val_acc={stats['val_acc']:.4f}, "
        f"pt/dnn diff={stats['pt_dnn_max_diff']:.2e}, {stats['elapsed_s']:.1f}s)"
    )

    if a.evaluate:
        from main.vision.printed_digits import PrintedDigitReader

        mp = Path(a.map)
        vids = json.loads(mp.read_text(encoding="utf-8"))["valid_ids"] if mp.exists() else []
        ok, total = evaluate(PrintedDigitReader(a.out, valid_ids=vids), Path(a.bottle), vids)
        print(f"PrintedDigitReader (ONNX) accuracy: {ok}/{total} ({100.0 * ok / max(1, total):.1f}%)")


if __name__ == "__main__":
    main()
