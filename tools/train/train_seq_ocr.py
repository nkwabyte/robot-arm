#!/usr/bin/env python3
"""Train a segmentation-free 2D Conv-CTC sequence OCR reader (`label_crnn.onnx`) and
benchmark all Stage 2 OCR alternatives (`cnn` vs `crnn` vs `ensemble`).

Usage:
    uv run --no-sync python tools/train_seq_ocr.py --device mps --epochs 30 --evaluate
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from main.vision.printed_digits import PrintedDigitReader, extract_label_crop  # noqa: E402
from main.vision.seq_ocr import CTC_CHARS, CompositeDigitReader, SeqLabelOCR, preprocess_seq_label  # noqa: E402
from tools.train.train_printed_digits import FONTS, _render_label_bgr, evaluate  # noqa: E402

IMG_H = 32
IMG_W = 96
TIME_STEPS = 24  # 96 / 4 horizontal downsample

_TTF_CANDIDATES = (
    "/System/Library/Fonts/Helvetica.ttc",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
    "/System/Library/Fonts/Menlo.ttc",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
)


class ConvCTCNet(nn.Module):
    """Pure 2D-Conv sequence CRNN-CTC reader: (N, 1, 32, 96) -> (N, 11, 1, 24) logits."""

    def __init__(self, num_classes: int = len(CTC_CHARS)) -> None:
        super().__init__()
        self.backbone = nn.Sequential(
            nn.Conv2d(1, 32, 3, padding=1, bias=False),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2, 2),                      # (32, 16, 48)
            nn.Conv2d(32, 64, 3, padding=1, bias=False),
            nn.BatchNorm2d(64),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2, 2),                      # (64, 8, 24)
            nn.Conv2d(64, 128, 3, padding=1, bias=False),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.MaxPool2d((2, 1), (2, 1)),            # (128, 4, 24)
            nn.Conv2d(128, 128, 3, padding=1, bias=False),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.MaxPool2d((4, 1), (4, 1)),            # (128, 1, 24)
            # Horizontal sequence context layers (width dilation 1 and 2)
            nn.Conv2d(128, 128, (1, 3), padding=(0, 1), bias=False),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.Conv2d(128, 128, (1, 3), padding=(0, 2), dilation=(1, 2), bias=False),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.Conv2d(128, num_classes, kernel_size=1),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.backbone(x)


def _load_pil_fonts() -> list:
    try:
        from PIL import ImageFont
    except ImportError:
        return []
    out = []
    for p in _TTF_CANDIDATES:
        fp = Path(p)
        if not fp.is_file():
            continue
        for sz in (20, 26, 32):
            try:
                out.append(ImageFont.truetype(str(fp), size=sz))
            except Exception:
                pass
    return out


def _render_seq_canvas(text: str, rng: np.random.Generator, pil_fonts: list, hard: bool = False) -> np.ndarray:
    W_base, H_base = 160, 72
    bg = int(rng.integers(195, 248)) if not hard else int(rng.integers(170, 240))
    canvas = np.full((H_base, W_base), bg, dtype=np.uint8)
    ink = int(rng.integers(8, 65)) if not hard else int(rng.integers(15, 95))

    if text:
        use_ttf = bool(pil_fonts) and rng.random() < 0.45
        if use_ttf:
            from PIL import Image, ImageDraw
            pf = pil_fonts[int(rng.integers(0, len(pil_fonts)))]
            pil_im = Image.new("L", (W_base, H_base), bg)
            draw = ImageDraw.Draw(pil_im)
            bb = draw.textbbox((0, 0), text, font=pf)
            tw, th = bb[2] - bb[0], bb[3] - bb[1]
            ox = max(4, (W_base - tw) // 2 - bb[0] + int(rng.integers(-6, 7)))
            oy = max(2, (H_base - th) // 2 - bb[1] + int(rng.integers(-4, 5)))
            draw.text((ox, oy), text, fill=ink, font=pf)
            canvas = np.asarray(pil_im, dtype=np.uint8)
        else:
            font = FONTS[int(rng.integers(0, len(FONTS)))]
            sc = float(rng.uniform(1.05, 1.55))
            thick = int(rng.integers(2, 5))
            if len(text) > 1 and (hard or rng.random() < 0.35):
                # Tight/touching kerning
                widths = []
                max_h = 20
                for ch in text:
                    (cw, ch_h), _ = cv2.getTextSize(ch, font, sc, thick)
                    widths.append(cw)
                    max_h = max(max_h, ch_h)
                step_overlap = int(rng.integers(2, 6)) if hard else int(rng.integers(0, 4))
                tot_w = sum(widths) - step_overlap * (len(text) - 1)
                cx = max(6, (W_base - tot_w) // 2 + int(rng.integers(-6, 7)))
                cy = (H_base + max_h) // 2 + int(rng.integers(-4, 5))
                for ch, cw in zip(text, widths):
                    cv2.putText(canvas, ch, (cx, cy), font, sc, ink, thick, cv2.LINE_AA)
                    cx += max(4, cw - step_overlap)
            else:
                (tw, th), _ = cv2.getTextSize(text, font, sc, thick)
                tx = max(6, (W_base - tw) // 2 + int(rng.integers(-8, 9)))
                ty = (H_base + th) // 2 + int(rng.integers(-5, 6))
                cv2.putText(canvas, text, (tx, ty), font, sc, ink, thick, cv2.LINE_AA)

    # Tightly crop around content + variable paper margins
    if text:
        ys, xs = np.where(canvas < bg - 15)
        if len(xs) > 0:
            mx = int(rng.integers(6, 26))
            my = int(rng.integers(4, 18))
            x1, x2 = max(0, int(xs.min()) - mx), min(W_base, int(xs.max()) + 1 + mx)
            y1, y2 = max(0, int(ys.min()) - my), min(H_base, int(ys.max()) + 1 + my)
            canvas = canvas[y1:y2, x1:x2]

    # Cylindrical horizontal squash
    squash = float(rng.uniform(0.55, 1.08))
    if abs(squash - 1.0) > 0.03:
        nw = max(8, int(round(canvas.shape[1] * squash)))
        canvas = cv2.resize(canvas, (nw, canvas.shape[0]), interpolation=cv2.INTER_AREA if squash < 1.0 else cv2.INTER_LINEAR)

    # Rotation
    ang = float(rng.uniform(-18.0, 18.0))
    if abs(ang) > 1.0:
        ch_h, ch_w = canvas.shape[:2]
        M = cv2.getRotationMatrix2D((ch_w / 2.0, ch_h / 2.0), ang, 1.0)
        canvas = cv2.warpAffine(canvas, M, (ch_w, ch_h), borderValue=int(np.median(canvas)))

    # Illumination gradient / glare streak
    if hard or rng.random() < 0.60:
        ch_h, ch_w = canvas.shape[:2]
        grad = np.linspace(float(rng.uniform(-40, 20)), float(rng.uniform(-15, 45)), ch_w, dtype=np.float32)[None, :]
        arr = np.clip(canvas.astype(np.float32) + grad, 0.0, 255.0)
        if hard or rng.random() < 0.45:
            gx = int(rng.integers(0, max(1, ch_w - 6)))
            gw = int(rng.integers(5, max(7, int(0.18 * ch_w))))
            arr[:, gx:gx + gw] = np.clip(arr[:, gx:gx + gw] + float(rng.uniform(55, 110)), 0.0, 255.0)
        canvas = arr.astype(np.uint8)

    if hard or rng.random() < 0.45:
        k = 3 if rng.random() < 0.7 else 5
        canvas = cv2.GaussianBlur(canvas, (k, k), sigmaX=float(rng.uniform(0.4, 1.0)))

    if rng.random() < 0.50:
        noise = rng.normal(0.0, float(rng.uniform(2.0, 7.0)), size=canvas.shape)
        canvas = np.clip(canvas.astype(np.float32) + noise, 0.0, 255.0).astype(np.uint8)

    return cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)


def _collect_real_label_crops() -> list[tuple[np.ndarray, str]]:
    items: list[tuple[np.ndarray, str]] = []
    bs = cv2.imread(str(ROOT / "data" / "assets" / "bottle_source.jpg"))
    if bs is not None:
        items.append((extract_label_crop(bs), "12"))

    robo_train = ROOT / "data" / "dataset" / "RobotArm.v1i.yolo26" / "train"
    if (robo_train / "images").is_dir():
        for img_p in sorted((robo_train / "images").iterdir()):
            im = cv2.imread(str(img_p))
            if im is None:
                continue
            H, W = im.shape[:2]
            lbl_p = robo_train / "labels" / f"{img_p.stem}.txt"
            if not lbl_p.is_file():
                continue
            for line in lbl_p.read_text(encoding="utf-8").splitlines():
                parts = line.strip().split()
                if not parts or int(parts[0]) not in (1, 2, 3):
                    continue
                cid = parts[0]
                xs = [float(x) * W for x in parts[1::2]]
                ys = [float(y) * H for y in parts[2::2]]
                x1, y1 = max(0, int(min(xs))), max(0, int(min(ys)))
                x2, y2 = min(W, int(max(xs))), min(H, int(max(ys)))
                crop = im[y1:y2, x1:x2]
                if crop.size > 0:
                    items.append((extract_label_crop(crop), cid))
    return items


def build_seq_dataset(valid_ids: list[int], n_samples: int = 24000, seed: int = 11):
    rng = np.random.default_rng(seed)
    pil_fonts = _load_pil_fonts()
    real_items = _collect_real_label_crops()
    valid_strs = [str(v) for v in valid_ids] if valid_ids else [str(i) for i in range(1, 32)]

    X_list, targets_pad, target_lens = [], np.zeros((n_samples, 3), np.int64), np.zeros((n_samples,), np.int64)
    for idx in range(n_samples):
        r = rng.random()
        if real_items and r < 0.08:
            lbl_bgr, txt = real_items[int(rng.integers(0, len(real_items)))]
            ch_h, ch_w = lbl_bgr.shape[:2]
            ang = float(rng.uniform(-14.0, 14.0))
            M = cv2.getRotationMatrix2D((ch_w / 2.0, ch_h / 2.0), ang, 1.0)
            aug = cv2.warpAffine(lbl_bgr, M, (ch_w, ch_h), borderValue=(220, 220, 220))
            blob = preprocess_seq_label(aug, IMG_H, IMG_W)
        elif r < 0.14:
            # Blank/glare negative -> empty target sequence
            txt = ""
            bgr = _render_seq_canvas("", rng, pil_fonts, hard=True)
            blob = preprocess_seq_label(bgr, IMG_H, IMG_W)
        else:
            if rng.random() < 0.65:
                txt = valid_strs[int(rng.integers(0, len(valid_strs)))]
            else:
                n_dig = int(rng.choice([1, 2, 3], p=[0.25, 0.45, 0.30]))
                txt = str(int(rng.integers(0 if n_dig == 1 else 10 ** (n_dig - 1), 10 ** n_dig)))
            bgr = _render_seq_canvas(txt, rng, pil_fonts, hard=(rng.random() < 0.35))
            blob = preprocess_seq_label(bgr, IMG_H, IMG_W)

        if blob is None:
            blob = np.full((1, 1, IMG_H, IMG_W), 0.8, np.float32)
            txt = ""
        X_list.append(blob[0])
        target_lens[idx] = len(txt)
        for j, ch in enumerate(txt[:3]):
            targets_pad[idx, j] = int(ch) + 1  # blank=0, '0'..'9' = 1..10

    X = np.asarray(X_list, dtype=np.float32)
    perm = rng.permutation(n_samples)
    return X[perm], targets_pad[perm], target_lens[perm]


def _decode_batch(logits_bct: torch.Tensor) -> list[str]:
    # logits_bct: (B, C, 1, T) or (B, C, T)
    if logits_bct.ndim == 4:
        logits_bct = logits_bct.squeeze(2)
    preds = logits_bct.argmax(dim=1).cpu().numpy()  # (B, T)
    out = []
    for row in preds:
        chars = []
        prev = -1
        for idx in row.tolist():
            if idx != 0 and idx != prev:
                chars.append(CTC_CHARS[idx])
            prev = idx
        out.append("".join(chars))
    return out


def train_and_export(
    out_onnx: Path,
    out_pt: Path,
    valid_ids: list[int],
    device_name: str = "mps",
    epochs: int = 30,
    batch_size: int = 128,
    n_samples: int = 24000,
    seed: int = 11,
) -> dict:
    t0 = time.perf_counter()
    if device_name == "mps" and not torch.backends.mps.is_available():
        device_name = "cpu"
    device = torch.device(device_name)
    torch.manual_seed(seed)

    X, T_pad, T_len = build_seq_dataset(valid_ids, n_samples=n_samples, seed=seed)
    split = int(0.9 * len(X))
    tr_ds = TensorDataset(torch.from_numpy(X[:split]), torch.from_numpy(T_pad[:split]), torch.from_numpy(T_len[:split]))
    va_ds = TensorDataset(torch.from_numpy(X[split:]), torch.from_numpy(T_pad[split:]), torch.from_numpy(T_len[split:]))
    tr_loader = DataLoader(tr_ds, batch_size=batch_size, shuffle=True)
    va_loader = DataLoader(va_ds, batch_size=batch_size, shuffle=False)

    model = ConvCTCNet().to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=2.5e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(1, epochs))
    ctc_loss = nn.CTCLoss(blank=0, zero_infinity=True)

    best_acc = -1.0
    best_state = None
    for ep in range(1, epochs + 1):
        model.train()
        for xb, tb, lb in tr_loader:
            xb = xb.to(device)
            opt.zero_grad(set_to_none=True)
            out = model(xb).squeeze(2)                     # (B, C, T)
            log_probs = F.log_softmax(out, dim=1).permute(2, 0, 1)  # (T, B, C)
            in_lens = torch.full((xb.size(0),), out.size(2), dtype=torch.long)
            # Concat non-zero targets (CTCLoss on MPS uses CPU fallback cleanly)
            flat_t = torch.cat([tb[i, : int(lb[i])] for i in range(xb.size(0))]).cpu()
            loss = ctc_loss(log_probs.cpu(), flat_t, in_lens, lb.cpu())
            loss.backward()
            opt.step()
        sched.step()

        model.eval()
        ok = tot = 0
        with torch.no_grad():
            for xb, tb, lb in va_loader:
                pred_strs = _decode_batch(model(xb.to(device)))
                for p_str, row_t, l_t in zip(pred_strs, tb, lb):
                    gt_str = "".join(CTC_CHARS[int(v)] for v in row_t[: int(l_t)].tolist())
                    tot += 1
                    if p_str == gt_str:
                        ok += 1
        acc = ok / max(1, tot)
        if acc >= best_acc:
            best_acc = acc
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
        if ep in (1, 5, 10, 15, 20, epochs):
            print(f"seq_ocr epoch {ep:2d}/{epochs}  val_seq_acc={acc:.4f}  best={best_acc:.4f}")

    assert best_state is not None
    model_cpu = ConvCTCNet().eval()
    model_cpu.load_state_dict(best_state)
    out_onnx.parent.mkdir(parents=True, exist_ok=True)
    torch.save({"state_dict": best_state, "chars": CTC_CHARS}, out_pt)

    dummy = torch.zeros(1, 1, IMG_H, IMG_W, dtype=torch.float32)
    torch.onnx.export(
        model_cpu,
        dummy,
        str(out_onnx),
        dynamo=False,
        opset_version=12,
        do_constant_folding=True,
        input_names=["label_gray"],
        output_names=["logits"],
    )

    net = cv2.dnn.readNetFromONNX(str(out_onnx))
    sample = X[split:split + 1]
    with torch.no_grad():
        pt_logits = model_cpu(torch.from_numpy(sample)).numpy().ravel()
    net.setInput(sample)
    dnn_logits = net.forward().ravel()
    max_diff = float(np.max(np.abs(pt_logits - dnn_logits)))
    return {
        "device": device_name,
        "samples": n_samples,
        "val_seq_acc": round(best_acc, 4),
        "params": sum(p.numel() for p in model_cpu.parameters()),
        "onnx_kb": out_onnx.stat().st_size // 1024,
        "pt_dnn_max_diff": max_diff,
        "elapsed_s": round(time.perf_counter() - t0, 1),
    }


def _benchmark_readers(readers: dict, bottle_path: Path, valid_ids: list[int]) -> None:
    pil_fonts = _load_pil_fonts()
    rng = np.random.default_rng(99)
    hard_cases = []
    for truth in (6, 9, 26, 105, 208, 407, 610, 714):
        for _ in range(5):
            hard_cases.append((_render_seq_canvas(str(truth), rng, pil_fonts, hard=True), truth))

    robo_base = ROOT / "data" / "dataset" / "RobotArm.v1i.yolo26"
    real_vial_cases = []
    for split in ("valid", "test"):
        for img_p in sorted((robo_base / split / "images").glob("*")):
            im = cv2.imread(str(img_p))
            H, W = im.shape[:2]
            for line in (robo_base / split / "labels" / f"{img_p.stem}.txt").read_text().splitlines():
                parts = line.strip().split()
                if not parts or int(parts[0]) == 0:
                    continue
                cid = int(parts[0])
                xs = [float(x) * W for x in parts[1::2]]
                ys = [float(y) * H for y in parts[2::2]]
                crop = im[max(0, int(min(ys))):min(H, int(max(ys))), max(0, int(min(xs))):min(W, int(max(xs)))]
                real_vial_cases.append((split, crop, cid))

    print("\n=== Stage 2 OCR Comparison (cnn vs crnn vs ensemble) ===")
    for name, rdr in readers.items():
        clean_ok, clean_tot = evaluate(rdr, bottle_path, valid_ids)
        hard_ok = 0
        t0 = time.perf_counter()
        for bgr, truth in hard_cases:
            pred, _ = rdr.read_label(bgr, valid_ids=valid_ids)
            if pred == truth:
                hard_ok += 1
        ms_per_crop = 1000.0 * (time.perf_counter() - t0) / max(1, len(hard_cases))
        real_ok = sum(1 for _, crop, cid in real_vial_cases if rdr.read_vial(crop)[0] == cid)
        print(
            f"  [{name:8s}] clean={clean_ok}/{clean_tot} ({100*clean_ok/clean_tot:.1f}%) | "
            f"hard_degraded={hard_ok}/{len(hard_cases)} ({100*hard_ok/len(hard_cases):.1f}%) | "
            f"real_val_test={real_ok}/{len(real_vial_cases)} | latency={ms_per_crop:.2f} ms/crop"
        )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="output/models/label_crnn.onnx")
    ap.add_argument("--out-pt", default="output/models/label_crnn.pt")
    ap.add_argument("--bottle", default="data/assets/bottle_source.jpg")
    ap.add_argument("--map", default="data/workbench_map.json")
    ap.add_argument("--device", default="mps")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--samples", type=int, default=24000)
    ap.add_argument("--evaluate", action="store_true")
    a = ap.parse_args()

    mp = ROOT / a.map
    valid_ids = json.loads(mp.read_text(encoding="utf-8"))["valid_ids"] if mp.is_file() else [1, 6, 9, 26, 407]
    stats = train_and_export(
        ROOT / a.out,
        ROOT / a.out_pt,
        valid_ids,
        device_name=a.device,
        epochs=a.epochs,
        n_samples=a.samples,
    )
    print(f"Saved CRNN-CTC -> {a.out}: {stats}")

    if a.evaluate:
        crnn = SeqLabelOCR(ROOT / a.out, valid_ids=valid_ids)
        cnn = PrintedDigitReader(ROOT / "output" / "models" / "printed_digits.onnx", valid_ids=valid_ids)
        ens = CompositeDigitReader(crnn, cnn, mode="ensemble")
        _benchmark_readers({"cnn": cnn, "crnn": crnn, "ensemble": ens}, ROOT / a.bottle, valid_ids)


if __name__ == "__main__":
    main()
