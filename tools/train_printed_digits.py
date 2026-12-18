#!/usr/bin/env python3
"""Train the upright 1-3 digit printed label reader -> output/models/printed_digits.npz.

  uv run --no-sync python tools/train_printed_digits.py --evaluate
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from main.vision.handwritten import glyph_features, normalise_glyph, rotate_mask  # noqa: E402
from main.vision.printed_digits import PrintedDigitReader, segment_digits  # noqa: E402

FONTS = (
    cv2.FONT_HERSHEY_SIMPLEX,
    cv2.FONT_HERSHEY_DUPLEX,
    cv2.FONT_HERSHEY_TRIPLEX,
    cv2.FONT_HERSHEY_COMPLEX,
)


def _render_digit_mask(d: int, font: int, scale: float, thick: int) -> np.ndarray:
    canvas = np.zeros((130, 110), np.uint8)
    cv2.putText(canvas, str(d), (20, 100), font, scale, 255, thick, cv2.LINE_AA)
    return (canvas > 110).astype(np.uint8) * 255


def _render_label_bgr(text: str, font: int = cv2.FONT_HERSHEY_SIMPLEX, scale: float = 1.6,
                      thick: int = 3, angle: float = 0.0, blur: int = 0) -> np.ndarray:
    canvas = np.full((110, 180, 3), 242, np.uint8)
    (tw, th), _ = cv2.getTextSize(text, font, scale, thick)
    tx = max(6, (180 - tw) // 2)
    ty = (110 + th) // 2
    cv2.putText(canvas, text, (tx, ty), font, scale, (18, 18, 22), thick, cv2.LINE_AA)
    if angle:
        M = cv2.getRotationMatrix2D((90.0, 55.0), angle, 1.0)
        canvas = cv2.warpAffine(canvas, M, (180, 110), borderValue=(242, 242, 242))
    if blur > 0:
        canvas = cv2.GaussianBlur(canvas, (blur, blur), 0)
    return canvas


def _bottle_source_digits(bottle_path: Path) -> list[tuple[np.ndarray, str]]:
    img = cv2.imread(str(bottle_path))
    if img is None:
        return []
    H, W = img.shape[:2]
    crop = img[int(H * 0.54):int(H * 0.72), int(W * 0.34):int(W * 0.66)]
    masks = segment_digits(crop)
    if len(masks) != 2:
        return []
    return [(masks[0], "1"), (masks[1], "2")]


def build_training_data(bottle_path: Path, seed: int = 7) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    X, y = [], []

    # Upright printed digits (-24..+24 deg keeps 6 and 9 completely separate)
    for d in range(10):
        for font in FONTS:
            for thick in (2, 4, 6):
                base = _render_digit_mask(d, font, 2.8, thick)
                for ang in range(-24, 25, 6):
                    for scale, dil in ((1.0, 0), (0.65, 0), (1.0, 1)):
                        m = rotate_mask(base, ang + rng.uniform(-2.5, 2.5), 1.0)
                        if scale != 1.0:
                            m = cv2.resize(m, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                            m = (m > 70).astype(np.uint8) * 255
                        if dil:
                            m = cv2.dilate(m, np.ones((2, 2), np.uint8))
                        g = normalise_glyph(m)
                        if g is not None:
                            X.append(glyph_features(g))
                            y.append(str(d))

    # Real printed digit glyphs from bottle_source.jpg ("12")
    for mask, lab in _bottle_source_digits(bottle_path):
        for ang in range(-22, 23, 5):
            for scale in (1.0, 0.7, 0.45):
                m = rotate_mask(mask, ang, 1.0)
                if scale != 1.0:
                    m = cv2.resize(m, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                    m = (m > 70).astype(np.uint8) * 255
                g = normalise_glyph(m)
                if g is not None:
                    X.append(glyph_features(g))
                    y.append(lab)

    # Hard negative non-digit shapes (horizontal bars, solid blocks, glare speckles)
    negs = []
    bar = np.zeros((40, 40), np.uint8)
    cv2.rectangle(bar, (2, 16), (38, 22), 255, -1)
    negs.append(bar)
    box = np.zeros((40, 40), np.uint8)
    cv2.rectangle(box, (4, 4), (36, 36), 255, -1)
    negs.append(box)
    diag = np.zeros((40, 40), np.uint8)
    cv2.line(diag, (2, 36), (38, 4), 255, 3)
    negs.append(diag)
    for m0 in negs:
        for ang in range(-30, 31, 10):
            g = normalise_glyph(rotate_mask(m0, ang, 1.0))
            if g is not None:
                X.append(glyph_features(g))
                y.append("x")

    return np.asarray(X, np.float32), np.asarray(y)


def evaluate(reader: PrintedDigitReader, bottle_path: Path, valid_ids: list[int]) -> tuple[int, int]:
    cases = [
        ("1", 1), ("6", 6), ("9", 9), ("11", 11), ("26", 26),
        ("105", 105), ("208", 208), ("407", 407), ("610", 610), ("714", 714),
    ]
    ok = total = 0
    for txt, truth in cases:
        for font in (cv2.FONT_HERSHEY_DUPLEX, cv2.FONT_HERSHEY_SIMPLEX):
            for ang in (-12.0, 0.0, 12.0):
                lbl = _render_label_bgr(txt, font=font, angle=ang, blur=3 if ang != 0 else 0)
                pred, _ = reader.read_label(lbl, valid_ids=valid_ids)
                total += 1
                if pred == truth:
                    ok += 1
                else:
                    print(f"  MISS: '{txt}' font={font} ang={ang} -> {pred}")
    vial = cv2.imread(str(bottle_path))
    if vial is not None:
        total += 1
        pred, conf = reader.read_vial(vial, valid_ids=False)
        rejected_in_whitelist, _ = reader.read_vial(vial)
        if pred == 12 and rejected_in_whitelist is None:
            ok += 1
            print(f"  bottle_source.jpg -> {pred} (conf={conf}; rejected by 123-node whitelist as expected)")
        else:
            print(f"  MISS: bottle_source.jpg -> pred={pred}, whitelist={rejected_in_whitelist}")
    print(f"Evaluation: {ok}/{total} ({100.0 * ok / max(total, 1):.1f}%)")
    return ok, total


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bottle-source", type=Path, default=ROOT / "data" / "assets" / "bottle_source.jpg")
    ap.add_argument("--map", type=Path, default=ROOT / "data" / "workbench_map.json")
    ap.add_argument("--out", type=Path, default=ROOT / "output" / "models" / "printed_digits.npz")
    ap.add_argument("--evaluate", action="store_true")
    args = ap.parse_args()

    X, y = build_training_data(args.bottle_source)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(str(args.out), X=X, y=y)
    print(f"Saved {args.out}: {len(y)} samples, classes={sorted(set(y.tolist()))}")

    if args.evaluate:
        valid_ids = [1, 6, 9, 11, 26, 105, 208, 407, 610, 714]
        if args.map.exists():
            valid_ids = json.loads(args.map.read_text(encoding="utf-8")).get("valid_ids", valid_ids)
        reader = PrintedDigitReader(args.out, valid_ids=valid_ids)
        ok, total = evaluate(reader, args.bottle_source, valid_ids)
        if ok < total * 0.95:
            sys.exit(1)


if __name__ == "__main__":
    main()
