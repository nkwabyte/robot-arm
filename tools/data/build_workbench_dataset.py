#!/usr/bin/env python3
"""Build a Raspberry Pi 5-ready 2-class YOLO detection dataset (`vial`, `ood`) for the real workbench.

Sources combined:
  1. Real annotated photos from Roboflow COCO-Segmentation (`RobotArm.v1i.coco-segmentation`):
       - Sample1 / Sample2 / Sample3 -> class 0 (`vial`)
       - DOD                          -> class 1 (`ood`: inhaler, lip balm, distractors)
     `val` and `test` splits remain 100% unaugmented real images.
  2. Synthetic domain-adapted workbench scenes (`--synth N`, default 600) added to `train`:
       - Polygon-masked `train`-only sprites + re-numbered `bottle_source.jpg` sprites
         (stamped with real 1-3 digit IDs from `data/workbench_map.json`)
       - Composited onto random perspective crops of `data/assets/workbench.jpg` with shadows,
         tilt, lighting jitter, glare, blur, and JPEG artifacts.

  python tools/build_workbench_dataset.py
  python tools/build_workbench_dataset.py --synth 600 --out data/dataset_vial_yolo
"""
import argparse
import json
import random
import shutil
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_COCO = ROOT / "data" / "dataset" / "RobotArm.v1i.coco-segmentation"
DEFAULT_WORKBENCH = ROOT / "data" / "assets" / "workbench.jpg"
DEFAULT_BOTTLE_SRC = ROOT / "data" / "assets" / "bottle_source.jpg"
DEFAULT_MAP = ROOT / "data" / "workbench_map.json"
DEFAULT_OUT = ROOT / "data" / "dataset_vial_yolo"

CLASS_NAMES = ["vial", "ood"]


def map_category(name: str) -> int | None:
    """Map Roboflow category name to binary class id (0=vial, 1=ood)."""
    low = name.strip().lower()
    if low.startswith("sample") or low == "vial":
        return 0
    if low in ("dod", "ood", "distractor"):
        return 1
    return None


def _bbox_to_yolo(bbox: list[float], img_w: int, img_h: int) -> tuple[float, float, float, float] | None:
    x, y, w, h = [float(v) for v in bbox]
    x1, y1 = max(0.0, x), max(0.0, y)
    x2, y2 = min(float(img_w), x + w), min(float(img_h), y + h)
    bw, bh = x2 - x1, y2 - y1
    if bw < 2.0 or bh < 2.0:
        return None
    xc = max(0.0, min(1.0, (x1 + x2) / 2.0 / img_w))
    yc = max(0.0, min(1.0, (y1 + y2) / 2.0 / img_h))
    nw = max(0.0, min(1.0, bw / img_w))
    nh = max(0.0, min(1.0, bh / img_h))
    return xc, yc, nw, nh


def _export_coco_split(coco_dir: Path, split_in: str, split_out: str, out_dir: Path) -> tuple[list[Path], dict[int, int]]:
    ann_file = coco_dir / split_in / "_annotations.coco.json"
    if not ann_file.exists():
        raise FileNotFoundError(f"Missing COCO annotation file: {ann_file}")
    data = json.loads(ann_file.read_text(encoding="utf-8"))
    cats = {c["id"]: map_category(c["name"]) for c in data.get("categories", [])}
    imgs = {im["id"]: im for im in data.get("images", [])}
    by_img: dict[int, list[str]] = {iid: [] for iid in imgs}
    counts = {0: 0, 1: 0}

    for ann in data.get("annotations", []):
        cls = cats.get(ann["category_id"])
        if cls is None:
            continue
        im = imgs[ann["image_id"]]
        yb = _bbox_to_yolo(ann["bbox"], im["width"], im["height"])
        if yb is None:
            continue
        by_img[ann["image_id"]].append(f"{cls} {yb[0]:.6f} {yb[1]:.6f} {yb[2]:.6f} {yb[3]:.6f}")
        counts[cls] += 1

    saved: list[Path] = []
    for iid, im in imgs.items():
        src = coco_dir / split_in / im["file_name"]
        if not src.exists():
            continue
        stem = Path(im["file_name"]).stem
        dst_img = out_dir / "images" / split_out / f"real_{stem}.jpg"
        dst_lbl = out_dir / "labels" / split_out / f"real_{stem}.txt"
        shutil.copy2(src, dst_img)
        dst_lbl.write_text("\n".join(by_img[iid]) + ("\n" if by_img[iid] else ""), encoding="utf-8")
        saved.append(dst_img)
    return saved, counts


def _extract_train_sprites(coco_dir: Path) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """Cut RGBA sprites from `train` polygons ONLY (never val/test, preventing data leakage)."""
    data = json.loads((coco_dir / "train" / "_annotations.coco.json").read_text(encoding="utf-8"))
    cats = {c["id"]: map_category(c["name"]) for c in data.get("categories", [])}
    imgs = {im["id"]: im for im in data.get("images", [])}
    loaded: dict[int, np.ndarray] = {}
    vials, oods = [], []

    for ann in data.get("annotations", []):
        cls = cats.get(ann["category_id"])
        segs = ann.get("segmentation") or []
        if cls is None or not segs:
            continue
        iid = ann["image_id"]
        if iid not in loaded:
            img = cv2.imread(str(coco_dir / "train" / imgs[iid]["file_name"]))
            if img is None:
                continue
            loaded[iid] = img
        img = loaded[iid]
        H, W = img.shape[:2]
        mask = np.zeros((H, W), np.uint8)
        for poly in segs:
            pts = np.asarray(poly, dtype=np.float32).reshape(-1, 2)
            if len(pts) >= 3:
                cv2.fillPoly(mask, [np.round(pts).astype(np.int32)], 255)
        ys, xs = np.nonzero(mask)
        if len(xs) == 0 or (xs.max() - xs.min()) < 16 or (ys.max() - ys.min()) < 24:
            continue
        x1, y1, x2, y2 = max(0, int(xs.min()) - 2), max(0, int(ys.min()) - 2), min(W, int(xs.max()) + 3), min(H, int(ys.max()) + 3)
        alpha = cv2.GaussianBlur(mask[y1:y2, x1:x2], (3, 3), 0.7)
        rgba = np.dstack([img[y1:y2, x1:x2], alpha])
        (vials if cls == 0 else oods).append(rgba)
    return vials, oods


def _load_bottle_source_template(path: Path) -> np.ndarray | None:
    """Segment bottle_source.jpg cleanly: exterior contour keeps glass & white label intact."""
    img = cv2.imread(str(path))
    if img is None:
        return None
    H, W = img.shape[:2]
    # Any pixel noticeably darker/coloured than pure studio white (255,255,255) is part of the bottle
    non_white = (img.min(axis=2) < 245).astype(np.uint8) * 255
    non_white = cv2.morphologyEx(non_white, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cnts, _ = cv2.findContours(non_white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    big = max(cnts, key=cv2.contourArea)
    fg = np.zeros((H, W), np.uint8)
    cv2.drawContours(fg, [big], -1, 255, -1)
    x, y, w, h = cv2.boundingRect(big)
    alpha = cv2.GaussianBlur(fg[y:y + h, x:x + w], (5, 5), 0.9)
    return np.dstack([img[y:y + h, x:x + w], alpha])


def _stamp_bottle_label(template_rgba: np.ndarray, text: str) -> np.ndarray:
    """Replace the printed number inside the white label of bottle_source with `text`."""
    sp = template_rgba.copy()
    H, W = sp.shape[:2]
    # Digits region inside the white label of the cropped bottle_source sprite
    lx1, lx2 = int(W * 0.22), int(W * 0.78)
    ly1, ly2 = int(H * 0.54), int(H * 0.73)
    bgr = sp[:, :, :3].copy()
    patch = bgr[ly1:ly2, lx1:lx2]
    bright = patch[patch.mean(axis=2) > 205]
    bg_col = tuple(int(c) for c in np.median(bright, axis=0)) if len(bright) else (242, 244, 246)
    cv2.rectangle(bgr, (lx1, ly1), (lx2, ly2), bg_col, -1)
    # Ensure label area is fully opaque
    sp[ly1:ly2, lx1:lx2, 3] = 255
    font = cv2.FONT_HERSHEY_DUPLEX
    scale = 4.6 if len(text) == 1 else (3.9 if len(text) == 2 else 3.0)
    thick = 9 if len(text) <= 2 else 7
    (tw, th), _ = cv2.getTextSize(text, font, scale, thick)
    tx = lx1 + max(2, (lx2 - lx1 - tw) // 2)
    ty = ly1 + (ly2 - ly1 + th) // 2
    cv2.putText(bgr, text, (tx, ty), font, scale, (18, 18, 22), thick, cv2.LINE_AA)
    sp[:, :, :3] = bgr
    return sp


def _random_workbench_bg(wb: np.ndarray, rng: random.Random, w: int, h: int) -> np.ndarray:
    H, W = wb.shape[:2]
    cw = rng.randint(int(W * 0.55), W)
    ch = max(120, int(cw * h / w))
    if ch > H:
        ch = H
        cw = min(W, int(ch * w / h))
    x0 = rng.randint(0, max(0, W - cw))
    y0 = rng.randint(0, max(0, H - ch))
    crop = wb[y0:y0 + ch, x0:x0 + cw]
    if rng.random() < 0.5:
        crop = cv2.flip(crop, 1)
    # Mild perspective warp (simulates robot camera tilt/yaw)
    dx = rng.uniform(0.0, 0.08) * cw
    dy = rng.uniform(0.0, 0.06) * ch
    src = np.float32([[0, 0], [cw, 0], [cw, ch], [0, ch]])
    dst = np.float32([
        [rng.uniform(0, dx), rng.uniform(0, dy)],
        [cw - rng.uniform(0, dx), rng.uniform(0, dy)],
        [cw - rng.uniform(0, dx), ch - rng.uniform(0, dy)],
        [rng.uniform(0, dx), ch - rng.uniform(0, dy)],
    ])
    M = cv2.getPerspectiveTransform(src, dst)
    bg = cv2.warpPerspective(crop, M, (w, h), borderMode=cv2.BORDER_REFLECT_101)
    alpha = rng.uniform(0.80, 1.18)
    beta = rng.uniform(-18, 18)
    return np.clip(bg.astype(np.float32) * alpha + beta, 0, 255).astype(np.uint8)


def _augment_sprite(rgba: np.ndarray, target_h: int, rng: random.Random) -> np.ndarray:
    sh, sw = rgba.shape[:2]
    scale = target_h / float(sh)
    nw, nh = max(8, int(round(sw * scale))), max(12, target_h)
    sp = cv2.resize(rgba, (nw, nh), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    angle = rng.uniform(-7.0, 7.0)
    M = cv2.getRotationMatrix2D((nw / 2.0, nh / 2.0), angle, 1.0)
    cos, sin = abs(M[0, 0]), abs(M[0, 1])
    rw, rh = int(nh * sin + nw * cos), int(nh * cos + nw * sin)
    M[0, 2] += (rw - nw) / 2.0
    M[1, 2] += (rh - nh) / 2.0
    sp = cv2.warpAffine(sp, M, (rw, rh), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0, 0))
    # Subtle brightness/contrast jitter
    bgr = sp[:, :, :3].astype(np.float32)
    bgr = np.clip(bgr * rng.uniform(0.82, 1.16) + rng.uniform(-14, 14), 0, 255).astype(np.uint8)
    sp[:, :, :3] = bgr
    return sp


def _paste_rgba(canvas: np.ndarray, rgba: np.ndarray, x: int, y: int, rng: random.Random) -> tuple[int, int, int, int] | None:
    H, W = canvas.shape[:2]
    sh, sw = rgba.shape[:2]
    x1, y1 = max(0, x), max(0, y)
    x2, y2 = min(W, x + sw), min(H, y + sh)
    if x2 - x1 < 10 or y2 - y1 < 14:
        return None
    # Soft elliptical contact shadow under base
    sx, sy = x + sw // 2 + rng.randint(-4, 6), min(H - 1, y + sh - 3)
    sh_layer = canvas.copy()
    cv2.ellipse(sh_layer, (sx, sy), (max(6, int(sw * 0.45)), max(3, int(sh * 0.06))), 0, 0, 360, (15, 15, 18), -1)
    cv2.addWeighted(sh_layer, 0.30, canvas, 0.70, 0.0, dst=canvas)

    roi_fg = rgba[y1 - y:y2 - y, x1 - x:x2 - x]
    a = (roi_fg[:, :, 3:4].astype(np.float32) / 255.0)
    roi_bg = canvas[y1:y2, x1:x2].astype(np.float32)
    blended = roi_fg[:, :, :3].astype(np.float32) * a + roi_bg * (1.0 - a)
    canvas[y1:y2, x1:x2] = np.clip(blended, 0, 255).astype(np.uint8)
    ys, xs = np.nonzero(roi_fg[:, :, 3] > 30)
    if len(xs) == 0:
        return None
    return int(x1 + xs.min()), int(y1 + ys.min()), int(x1 + xs.max()) + 1, int(y1 + ys.max()) + 1


def _draw_preview(img: np.ndarray, lbl_lines: list[str], out_path: Path) -> None:
    vis = img.copy()
    H, W = vis.shape[:2]
    for line in lbl_lines:
        parts = line.split()
        cls = int(parts[0])
        xc, yc, bw, bh = map(float, parts[1:5])
        x1, y1 = int((xc - bw / 2) * W), int((yc - bh / 2) * H)
        x2, y2 = int((xc + bw / 2) * W), int((yc + bh / 2) * H)
        col = (0, 215, 0) if cls == 0 else (0, 0, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
        cv2.putText(vis, CLASS_NAMES[cls], (x1, max(14, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    cv2.imwrite(str(out_path), vis)


def build_dataset(
    coco_dir: Path,
    workbench_path: Path,
    bottle_src_path: Path,
    map_path: Path,
    out_dir: Path,
    synth_count: int = 600,
    seed: int = 42,
    img_w: int = 640,
    img_h: int = 480,
) -> dict:
    rng = random.Random(seed)
    wb = cv2.imread(str(workbench_path))
    if wb is None:
        raise FileNotFoundError(f"Could not read workbench image: {workbench_path}")
    valid_ids = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 21, 26, 105, 208, 307, 407, 507, 610, 714]
    if map_path.exists():
        valid_ids = json.loads(map_path.read_text(encoding="utf-8")).get("valid_ids", valid_ids)

    shutil.rmtree(out_dir, ignore_errors=True)
    for sub in ("images/train", "images/val", "images/test", "labels/train", "labels/val", "labels/test", "preview"):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    real_counts = {}
    real_train_imgs: list[Path] = []
    for split_in, split_out in (("train", "train"), ("valid", "val"), ("test", "test")):
        saved, cnt = _export_coco_split(coco_dir, split_in, split_out, out_dir)
        real_counts[split_out] = {"images": len(saved), "anns": cnt}
        if split_out == "train":
            real_train_imgs = saved

    vial_sprites, ood_sprites = _extract_train_sprites(coco_dir)
    if not vial_sprites or not ood_sprites:
        raise RuntimeError(f"Expected both vial and ood sprites in train split (got {len(vial_sprites)}, {len(ood_sprites)})")
    bottle_tpl = _load_bottle_source_template(bottle_src_path)

    synth_anns = {0: 0, 1: 0}
    preview_synth = 0
    for idx in range(synth_count):
        canvas = _random_workbench_bg(wb, rng, img_w, img_h)
        n_vials = rng.randint(1, 4)
        n_oods = rng.randint(0, 2)
        items = [(0, rng.choice(vial_sprites) if (bottle_tpl is None or rng.random() < 0.65) else _stamp_bottle_label(bottle_tpl, str(rng.choice(valid_ids))))
                 for _ in range(n_vials)]
        items += [(1, rng.choice(ood_sprites)) for _ in range(n_oods)]
        # Sort top-to-bottom (depth painter's order)
        placements = []
        occupied: list[tuple[int, int, int, int]] = []
        for cls, raw_sp in items:
            for _ in range(15):
                yc_floor = rng.uniform(0.32, 0.94)
                # Perspective scale: further back (smaller y) -> shorter object
                target_h = int(55 + (yc_floor - 0.30) * 230 * rng.uniform(0.85, 1.15))
                sp = _augment_sprite(raw_sp, max(45, min(250, target_h)), rng)
                sh, sw = sp.shape[:2]
                px = rng.randint(8, max(8, img_w - sw - 8))
                py = max(4, int(yc_floor * img_h) - sh)
                box = (px, py, px + sw, py + sh)
                # Keep centers reasonably separated to avoid total occlusion
                cx, cy = px + sw / 2, py + sh / 2
                if any(abs(cx - (ox1 + ox2) / 2) < 0.55 * (sw + (ox2 - ox1)) / 2 and abs(cy - (oy1 + oy2) / 2) < 0.35 * sh
                       for ox1, oy1, ox2, oy2 in occupied):
                    continue
                occupied.append(box)
                placements.append((py + sh, cls, sp, px, py))
                break
        placements.sort(key=lambda t: t[0])

        lbl_lines = []
        for _, cls, sp, px, py in placements:
            res = _paste_rgba(canvas, sp, px, py, rng)
            if res is None:
                continue
            bx1, by1, bx2, by2 = res
            yb = _bbox_to_yolo([bx1, by1, bx2 - bx1, by2 - by1], img_w, img_h)
            if yb is None:
                continue
            lbl_lines.append(f"{cls} {yb[0]:.6f} {yb[1]:.6f} {yb[2]:.6f} {yb[3]:.6f}")
            synth_anns[cls] += 1

        if rng.random() < 0.35:
            k = rng.choice((3, 5))
            canvas = cv2.GaussianBlur(canvas, (k, k), 0)

        stem = f"synth_{idx:04d}"
        img_out = out_dir / "images" / "train" / f"{stem}.jpg"
        cv2.imwrite(str(img_out), canvas, [cv2.IMWRITE_JPEG_QUALITY, rng.randint(72, 95)])
        (out_dir / "labels" / "train" / f"{stem}.txt").write_text(
            "\n".join(lbl_lines) + ("\n" if lbl_lines else ""), encoding="utf-8"
        )
        if preview_synth < 8:
            _draw_preview(canvas, lbl_lines, out_dir / "preview" / f"{stem}.jpg")
            preview_synth += 1

    for rp in real_train_imgs[:4]:
        rim = cv2.imread(str(rp))
        rlbl = (out_dir / "labels" / "train" / f"{rp.stem}.txt").read_text(encoding="utf-8").splitlines()
        if rim is not None:
            _draw_preview(rim, rlbl, out_dir / "preview" / f"{rp.stem}.jpg")

    yaml_text = (
        f"path: {out_dir.resolve()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "test: images/test\n"
        f"nc: {len(CLASS_NAMES)}\n"
        f"names: {CLASS_NAMES}\n"
    )
    (out_dir / "data.yaml").write_text(yaml_text, encoding="utf-8")
    return {"out": str(out_dir), "real": real_counts, "synth_images": synth_count, "synth_anns": synth_anns}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--coco", type=Path, default=DEFAULT_COCO)
    ap.add_argument("--workbench", type=Path, default=DEFAULT_WORKBENCH)
    ap.add_argument("--bottle-source", type=Path, default=DEFAULT_BOTTLE_SRC)
    ap.add_argument("--map", type=Path, default=DEFAULT_MAP)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--synth", type=int, default=600)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--img-w", type=int, default=640)
    ap.add_argument("--img-h", type=int, default=480)
    args = ap.parse_args()

    summary = build_dataset(args.coco, args.workbench, args.bottle_source, args.map, args.out,
                            synth_count=args.synth, seed=args.seed, img_w=args.img_w, img_h=args.img_h)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
