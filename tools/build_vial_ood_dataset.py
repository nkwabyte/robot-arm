#!/usr/bin/env python3
"""Build a camera-frame 2-class YOLO dataset (`vial` vs `ood`) focused on clean vial vs distractor discrimination.

Key design:
  1. Uses real COCO-segmentation splits untouched for `train` (11), `val` (3), and `test` (2).
  2. Combines real COCO `train` vial & OOD cutouts with 111+ open-license internet OOD sprites
     (`data/ood_web/manifest.json`) on realistic 640x480 tabletop + wall camera frames.
  3. Applies an adversarial white paper number sticker (`1, 2, 3, 6, 9, 12, 26`) to ~50% of
     OOD objects while keeping ground-truth class = `ood` so a label alone never makes a vial.
  4. Balances mixed (`45%`), pure-OOD (`25%`), pure-vial (`20%`), and empty (`10%`) scenes.
  5. Exports a held-out `test_hard_ood` split (`40` frames) built ONLY from unseen `test_unseen`
     OOD sprites (half plain, half with adversarial numbered labels).

Usage:
    uv run --no-sync python tools/build_vial_ood_dataset.py --synth 1000
"""
from __future__ import annotations

import argparse
import json
import random
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.build_workbench_dataset import (  # noqa: E402
    CLASS_NAMES,
    _augment_sprite,
    _bbox_to_yolo,
    _draw_preview,
    _export_coco_split,
    _extract_train_sprites,
    _load_bottle_source_template,
    _paste_rgba,
    _stamp_bottle_label,
)

DEFAULT_COCO = ROOT / "data" / "dataset" / "RobotArm.v1i.coco-segmentation"
DEFAULT_OOD_MANIFEST = ROOT / "data" / "ood_web" / "manifest.json"
DEFAULT_WORKBENCH = ROOT / "data" / "assets" / "workbench.jpg"
DEFAULT_BOTTLE_SRC = ROOT / "data" / "assets" / "bottle_source.jpg"
DEFAULT_OUT = ROOT / "data" / "dataset_vial_ood_yolo"


def _apply_adversarial_label(rgba: np.ndarray, text: str, rng: random.Random) -> np.ndarray:
    """Tape a white rectangular paper sticker with dark number text onto the middle of an OOD object."""
    sp = rgba.copy()
    H, W = sp.shape[:2]
    ys, xs = np.nonzero(sp[:, :, 3] > 60)
    if len(xs) < 20:
        return sp
    ox1, ox2 = int(xs.min()), int(xs.max())
    oy1, oy2 = int(ys.min()), int(ys.max())
    ow, oh = max(8, ox2 - ox1), max(12, oy2 - oy1)

    lw = max(14, int(ow * rng.uniform(0.45, 0.72)))
    lh = max(12, int(oh * rng.uniform(0.14, 0.24)))
    cx = (ox1 + ox2) // 2 + int(ow * rng.uniform(-0.08, 0.08))
    cy = oy1 + int(oh * rng.uniform(0.36, 0.58))
    x1 = max(ox1, min(W - lw, cx - lw // 2))
    y1 = max(oy1, min(H - lh, cy - lh // 2))
    x2, y2 = min(W, x1 + lw), min(H, y1 + lh)
    if (x2 - x1) < 10 or (y2 - y1) < 8:
        return sp

    bgr = sp[:, :, :3].copy()
    paper = rng.randint(226, 248)
    bg_col = (paper - rng.randint(0, 6), paper - rng.randint(0, 4), paper)
    cv2.rectangle(bgr, (x1, y1), (x2, y2), bg_col, -1)
    cv2.rectangle(bgr, (x1, y1), (x2 - 1, y2 - 1), (185, 185, 190), 1)
    sp[y1:y2, x1:x2, 3] = np.maximum(sp[y1:y2, x1:x2, 3], 245)

    # Fit dark digit(s) cleanly inside sticker
    font = rng.choice((cv2.FONT_HERSHEY_SIMPLEX, cv2.FONT_HERSHEY_DUPLEX, cv2.FONT_HERSHEY_SCRIPT_SIMPLEX))
    scale = max(0.35, min(2.5, (y2 - y1) * 0.025))
    thick = max(1, int(round(scale * 2.2)))
    (tw, th), _ = cv2.getTextSize(text, font, scale, thick)
    if tw > (x2 - x1 - 4):
        scale *= max(0.4, (x2 - x1 - 4) / float(max(1, tw)))
        thick = max(1, int(round(scale * 2.0)))
        (tw, th), _ = cv2.getTextSize(text, font, scale, thick)
    tx = x1 + max(1, (x2 - x1 - tw) // 2)
    ty = y1 + (y2 - y1 + th) // 2
    ink = (rng.randint(15, 40), rng.randint(15, 40), rng.randint(20, 45))
    cv2.putText(bgr, text, (tx, ty), font, scale, ink, thick, cv2.LINE_AA)
    sp[:, :, :3] = bgr
    return sp


def _tabletop_background(w: int, h: int, rng: random.Random, wb: np.ndarray | None, wood_bg: np.ndarray | None) -> np.ndarray:
    """Synthesize realistic indoor robot camera viewpoints: white/beige lab desk+wall, wood desk, or matte workbench."""
    mode = rng.random()
    if mode < 0.55:
        # Clean light-grey / warm lab table + matte wall horizon (matches Roboflow camera environment)
        hy = int(h * rng.uniform(0.30, 0.52))
        wall_base = rng.randint(165, 222)
        desk_base = rng.randint(155, 215)
        wall = np.array([wall_base - 12, wall_base, wall_base + 8], np.float32)
        desk = np.array([desk_base + 4, desk_base + 2, desk_base], np.float32)

        bg = np.empty((h, w, 3), np.float32)
        y_grad = np.linspace(0.92, 1.06, hy, dtype=np.float32)[:, None, None]
        bg[:hy] = wall[None, None, :] * y_grad
        d_grad = np.linspace(0.94, 1.05, h - hy, dtype=np.float32)[:, None, None]
        bg[hy:] = desk[None, None, :] * d_grad
        cv2.line(bg, (0, hy), (w, hy), (float(wall[0] * 0.72), float(wall[1] * 0.72), float(wall[2] * 0.72)), 2)
        # Subtle lighting gradient across frame + grain
        x_grad = np.linspace(rng.uniform(0.90, 0.98), rng.uniform(1.02, 1.10), w, dtype=np.float32)[None, :, None]
        bg *= x_grad
        noise = np.random.default_rng(rng.randint(0, 1 << 30)).normal(0, 3.0, (h, w, 3)).astype(np.float32)
        return np.clip(bg + noise, 0, 255).astype(np.uint8)
    elif mode < 0.78 and wood_bg is not None:
        wh, ww = wood_bg.shape[:2]
        x0 = rng.randint(0, max(0, ww - w // 2))
        y0 = rng.randint(0, max(0, wh - h // 2))
        crop = cv2.resize(wood_bg[y0 : min(wh, y0 + h), x0 : min(ww, x0 + w)], (w, h))
        return np.clip(crop.astype(np.float32) * rng.uniform(0.85, 1.15) + rng.uniform(-12, 12), 0, 255).astype(np.uint8)
    elif wb is not None:
        H, W = wb.shape[:2]
        cw = rng.randint(int(W * 0.50), W)
        ch = min(H, max(120, int(cw * h / w)))
        x0 = rng.randint(0, max(0, W - cw))
        y0 = rng.randint(0, max(0, H - ch))
        crop = cv2.resize(wb[y0 : y0 + ch, x0 : x0 + cw], (w, h))
        return np.clip(crop.astype(np.float32) * rng.uniform(0.82, 1.18) + rng.uniform(-14, 14), 0, 255).astype(np.uint8)
    return np.full((h, w, 3), 185, np.uint8)


def _compose_scene(
    vial_pool: list[np.ndarray],
    ood_pool: list[np.ndarray],
    bottle_tpl: np.ndarray | None,
    wb: np.ndarray | None,
    wood_bg: np.ndarray | None,
    rng: random.Random,
    n_vials: int,
    n_oods: int,
    ood_label_prob: float,
    img_w: int = 640,
    img_h: int = 480,
) -> tuple[np.ndarray, list[str], dict[int, int]]:
    canvas = _tabletop_background(img_w, img_h, rng, wb, wood_bg)
    adv_nums = ["1", "2", "3", "6", "9", "12", "26", "105"]
    items: list[tuple[int, np.ndarray]] = []
    for _ in range(n_vials):
        if bottle_tpl is not None and rng.random() < 0.20:
            items.append((0, _stamp_bottle_label(bottle_tpl, rng.choice(adv_nums))))
        else:
            items.append((0, rng.choice(vial_pool)))
    for _ in range(n_oods):
        sp = rng.choice(ood_pool)
        if rng.random() < ood_label_prob:
            sp = _apply_adversarial_label(sp, rng.choice(adv_nums), rng)
        items.append((1, sp))

    placements = []
    occupied: list[tuple[int, int, int, int]] = []
    for cls, raw_sp in items:
        for _ in range(18):
            yc_floor = rng.uniform(0.45, 0.94)
            target_h = int(75 + (yc_floor - 0.42) * 320 * rng.uniform(0.82, 1.18))
            sp = _augment_sprite(raw_sp, max(55, min(280, target_h)), rng)
            sh, sw = sp.shape[:2]
            if sw > int(img_w * 0.45):
                sc = (img_w * rng.uniform(0.18, 0.34)) / float(sw)
                sp = cv2.resize(sp, (max(12, int(sw * sc)), max(16, int(sh * sc))), interpolation=cv2.INTER_AREA)
                sh, sw = sp.shape[:2]
            px = rng.randint(8, max(8, img_w - sw - 8))
            py = max(6, int(yc_floor * img_h) - sh)
            box = (px, py, px + sw, py + sh)
            cx, cy = px + sw / 2, py + sh / 2
            if any(
                abs(cx - (ox1 + ox2) / 2) < 0.65 * (sw + (ox2 - ox1)) / 2
                and abs(cy - (oy1 + oy2) / 2) < 0.45 * sh
                for ox1, oy1, ox2, oy2 in occupied
            ):
                continue
            occupied.append(box)
            placements.append((py + sh, cls, sp, px, py))
            break
    placements.sort(key=lambda t: t[0])

    lbl_lines: list[str] = []
    counts = {0: 0, 1: 0}
    for _, cls, sp, px, py in placements:
        res = _paste_rgba(canvas, sp, px, py, rng)
        if res is None:
            continue
        bx1, by1, bx2, by2 = res
        yb = _bbox_to_yolo([bx1, by1, bx2 - bx1, by2 - by1], img_w, img_h)
        if yb is None:
            continue
        lbl_lines.append(f"{cls} {yb[0]:.6f} {yb[1]:.6f} {yb[2]:.6f} {yb[3]:.6f}")
        counts[cls] += 1

    if rng.random() < 0.25:
        canvas = cv2.GaussianBlur(canvas, (3, 3), 0)
    return canvas, lbl_lines, counts


def build_vial_ood_dataset(
    coco_dir: Path,
    ood_manifest: Path,
    workbench_path: Path,
    bottle_src_path: Path,
    out_dir: Path,
    synth_count: int = 1000,
    hard_ood_count: int = 40,
    seed: int = 42,
    img_w: int = 640,
    img_h: int = 480,
) -> dict:
    rng = random.Random(seed)
    wb = cv2.imread(str(workbench_path)) if workbench_path.exists() else None
    wood_patch_path = ROOT / "data" / "dataset_real" / "bottles" / "IMG_1483_n1.jpg"
    wood_bg = None
    if wood_patch_path.exists():
        wimg = cv2.imread(str(wood_patch_path))
        if wimg is not None:
            # Crop clean wood grain region away from central vial
            wood_bg = wimg[:, : int(wimg.shape[1] * 0.36)]

    shutil.rmtree(out_dir, ignore_errors=True)
    for sub in (
        "images/train", "images/val", "images/test", "images/test_hard_ood",
        "labels/train", "labels/val", "labels/test", "labels/test_hard_ood",
        "preview",
    ):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    real_counts = {}
    for split_in, split_out in (("train", "train"), ("valid", "val"), ("test", "test")):
        saved, cnt = _export_coco_split(coco_dir, split_in, split_out, out_dir)
        real_counts[split_out] = {"images": len(saved), "anns": cnt}

    vial_sprites, coco_ood_sprites = _extract_train_sprites(coco_dir)
    if not vial_sprites or not coco_ood_sprites:
        raise RuntimeError("Missing real train sprites from COCO segmentation export")

    def _load_web(entries):
        out = []
        for it in entries:
            im = cv2.imread(str(ood_root / it["sprite"]), cv2.IMREAD_UNCHANGED)
            if im is None or im.ndim < 3 or im.shape[2] != 4:
                continue
            h, w = im.shape[:2]
            fill = float((im[:, :, 3] > 60).mean())
            if fill < 0.20 or max(h, w) / max(1, min(h, w)) > 4.5:
                continue
            if w > 1.35 * h:
                im = cv2.rotate(im, cv2.ROTATE_90_CLOCKWISE)
            out.append(im)
        return out

    man = json.loads(ood_manifest.read_text(encoding="utf-8"))
    ood_root = ood_manifest.parent
    web_train_oods = _load_web(man["train"])
    web_test_oods = _load_web(man["test_unseen"])
    if not web_train_oods or not web_test_oods:
        raise RuntimeError("Missing internet OOD sprites; run tools/fetch_ood_dataset.py first")

    # Mix 40% Roboflow OODs (Robb inhaler + Vaseline) with 60% diverse internet OOD sprites
    train_ood_pool = coco_ood_sprites * max(1, int(round(0.66 * len(web_train_oods) / len(coco_ood_sprites)))) + web_train_oods
    bottle_tpl = _load_bottle_source_template(bottle_src_path)

    synth_anns = {0: 0, 1: 0}
    for idx in range(synth_count):
        p = rng.random()
        if p < 0.45:
            nv, no = rng.randint(1, 3), rng.randint(1, 3)
        elif p < 0.70:
            nv, no = 0, rng.randint(1, 4)
        elif p < 0.90:
            nv, no = rng.randint(1, 3), 0
        else:
            nv, no = 0, 0

        canvas, lbl_lines, cnt = _compose_scene(
            vial_sprites, train_ood_pool, bottle_tpl, wb, wood_bg, rng, nv, no,
            ood_label_prob=0.50, img_w=img_w, img_h=img_h,
        )
        synth_anns[0] += cnt[0]
        synth_anns[1] += cnt[1]
        stem = f"cam_{idx:04d}"
        cv2.imwrite(str(out_dir / "images" / "train" / f"{stem}.jpg"), canvas, [cv2.IMWRITE_JPEG_QUALITY, rng.randint(75, 95)])
        (out_dir / "labels" / "train" / f"{stem}.txt").write_text("\n".join(lbl_lines) + ("\n" if lbl_lines else ""), encoding="utf-8")
        if idx < 10:
            _draw_preview(canvas, lbl_lines, out_dir / "preview" / f"{stem}.jpg")

    # Held-out Hard-OOD benchmark using ONLY unseen `test_unseen` internet OOD sprites
    hard_anns = {0: 0, 1: 0}
    for idx in range(hard_ood_count):
        nv = 1 if idx % 3 == 0 else 0
        no = rng.randint(1, 3)
        lprob = 1.0 if idx % 2 == 1 else 0.0
        canvas, lbl_lines, cnt = _compose_scene(
            vial_sprites, web_test_oods, bottle_tpl, wb, wood_bg, rng, nv, no,
            ood_label_prob=lprob, img_w=img_w, img_h=img_h,
        )
        hard_anns[0] += cnt[0]
        hard_anns[1] += cnt[1]
        stem = f"hard_ood_{idx:03d}"
        cv2.imwrite(str(out_dir / "images" / "test_hard_ood" / f"{stem}.jpg"), canvas, [cv2.IMWRITE_JPEG_QUALITY, 90])
        (out_dir / "labels" / "test_hard_ood" / f"{stem}.txt").write_text("\n".join(lbl_lines) + ("\n" if lbl_lines else ""), encoding="utf-8")
        if idx < 4:
            _draw_preview(canvas, lbl_lines, out_dir / "preview" / f"{stem}.jpg")

    yaml_text = (
        f"path: {out_dir.resolve()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "test: images/test\n"
        f"nc: {len(CLASS_NAMES)}\n"
        f"names: {CLASS_NAMES}\n"
    )
    (out_dir / "data.yaml").write_text(yaml_text, encoding="utf-8")
    return {
        "out": str(out_dir),
        "real": real_counts,
        "synth_train_frames": synth_count,
        "synth_train_anns": synth_anns,
        "web_train_oods": len(web_train_oods),
        "web_test_unseen_oods": len(web_test_oods),
        "hard_ood_test_frames": hard_ood_count,
        "hard_ood_test_anns": hard_anns,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--coco", type=Path, default=DEFAULT_COCO)
    ap.add_argument("--ood-manifest", type=Path, default=DEFAULT_OOD_MANIFEST)
    ap.add_argument("--workbench", type=Path, default=DEFAULT_WORKBENCH)
    ap.add_argument("--bottle-source", type=Path, default=DEFAULT_BOTTLE_SRC)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--synth", type=int, default=1000)
    ap.add_argument("--hard-ood", type=int, default=40)
    ap.add_argument("--seed", type=int, default=42)
    a = ap.parse_args()

    res = build_vial_ood_dataset(
        a.coco, a.ood_manifest, a.workbench, a.bottle_source, a.out,
        synth_count=a.synth, hard_ood_count=a.hard_ood, seed=a.seed,
    )
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()


