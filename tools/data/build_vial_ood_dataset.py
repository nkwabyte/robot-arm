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

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.data.build_workbench_dataset import (  # noqa: E402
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


def _tabletop_background(w: int, h: int, rng: random.Random) -> np.ndarray:
    """Synthesize realistic indoor tabletop + wall camera viewpoints (no workbench overlay)."""
    np_rng = np.random.default_rng(rng.randint(0, 1 << 30))
    mode = rng.random()
    bg = np.empty((h, w, 3), np.float32)

    if mode < 0.90:
        hy = int(h * rng.uniform(0.32, 0.54))
        if mode < 0.45:
            # Clean matte white / light-grey lab desk + warm beige/cream wall (matches Roboflow photos)
            wb_val = rng.randint(172, 224)
            db_val = rng.randint(168, 218)
            wall = np.array([wb_val - 14, wb_val - 2, wb_val + 8], np.float32)
            desk = np.array([db_val + 4, db_val + 2, db_val], np.float32)
        elif mode < 0.70:
            # Warm light-wood / oak tabletop + neutral off-white wall
            wb_val = rng.randint(185, 226)
            wall = np.array([wb_val - 6, wb_val, wb_val + 5], np.float32)
            wood_r = rng.randint(145, 195)
            desk = np.array([wood_r * 0.62, wood_r * 0.78, wood_r], np.float32)
        else:
            # Matte dark-slate / grey bench + light-grey/cool indoor wall
            wb_val = rng.randint(178, 216)
            wall = np.array([wb_val + 6, wb_val + 2, wb_val - 4], np.float32)
            sb_val = rng.randint(82, 132)
            desk = np.array([sb_val + 8, sb_val + 3, sb_val], np.float32)

        y_grad = np.linspace(0.92, 1.06, hy, dtype=np.float32)[:, None, None]
        bg[:hy] = wall[None, None, :] * y_grad
        d_grad = np.linspace(0.93, 1.06, h - hy, dtype=np.float32)[:, None, None]
        bg[hy:] = desk[None, None, :] * d_grad

        # Subtle wood grain streaks on the oak tabletop variant
        if 0.45 <= mode < 0.70:
            grain = np_rng.normal(0.0, 4.5, (1, w, 1)).astype(np.float32)
            bg[hy:] += grain

        edge_col = (float(wall[0] * 0.74), float(wall[1] * 0.74), float(wall[2] * 0.74))
        cv2.line(bg, (0, hy), (w, hy), edge_col, 2)
    else:
        # Plain neutral lab table surface with gentle lighting gradient (top-down / steep tilt)
        base = rng.randint(145, 208)
        surf = np.array([base + rng.randint(-6, 6), base + rng.randint(-4, 4), base + rng.randint(-4, 8)], np.float32)
        y_grad = np.linspace(0.90, 1.08, h, dtype=np.float32)[:, None, None]
        bg[:] = surf[None, None, :] * y_grad

    x_grad = np.linspace(rng.uniform(0.91, 0.98), rng.uniform(1.02, 1.09), w, dtype=np.float32)[None, :, None]
    bg *= x_grad

    # Draw subtle dark cable/cord curves or desk edge near corners on ~18% of frames (suppresses bg FPs)
    if rng.random() < 0.18:
        hy_low = int(h * 0.48)
        pts = np.array([
            [rng.randint(int(w * 0.65), w - 5), rng.randint(hy_low, h - 10)],
            [rng.randint(int(w * 0.55), w - 20), rng.randint(hy_low, h - 5)],
            [rng.randint(int(w * 0.70), w + 10), rng.randint(hy_low, h + 5)],
        ], dtype=np.int32)
        cv2.polylines(bg, [pts], False, (rng.randint(25, 55), rng.randint(25, 55), rng.randint(28, 60)), rng.randint(2, 4), cv2.LINE_AA)

    noise = np_rng.normal(0.0, 3.0, (h, w, 3)).astype(np.float32)
    return np.clip(bg + noise, 0, 255).astype(np.uint8)


def _compose_scene(
    vial_pool: list[np.ndarray],
    ood_pool: list[np.ndarray],
    bottle_tpl: np.ndarray | None,
    rng: random.Random,
    n_vials: int,
    n_oods: int,
    ood_label_prob: float,
    img_w: int = 640,
    img_h: int = 480,
) -> tuple[np.ndarray, list[str], dict[int, int]]:
    canvas = _tabletop_background(img_w, img_h, rng)
    adv_nums = ["1", "2", "3", "6", "9", "12", "26", "105"]
    items: list[tuple[int, np.ndarray]] = []
    for _ in range(n_vials):
        if bottle_tpl is not None and (not vial_pool or rng.random() < 0.45):
            items.append((0, _stamp_bottle_label(bottle_tpl, rng.choice(adv_nums))))
        elif vial_pool:
            items.append((0, rng.choice(vial_pool)))
    for _ in range(n_oods):
        sp = rng.choice(ood_pool)
        if rng.random() < ood_label_prob:
            sp = _apply_adversarial_label(sp, rng.choice(adv_nums), rng)
        items.append((1, sp))

    spacing_x = 0.45 if rng.random() < 0.20 else 0.65
    placements = []
    occupied: list[tuple[int, int, int, int]] = []
    for cls, raw_sp in items:
        for _ in range(18):
            yc_floor = rng.uniform(0.45, 0.94)
            target_h = int(75 + (yc_floor - 0.42) * 320 * rng.uniform(0.82, 1.18))
            sp = _augment_sprite(raw_sp, max(55, min(280, target_h)), rng)
            sh, sw = sp.shape[:2]
            if cls == 1:
                max_w, max_h = int(img_w * 0.34), int(img_h * 0.56)
                if sw > max_w or sh > max_h:
                    sc = min(max_w / float(sw), max_h / float(sh)) * rng.uniform(0.82, 1.0)
                    sp = cv2.resize(sp, (max(12, int(sw * sc)), max(16, int(sh * sc))), interpolation=cv2.INTER_AREA)
                    sh, sw = sp.shape[:2]
            elif sw > int(img_w * 0.45):
                sc = (img_w * rng.uniform(0.18, 0.34)) / float(sw)
                sp = cv2.resize(sp, (max(12, int(sw * sc)), max(16, int(sh * sc))), interpolation=cv2.INTER_AREA)
                sh, sw = sp.shape[:2]
            px = rng.randint(8, max(8, img_w - sw - 8))
            py = max(6, int(yc_floor * img_h) - sh)
            box = (px, py, px + sw, py + sh)
            cx, cy = px + sw / 2, py + sh / 2
            if any(
                abs(cx - (ox1 + ox2) / 2) < spacing_x * (sw + (ox2 - ox1)) / 2
                and abs(cy - (oy1 + oy2) / 2) < 0.45 * sh
                for ox1, oy1, ox2, oy2 in occupied
            ):
                continue
            occupied.append(box)
            placements.append((py + sh, cls, sp, px, py))
            break
    placements.sort(key=lambda t: t[0])

    # Enforce visibility >= 45% back-to-front so foreground OODs/vials never bury an earlier object
    id_map = np.full((img_h, img_w), -1, np.int32)
    orig_px: dict[int, int] = {}
    visible_placements = []
    for idx_obj, (bot, cls, sp, px, py) in enumerate(placements):
        sh, sw = sp.shape[:2]
        x1, y1 = max(0, px), max(0, py)
        x2, y2 = min(img_w, px + sw), min(img_h, py + sh)
        if x2 <= x1 or y2 <= y1:
            continue
        fg_mask = sp[y1 - py : y2 - py, x1 - px : x2 - px, 3] > 60
        area = int(fg_mask.sum())
        if area < 40:
            continue
        next_map = id_map.copy()
        next_map[y1:y2, x1:x2][fg_mask] = idx_obj
        if any(
            int((next_map == prev_id).sum()) / float(prev_area) < 0.45
            for prev_id, prev_area in orig_px.items()
        ):
            continue
        id_map = next_map
        orig_px[idx_obj] = area
        visible_placements.append((bot, cls, sp, px, py))

    lbl_lines: list[str] = []
    counts = {0: 0, 1: 0}
    for _, cls, sp, px, py in visible_placements:
        res = _paste_rgba(canvas, sp, px, py, rng)
        if res is None:
            continue
        bx1, by1, bx2, by2 = res
        yb = _bbox_to_yolo([bx1, by1, bx2 - bx1, by2 - by1], img_w, img_h)
        if yb is None:
            continue
        lbl_lines.append(f"{cls} {yb[0]:.6f} {yb[1]:.6f} {yb[2]:.6f} {yb[3]:.6f}")
        counts[cls] += 1

    blur_p = rng.random()
    if blur_p < 0.12:
        k = np.zeros((5, 5), np.float32)
        if rng.random() < 0.5:
            k[2, :] = 1.0 / 5.0
        else:
            k[:, 2] = 1.0 / 5.0
        canvas = cv2.filter2D(canvas, -1, k)
    elif blur_p < 0.32:
        canvas = cv2.GaussianBlur(canvas, (3, 3), 0)
    return canvas, lbl_lines, counts


def _split_train_val_entries(entries: list[dict], target_val: int = 10) -> tuple[list[dict], list[dict]]:
    """Deterministically carve out `target_val` diverse entries (from categories with >= 2 sprites)."""
    by_cat: dict[str, list[dict]] = {}
    for it in entries:
        by_cat.setdefault(it["category"], []).append(it)
    val_entries: list[dict] = []
    val_sprites: set[str] = set()
    for cat in sorted(by_cat):
        if len(val_entries) >= target_val:
            break
        if len(by_cat[cat]) >= 2:
            pick = by_cat[cat][-1]
            val_entries.append(pick)
            val_sprites.add(pick["sprite"])
    train_entries = [it for it in entries if it["sprite"] not in val_sprites]
    return train_entries, val_entries


def build_vial_ood_dataset(
    coco_dir: Path,
    ood_manifest: Path,
    bottle_src_path: Path,
    out_dir: Path,
    synth_count: int = 1000,
    val_synth_count: int = 117,
    real_oversample: int = 8,
    hard_ood_count: int = 40,
    seed: int = 42,
    img_w: int = 640,
    img_h: int = 480,
) -> dict:
    rng = random.Random(seed)

    shutil.rmtree(out_dir, ignore_errors=True)
    for sub in (
        "images/train", "images/val", "images/real_val", "images/test", "images/test_hard_ood",
        "labels/train", "labels/val", "labels/real_val", "labels/test", "labels/test_hard_ood",
        "preview",
    ):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    real_counts = {}
    saved_train, cnt_train = _export_coco_split(coco_dir, "train", "train", out_dir)
    real_counts["train"] = {"images": len(saved_train), "anns": cnt_train}

    # Oversample real train photos so real frames represent ~8% of every epoch
    if real_oversample > 1:
        for img_p in saved_train:
            lbl_p = out_dir / "labels" / "train" / f"{img_p.stem}.txt"
            lbl_txt = lbl_p.read_text(encoding="utf-8") if lbl_p.exists() else ""
            for k in range(1, real_oversample):
                os_stem = f"real_os{k}_{img_p.stem[5:]}" if img_p.stem.startswith("real_") else f"os{k}_{img_p.stem}"
                shutil.copy2(img_p, out_dir / "images" / "train" / f"{os_stem}{img_p.suffix}")
                (out_dir / "labels" / "train" / f"{os_stem}.txt").write_text(lbl_txt, encoding="utf-8")

    saved_val, cnt_val = _export_coco_split(coco_dir, "valid", "real_val", out_dir)
    real_counts["val"] = {"images": len(saved_val), "anns": cnt_val}
    for img_p in saved_val:
        lbl_p = out_dir / "labels" / "real_val" / f"{img_p.stem}.txt"
        shutil.copy2(img_p, out_dir / "images" / "val" / img_p.name)
        if lbl_p.exists():
            shutil.copy2(lbl_p, out_dir / "labels" / "val" / lbl_p.name)

    saved_test, cnt_test = _export_coco_split(coco_dir, "test", "test", out_dir)
    real_counts["test"] = {"images": len(saved_test), "anns": cnt_test}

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
    if val_synth_count > 0:
        train_entries, val_entries = _split_train_val_entries(man["train"], target_val=10)
    else:
        train_entries, val_entries = man["train"], []

    web_train_oods = _load_web(train_entries)
    web_val_oods = _load_web(val_entries) if val_entries else []
    web_test_oods = _load_web(man["test_unseen"])
    if not web_train_oods or not web_test_oods or (val_synth_count > 0 and not web_val_oods):
        raise RuntimeError("Missing internet OOD sprites; run tools/fetch_ood_dataset.py first")

    # Mix ~40% Roboflow OODs with ~60% diverse internet OOD sprites
    train_ood_pool = coco_ood_sprites * max(1, int(round(0.66 * len(web_train_oods) / len(coco_ood_sprites)))) + web_train_oods
    bottle_tpl = _load_bottle_source_template(bottle_src_path)

    synth_anns = {0: 0, 1: 0}
    for idx in range(synth_count):
        p = rng.random()
        if p < 0.42:
            nv, no = rng.randint(1, 3), rng.randint(1, 3)
        elif p < 0.65:
            nv, no = 0, rng.randint(1, 4)
        elif p < 0.85:
            nv, no = rng.randint(1, 3), 0
        else:
            nv, no = 0, 0

        canvas, lbl_lines, cnt = _compose_scene(
            vial_sprites, train_ood_pool, bottle_tpl, rng, nv, no,
            ood_label_prob=0.50, img_w=img_w, img_h=img_h,
        )
        synth_anns[0] += cnt[0]
        synth_anns[1] += cnt[1]
        stem = f"cam_{idx:04d}"
        cv2.imwrite(str(out_dir / "images" / "train" / f"{stem}.jpg"), canvas, [cv2.IMWRITE_JPEG_QUALITY, rng.randint(75, 95)])
        (out_dir / "labels" / "train" / f"{stem}.txt").write_text("\n".join(lbl_lines) + ("\n" if lbl_lines else ""), encoding="utf-8")
        if idx < 10:
            _draw_preview(canvas, lbl_lines, out_dir / "preview" / f"{stem}.jpg")

    # Disjoint validation scenes (zero cutout leakage from train, zero overlap with test_hard_ood)
    val_synth_anns = {0: 0, 1: 0}
    for idx in range(val_synth_count):
        p = rng.random()
        if p < 0.42:
            nv, no = rng.randint(1, 2), rng.randint(1, 2)
        elif p < 0.65:
            nv, no = 0, rng.randint(1, 3)
        elif p < 0.85:
            nv, no = rng.randint(1, 2), 0
        else:
            nv, no = 0, 0

        canvas, lbl_lines, cnt = _compose_scene(
            [], web_val_oods, bottle_tpl, rng, nv, no,
            ood_label_prob=0.50, img_w=img_w, img_h=img_h,
        )
        val_synth_anns[0] += cnt[0]
        val_synth_anns[1] += cnt[1]
        stem = f"val_cam_{idx:04d}"
        cv2.imwrite(str(out_dir / "images" / "val" / f"{stem}.jpg"), canvas, [cv2.IMWRITE_JPEG_QUALITY, 90])
        (out_dir / "labels" / "val" / f"{stem}.txt").write_text("\n".join(lbl_lines) + ("\n" if lbl_lines else ""), encoding="utf-8")

    # Held-out Hard-OOD benchmark using ONLY unseen `test_unseen` internet OOD sprites
    hard_anns = {0: 0, 1: 0}
    for idx in range(hard_ood_count):
        nv = 1 if idx % 3 == 0 else 0
        no = rng.randint(1, 3)
        lprob = 1.0 if idx % 2 == 1 else 0.0
        canvas, lbl_lines, cnt = _compose_scene(
            vial_sprites, web_test_oods, bottle_tpl, rng, nv, no,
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
        "real_train_oversample": real_oversample,
        "train_total_images": len(saved_train) * max(1, real_oversample) + synth_count,
        "val_total_images": len(saved_val) + val_synth_count,
        "synth_train_frames": synth_count,
        "synth_train_anns": synth_anns,
        "synth_val_frames": val_synth_count,
        "synth_val_anns": val_synth_anns,
        "web_train_oods": len(web_train_oods),
        "web_val_oods": len(web_val_oods),
        "web_test_unseen_oods": len(web_test_oods),
        "hard_ood_test_frames": hard_ood_count,
        "hard_ood_test_anns": hard_anns,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--coco", type=Path, default=DEFAULT_COCO)
    ap.add_argument("--ood-manifest", type=Path, default=DEFAULT_OOD_MANIFEST)
    ap.add_argument("--bottle-source", type=Path, default=DEFAULT_BOTTLE_SRC)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--synth", type=int, default=1000)
    ap.add_argument("--val-synth", type=int, default=117)
    ap.add_argument("--real-oversample", type=int, default=8)
    ap.add_argument("--hard-ood", type=int, default=40)
    ap.add_argument("--seed", type=int, default=42)
    a = ap.parse_args()

    res = build_vial_ood_dataset(
        a.coco, a.ood_manifest, a.bottle_source, a.out,
        synth_count=a.synth, val_synth_count=a.val_synth,
        real_oversample=a.real_oversample, hard_ood_count=a.hard_ood, seed=a.seed,
    )
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()


