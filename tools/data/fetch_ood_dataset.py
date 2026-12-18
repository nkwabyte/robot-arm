#!/usr/bin/env python3
"""Fetch diverse open-license OOD object images from Wikimedia Commons and extract RGBA sprites.

Downloads everyday tabletop / lab distractor categories (lip balm, glue sticks, AA batteries,
markers, highlighters, pill/medicine bottles, plastic bottles, soda cans, spray bottles,
inhalers, mugs, syringes, deodorants, hand sanitizers) so YOLO learns to classify non-vial
objects as `ood` even when a numbered white label is attached.

Usage:
    uv run --no-sync python tools/fetch_ood_dataset.py --per-cat 10
"""
from __future__ import annotations

import argparse
import hashlib
import json
import random
import re
import time
from pathlib import Path

import cv2
import numpy as np
import requests

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = ROOT / "data" / "ood_web"
USER_AGENT = "RobotArmOODDatasetBuilder/1.0 (https://github.com/nkwabyte/robot-arm)"

CATEGORIES: list[tuple[str, str]] = [
    ("lip_balm", "Category:Lip balm"),
    ("glue_stick", "Category:Glue sticks"),
    ("battery", "Category:AA batteries"),
    ("marker", "Category:Marker pens"),
    ("highlighter", "Category:Highlighters"),
    ("medicine_bottle", "Category:Medicine bottles"),
    ("plastic_bottle", "Category:Plastic bottles"),
    ("beverage_can", "Category:Beverage cans"),
    ("spray_bottle", "Category:Spray bottles"),
    ("inhaler", "Category:Inhalers"),
    ("mug", "Category:Coffee mugs"),
    ("syringe", "Category:Syringes"),
    ("deodorant", "Category:Deodorants"),
    ("hand_sanitizer", "Category:Hand sanitizers"),
]


def _commons_list_files(session: requests.Session, category: str, limit: int) -> list[str]:
    r = session.get(
        "https://commons.wikimedia.org/w/api.php",
        params={
            "action": "query",
            "list": "categorymembers",
            "cmtitle": category,
            "cmtype": "file",
            "cmlimit": max(limit * 2, 20),
            "format": "json",
        },
        timeout=15,
    )
    r.raise_for_status()
    members = r.json().get("query", {}).get("categorymembers", [])
    return [
        m["title"]
        for m in members
        if m.get("title", "").lower().endswith((".jpg", ".jpeg", ".png"))
    ][: limit * 2]


def _commons_thumb_urls(session: requests.Session, titles: list[str], width: int = 640) -> list[dict]:
    if not titles:
        return []
    r = session.get(
        "https://commons.wikimedia.org/w/api.php",
        params={
            "action": "query",
            "titles": "|".join(titles[:25]),
            "prop": "imageinfo",
            "iiprop": "url|mime|size",
            "iiurlwidth": width,
            "format": "json",
        },
        timeout=15,
    )
    r.raise_for_status()
    pages = r.json().get("query", {}).get("pages", {})
    out = []
    for p in pages.values():
        infos = p.get("imageinfo") or []
        if not infos:
            continue
        info = infos[0]
        url = info.get("thumburl") or info.get("url")
        if url and info.get("mime") in ("image/jpeg", "image/png"):
            out.append({"title": p.get("title", ""), "url": url, "mime": info["mime"]})
    return out


def _extract_foreground_rgba(img_path: Path) -> np.ndarray | None:
    """Extract an isolated RGBA object sprite (alpha channel 0..255) or return None."""
    raw = cv2.imread(str(img_path), cv2.IMREAD_UNCHANGED)
    if raw is None or raw.ndim < 3:
        return None
    H, W = raw.shape[:2]
    if min(H, W) < 64:
        return None
    # Downscale oversized images before GrabCut for speed
    if max(H, W) > 640:
        sc = 640.0 / float(max(H, W))
        raw = cv2.resize(raw, (int(round(W * sc)), int(round(H * sc))), interpolation=cv2.INTER_AREA)
        H, W = raw.shape[:2]

    # Case 1: PNG with meaningful transparency already present
    if raw.shape[2] == 4:
        alpha = raw[:, :, 3]
        fg_frac = float((alpha > 30).mean())
        if 0.04 <= fg_frac <= 0.88:
            ys, xs = np.nonzero(alpha > 30)
            if len(xs) > 0 and (xs.max() - xs.min()) >= 32 and (ys.max() - ys.min()) >= 32:
                return raw[ys.min() : ys.max() + 1, xs.min() : xs.max() + 1]

    bgr = raw[:, :, :3].copy()

    # Case 2: Clean studio / near-uniform border background -> border-distance mask
    border = np.vstack([bgr[0, :], bgr[-1, :], bgr[:, 0], bgr[:, -1]]).astype(np.float32)
    border_std = float(np.mean(np.std(border, axis=0)))
    if border_std < 28.0:
        bg_col = np.median(border, axis=0)
        dist = np.linalg.norm(bgr.astype(np.float32) - bg_col[None, None, :], axis=2)
        fg = (dist > 26.0).astype(np.uint8) * 255
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    else:
        # Case 3: Textured background -> centered GrabCut rectangle
        mask = np.full((H, W), cv2.GC_PR_BGD, np.uint8)
        mx, my = max(4, int(W * 0.08)), max(4, int(H * 0.08))
        rect = (mx, my, max(16, W - 2 * mx), max(16, H - 2 * my))
        bgd_model = np.zeros((1, 65), np.float64)
        fgd_model = np.zeros((1, 65), np.float64)
        try:
            cv2.grabCut(bgr, mask, rect, bgd_model, fgd_model, 3, cv2.GC_INIT_WITH_RECT)
        except cv2.error:
            return None
        fg = np.where((mask == cv2.GC_FGD) | (mask == cv2.GC_PR_FGD), 255, 0).astype(np.uint8)

    # Keep largest connected foreground region and reject noisy/full-frame masks
    n, lab, st, _ = cv2.connectedComponentsWithStats(fg, 8)
    if n <= 1:
        return None
    best_i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    x, y, bw, bh, area = [int(v) for v in st[best_i]]
    fg_frac = area / float(H * W)
    if not (0.05 <= fg_frac <= 0.88) or min(bw, bh) < 32:
        return None
    clean = (lab[y : y + bh, x : x + bw] == best_i).astype(np.uint8) * 255
    alpha = cv2.GaussianBlur(clean, (3, 3), 0.7)
    return np.dstack([bgr[y : y + bh, x : x + bw], alpha])


def _render_contact_sheet(sprite_paths: list[Path], out_path: Path, thumb: int = 96, cols: int = 12) -> None:
    if not sprite_paths:
        return
    sample = sprite_paths[: cols * 8]
    rows = max(1, (len(sample) + cols - 1) // cols)
    canvas = np.full((rows * thumb, cols * thumb, 3), 38, np.uint8)
    for idx, p in enumerate(sample):
        rgba = cv2.imread(str(p), cv2.IMREAD_UNCHANGED)
        if rgba is None or rgba.shape[2] != 4:
            continue
        r, c = divmod(idx, cols)
        h, w = rgba.shape[:2]
        sc = (thumb - 12) / float(max(h, w))
        nw, nh = max(4, int(round(w * sc))), max(4, int(round(h * sc)))
        rs = cv2.resize(rgba, (nw, nh), interpolation=cv2.INTER_AREA)
        x0 = c * thumb + (thumb - nw) // 2
        y0 = r * thumb + (thumb - nh) // 2
        a = rs[:, :, 3:4].astype(np.float32) / 255.0
        roi = canvas[y0 : y0 + nh, x0 : x0 + nw].astype(np.float32)
        canvas[y0 : y0 + nh, x0 : x0 + nw] = np.clip(rs[:, :, :3] * a + roi * (1.0 - a), 0, 255).astype(np.uint8)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), canvas)


def fetch_and_build(out_dir: Path, per_cat: int = 10, seed: int = 42, sheet_path: Path | None = None) -> dict:
    raw_dir = out_dir / "raw"
    spr_dir = out_dir / "sprites"
    raw_dir.mkdir(parents=True, exist_ok=True)
    spr_dir.mkdir(parents=True, exist_ok=True)

    session = requests.Session()
    session.headers.update({"User-Agent": USER_AGENT})

    rng = random.Random(seed)
    manifest: dict[str, list[dict]] = {"train": [], "test_unseen": []}
    cat_counts: dict[str, dict[str, int]] = {}
    all_sprite_paths: list[Path] = []

    for slug, cat in CATEGORIES:
        cdir = raw_dir / slug
        cdir.mkdir(parents=True, exist_ok=True)
        titles = _commons_list_files(session, cat, limit=per_cat)
        infos = _commons_thumb_urls(session, titles, width=640)

        saved_sprites: list[dict] = []
        for item in infos:
            if len(saved_sprites) >= per_cat:
                break
            url = item["url"]
            ext = ".png" if item["mime"] == "image/png" else ".jpg"
            hsh = hashlib.sha1(url.encode()).hexdigest()[:10]
            safe_name = re.sub(r"[^a-zA-Z0-9._-]+", "_", item["title"].replace("File:", ""))[:40]
            raw_path = cdir / f"{safe_name}_{hsh}{ext}"

            if not raw_path.exists():
                try:
                    resp = session.get(url, timeout=20)
                    if resp.status_code == 429:
                        time.sleep(1.5)
                        resp = session.get(url, timeout=20)
                    if resp.status_code != 200 or len(resp.content) < 2000:
                        continue
                    raw_path.write_bytes(resp.content)
                    time.sleep(0.08)
                except requests.RequestException:
                    continue

            rgba = _extract_foreground_rgba(raw_path)
            if rgba is None:
                continue

            sp_rel = Path("sprites") / f"{slug}_{hsh}.png"
            sp_path = out_dir / sp_rel
            cv2.imwrite(str(sp_path), rgba)
            all_sprite_paths.append(sp_path)
            saved_sprites.append({"category": slug, "sprite": str(sp_rel), "source": str(raw_path.relative_to(out_dir))})

        rng.shuffle(saved_sprites)
        n_test = max(1, int(round(0.2 * len(saved_sprites)))) if len(saved_sprites) >= 4 else 0
        manifest["test_unseen"].extend(saved_sprites[:n_test])
        manifest["train"].extend(saved_sprites[n_test:])
        cat_counts[slug] = {"train": len(saved_sprites) - n_test, "test_unseen": n_test}
        print(f"  {slug:16s} -> {len(saved_sprites):2d} sprites (train={len(saved_sprites)-n_test}, test_unseen={n_test})")

    summary = {
        "train_sprites": len(manifest["train"]),
        "test_unseen_sprites": len(manifest["test_unseen"]),
        "categories": cat_counts,
        **manifest,
    }
    (out_dir / "manifest.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    if sheet_path is None:
        sheet_path = out_dir / "ood_contact_sheet.jpg"
    _render_contact_sheet(all_sprite_paths, sheet_path)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--per-cat", type=int, default=10)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--sheet", type=Path, default=None)
    a = ap.parse_args()

    res = fetch_and_build(a.out, per_cat=a.per_cat, seed=a.seed, sheet_path=a.sheet)
    print(f"Total OOD sprites: train={res['train_sprites']}, test_unseen={res['test_unseen_sprites']}")


if __name__ == "__main__":
    main()
