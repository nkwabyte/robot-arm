#!/usr/bin/env python3
"""Extract all 123 numbered drop nodes and cylinder geometry from data/assets/workbench-format.png.

Generates data/workbench_map.json for live blueprint homography overlay (Phase 4) and
validates the workbench ID whitelist (1-11 pink, 21-31 blue, 105/109/206/208 red, 100-714 grid).

  python tools/extract_workbench_map.py
  python tools/extract_workbench_map.py --grid-pitch-cm 10.0 --preview /tmp/workbench_check.jpg
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_IMAGE = ROOT / "data" / "assets" / "workbench-format.png"
DEFAULT_OUT = ROOT / "data" / "workbench_map.json"


def _blobs(mask: np.ndarray, min_area: int = 40, max_area: int = 1500) -> list[tuple[float, float, int]]:
    """Return (cx, cy, area) centroids for connected components inside [min_area, max_area]."""
    n, _, st, cen = cv2.connectedComponentsWithStats(mask.astype(np.uint8) * 255, 8)
    out = []
    for i in range(1, n):
        area = int(st[i, cv2.CC_STAT_AREA])
        if min_area <= area <= max_area:
            out.append((float(cen[i][0]), float(cen[i][1]), area))
    return out


def _cluster_1d(vals: list[float], tol: float = 15.0) -> list[float]:
    groups: list[list[float]] = []
    for v in sorted(vals):
        if not groups or abs(v - groups[-1][-1]) > tol:
            groups.append([v])
        else:
            groups[-1].append(v)
    return [float(sum(g) / len(g)) for g in groups]


def _fit_circle(pts: list[tuple[float, float]]) -> tuple[float, float, float]:
    """Least-squares circle fit: returns (cx, cy, radius)."""
    arr = np.asarray(pts, dtype=np.float64)
    x, y = arr[:, 0], arr[:, 1]
    A = np.column_stack([x, y, np.ones_like(x)])
    b = x * x + y * y
    c, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy = float(c[0] / 2.0), float(c[1] / 2.0)
    r = float(np.sqrt(max(0.0, c[2] + cx * cx + cy * cy)))
    return cx, cy, r


def extract_map(image_path: Path, grid_pitch_cm: float = 10.0) -> dict:
    """Parse workbench-format.png and return a structured canonical map dict."""
    img = cv2.imread(str(image_path))
    if img is None:
        raise FileNotFoundError(f"Could not read blueprint image: {image_path}")
    H, W = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    pink = sorted(_blobs((hsv[:, :, 0] >= 135) & (hsv[:, :, 0] <= 165) & (hsv[:, :, 1] >= 120), 200), key=lambda p: p[0])
    blue = sorted(_blobs((hsv[:, :, 0] >= 95) & (hsv[:, :, 0] <= 115) & (hsv[:, :, 1] >= 100), 40), key=lambda p: p[0])
    red = sorted(_blobs(((hsv[:, :, 0] <= 10) | (hsv[:, :, 0] >= 170)) & (hsv[:, :, 1] >= 120), 50), key=lambda p: p[0])
    green = _blobs((hsv[:, :, 0] >= 35) & (hsv[:, :, 0] <= 65) & (hsv[:, :, 1] >= 100), 50)

    gray_mask = (hsv[:, :, 1] < 25) & (hsv[:, :, 2] >= 90) & (hsv[:, :, 2] <= 175)
    gray_clean = cv2.morphologyEx(
        gray_mask.astype(np.uint8) * 255,
        cv2.MORPH_OPEN,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)),
    )
    grey = _blobs(gray_clean > 0, 50, 500)

    counts = {"pink": len(pink), "blue": len(blue), "red": len(red), "green": len(green), "grey": len(grey)}
    expected = {"pink": 11, "blue": 11, "red": 4, "green": 74, "grey": 23}
    if counts != expected:
        raise ValueError(f"Unexpected marker counts {counts}; expected {expected}")

    all_grid = green + grey
    col_xs = _cluster_1d([p[0] for p in all_grid])
    row_ys = _cluster_1d([p[1] for p in all_grid])
    if len(col_xs) != 15 or len(row_ys) != 7:
        raise ValueError(f"Expected 15x7 grid, found {len(col_xs)}x{len(row_ys)}")

    dx_px = float(np.median(np.diff(col_xs)))
    dy_px = float(np.median(np.diff(row_ys)))
    origin_x = col_xs[7]
    origin_y = row_ys[0] - dy_px

    cyl_cx, cyl_cy, cyl_r = _fit_circle([(x, y) for x, y, _ in pink])

    def to_metric(u: float, v: float) -> tuple[float, float, float, float]:
        gx = (u - origin_x) / dx_px
        gy = (v - origin_y) / dy_px
        return round(gx, 4), round(gy, 4), round(gx * grid_pitch_cm, 2), round(gy * grid_pitch_cm, 2)

    nodes: dict[int, dict] = {}

    for idx, (x, y, _) in enumerate(pink, start=1):
        gx, gy, x_cm, y_cm = to_metric(x, y)
        nodes[idx] = {"id": idx, "group": "pink", "kind": "inner_arc", "u": round(x, 1), "v": round(y, 1),
                      "gx": gx, "gy": gy, "x_cm": x_cm, "y_cm": y_cm}

    for idx, (x, y, _) in enumerate(blue, start=21):
        gx, gy, x_cm, y_cm = to_metric(x, y)
        nodes[idx] = {"id": idx, "group": "blue", "kind": "outer_arc", "u": round(x, 1), "v": round(y, 1),
                      "gx": gx, "gy": gy, "x_cm": x_cm, "y_cm": y_cm}

    def grid_rc(x: float, y: float) -> tuple[int, int]:
        row = min(range(len(row_ys)), key=lambda i: abs(row_ys[i] - y)) + 1
        col = 14 - min(range(len(col_xs)), key=lambda i: abs(col_xs[i] - x))
        return row, col

    for grp, pts in (("red", red), ("green", green), ("grey", grey)):
        for x, y, _ in pts:
            row, col = grid_rc(x, y)
            nid = row * 100 + col
            gx, gy, x_cm, y_cm = to_metric(x, y)
            nodes[nid] = {"id": nid, "group": grp, "kind": "grid", "row": row, "col": col,
                          "u": round(x, 1), "v": round(y, 1), "gx": gx, "gy": gy, "x_cm": x_cm, "y_cm": y_cm}

    all_grid_ids = [r * 100 + c for r in range(1, 8) for c in range(0, 15)]
    missing_grid = sorted(nid for nid in all_grid_ids if nid not in nodes)
    if missing_grid != [106, 107, 108, 207]:
        raise ValueError(f"Unexpected missing grid IDs {missing_grid}; expected [106, 107, 108, 207]")
    if len(nodes) != 123:
        raise ValueError(f"Expected 123 unique nodes, got {len(nodes)}")

    ordered_nodes = [nodes[k] for k in sorted(nodes)]
    return {
        "source": str(image_path.relative_to(ROOT)) if image_path.is_relative_to(ROOT) else str(image_path),
        "image_size": {"width": W, "height": H},
        "grid_pitch_cm": float(grid_pitch_cm),
        "grid": {
            "rows": 7,
            "cols": 15,
            "col_xs_px": [round(x, 1) for x in col_xs],
            "row_ys_px": [round(y, 1) for y in row_ys],
            "dx_px": round(dx_px, 2),
            "dy_px": round(dy_px, 2),
            "origin_px": [round(origin_x, 1), round(origin_y, 1)],
            "missing_ids": missing_grid,
        },
        "cylinder": {
            "center_px": [round(cyl_cx, 1), round(cyl_cy, 1)],
            "radius_px": round(cyl_r, 1),
            "radius_cm": round(cyl_r / ((dx_px + dy_px) / 2.0) * grid_pitch_cm, 2),
        },
        "counts": counts,
        "total_nodes": len(ordered_nodes),
        "valid_ids": [n["id"] for n in ordered_nodes],
        "nodes": ordered_nodes,
    }


def render_preview(image_path: Path, wb_map: dict, out_path: Path) -> None:
    img = cv2.imread(str(image_path))
    colors = {"pink": (255, 0, 255), "blue": (255, 200, 0), "red": (0, 0, 255),
              "green": (0, 220, 0), "grey": (180, 180, 180)}
    cx, cy = [int(round(v)) for v in wb_map["cylinder"]["center_px"]]
    r = int(round(wb_map["cylinder"]["radius_px"]))
    cv2.circle(img, (cx, cy), r, (0, 255, 255), 2)
    for n in wb_map["nodes"]:
        u, v = int(round(n["u"])), int(round(n["v"]))
        c = colors[n["group"]]
        cv2.circle(img, (u, v), 8, c, 2)
        cv2.putText(img, str(n["id"]), (u + 6, v - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (20, 20, 20), 1, cv2.LINE_AA)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), img)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--image", type=Path, default=DEFAULT_IMAGE)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--grid-pitch-cm", type=float, default=10.0)
    ap.add_argument("--preview", type=Path, help="optional path to save verification overlay")
    args = ap.parse_args()

    wb_map = extract_map(args.image, grid_pitch_cm=args.grid_pitch_cm)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(wb_map, indent=2) + "\n", encoding="utf-8")
    print(f"Saved {args.out}: {wb_map['total_nodes']} nodes {wb_map['counts']}, "
          f"cylinder center={wb_map['cylinder']['center_px']} r={wb_map['cylinder']['radius_px']}px "
          f"({wb_map['cylinder']['radius_cm']}cm)")
    if args.preview:
        render_preview(args.image, wb_map, args.preview)
        print(f"Saved preview -> {args.preview}")


if __name__ == "__main__":
    main()
