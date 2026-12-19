"""Live workbench blueprint registration and pre-drop overlay (`data/assets/workbench-format.png`).

Registers the canonical 123-node workbench map (`data/workbench_map.json`) onto live camera frames
via fast HSV sticker detection + RANSAC planar homography (`H_map_to_cam`), projects drop coordinates
(even for unstickered grey etched nodes or glared spots), and draws a crisp blueprint overlay onto
the video stream before `DROP`.
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np


class WorkbenchOverlay:
    """Projects `workbench-format.png` geometry onto live camera frames via `H_map_to_cam`."""

    def __init__(self, map_path: str | Path, max_reproj_px: float = 4.0):
        self.map_path = Path(map_path)
        self.data = json.loads(self.map_path.read_text(encoding="utf-8"))
        self.max_reproj_px = float(max_reproj_px)
        self.nodes: dict[int, dict] = {int(n["id"]): n for n in self.data["nodes"]}
        self.valid_ids: set[int] = set(self.nodes.keys())
        self.H: np.ndarray | None = None
        self.reproj_rmse: float | None = None
        self.inliers: int = 0
        self.locked: bool = False
        self._grid_segments = self._build_grid_segments()

    def _build_grid_segments(self) -> list[tuple[tuple[float, float], tuple[float, float]]]:
        """Precompute grid lines & radial cylinder rays in blueprint `(u, v)` coordinates."""
        segs: list[tuple[tuple[float, float], tuple[float, float]]] = []
        col_xs = self.data["grid"]["col_xs_px"]
        row_ys = self.data["grid"]["row_ys_px"]
        for y in row_ys:
            segs.append(((col_xs[0], y), (col_xs[-1], y)))
        for x in col_xs:
            segs.append(((x, row_ys[0]), (x, row_ys[-1])))
        # Connect pink inner-arc (1..11) to blue outer-arc (21..31) rays
        for i in range(1, 12):
            p, b = self.nodes.get(i), self.nodes.get(20 + i)
            if p and b:
                segs.append(((p["u"], p["v"]), (b["u"], b["v"])))
        return segs

    # ------------------------------------------------------------------ sticker detection
    @staticmethod
    def _extract_blobs(mask: np.ndarray, min_area: int, max_area: int,
                       min_circ: float = 0.42) -> list[tuple[float, float, int]]:
        m = cv2.morphologyEx(mask.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in cnts:
            area = float(cv2.contourArea(c))
            if not (min_area <= area <= max_area):
                continue
            perim = float(cv2.arcLength(c, True))
            circ = (4.0 * math.pi * area / (perim * perim)) if perim > 1e-3 else 0.0
            if circ < min_circ:
                continue
            mom = cv2.moments(c)
            if mom["m00"] <= 1e-3:
                continue
            out.append((float(mom["m10"] / mom["m00"]), float(mom["m01"] / mom["m00"]), int(area)))
        return out

    def detect_stickers(self, frame: np.ndarray) -> dict[str, list[tuple[float, float, int]]]:
        """Detect colored workbench stickers in < 5 ms."""
        H_img, W_img = frame.shape[:2]
        scale = (H_img * W_img) / float(550 * 970)
        min_small = max(18, int(35 * scale))
        max_big = max(400, int(1800 * scale))

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

        # Pink inner-arc stickers (1..11) and red collar dots (105, 109, 206, 208) share reddish hue;
        # separate cleanly by area (pink inner stickers are ~3x larger than red collar dots).
        warm_mask = ((h >= 152) | (h <= 7)) & (s >= 85) & (v >= 95)
        warm_blobs = self._extract_blobs(warm_mask, min_small, max_big, min_circ=0.40)
        pink_thresh = max(180, int(230 * scale))
        pink = sorted([b for b in warm_blobs if b[2] >= pink_thresh], key=lambda p: p[0])
        red = sorted([b for b in warm_blobs if b[2] < pink_thresh], key=lambda p: p[0])

        blue_mask = (h >= 88) & (h <= 118) & (s >= 75) & (v >= 115)
        blue = sorted(self._extract_blobs(blue_mask, min_small, int(650 * scale), min_circ=0.40), key=lambda p: p[0])

        green_mask = (h >= 30) & (h <= 62) & (s >= 100) & (v >= 100)
        green = self._extract_blobs(green_mask, min_small, int(750 * scale), min_circ=0.40)

        return {"pink": pink, "red": red, "blue": blue, "green": green}

    # ------------------------------------------------------------------ homography solver
    def _eval_homography(self, H_mat: np.ndarray, stickers: dict[str, list[tuple[float, float, int]]],
                         max_dist_px: float = 16.0) -> tuple[list[tuple[int, tuple[float, float]]], float]:
        """Project all colored blueprint nodes via H_mat and match nearest same-color stickers."""
        matched: list[tuple[int, tuple[float, float]]] = []
        used: set[tuple[str, int]] = set()
        errs: list[float] = []
        for grp in ("pink", "blue", "red", "green"):
            obs = stickers.get(grp, [])
            if not obs:
                continue
            grp_nodes = [n for n in self.nodes.values() if n["group"] == grp]
            pts = np.float32([[[n["u"], n["v"]] for n in grp_nodes]])
            proj = cv2.perspectiveTransform(pts, H_mat)[0]
            for node, (px, py) in zip(grp_nodes, proj):
                best_i, best_d = None, max_dist_px
                for oi, (ox, oy, _) in enumerate(obs):
                    if (grp, oi) in used:
                        continue
                    d = math.hypot(ox - px, oy - py)
                    if d < best_d:
                        best_d = d
                        best_i = oi
                if best_i is not None:
                    used.add((grp, best_i))
                    matched.append((node["id"], (obs[best_i][0], obs[best_i][1])))
                    errs.append(best_d)
        rmse = float(np.sqrt(np.mean(np.square(errs)))) if errs else 999.0
        return matched, rmse

    def fit_from_anchors(self, anchor_pairs: list[tuple[int, tuple[float, float]]]) -> bool:
        """Fit `H_map_to_cam` directly from [(node_id, (cam_x, cam_y)), ...] (>= 4 pairs)."""
        valid = [(nid, pt) for nid, pt in anchor_pairs if int(nid) in self.nodes]
        if len(valid) < 4:
            return False
        src = np.float32([[self.nodes[int(nid)]["u"], self.nodes[int(nid)]["v"]] for nid, _ in valid])
        dst = np.float32([[pt[0], pt[1]] for _, pt in valid])
        H_mat, mask = cv2.findHomography(src, dst, cv2.RANSAC, 4.5)
        if H_mat is None:
            return False
        proj = cv2.perspectiveTransform(src[None, :, :], H_mat)[0]
        errs = np.linalg.norm(proj - dst, axis=1)
        if mask is not None and mask.ravel().any():
            errs = errs[mask.ravel() > 0]
        self.H = H_mat
        self.reproj_rmse = round(float(np.sqrt(np.mean(errs ** 2))), 2)
        self.inliers = int(mask.sum()) if mask is not None else len(valid)
        self.locked = self.inliers >= 4 and self.reproj_rmse <= self.max_reproj_px * 1.5
        return True

    def auto_lock(self, frame: np.ndarray) -> bool:
        """Automatically register `workbench-format.png` onto `frame` using visible stickers."""
        stickers = self.detect_stickers(frame)
        pinks = stickers["pink"]
        blues = stickers["blue"]
        if len(pinks) < 4:
            return False

        best_H = None
        best_score = -1.0
        best_matched: list[tuple[int, tuple[float, float]]] = []
        best_rmse = 999.0

        # Build candidate pairings from left-to-right pink arc slices + radially adjacent blue dots
        k = len(pinks)
        win = min(k, 11)
        pink_slices = [pinks[s:s + win] for s in range(0, k - win + 1)]
        for p_slice in pink_slices:
            max_start = 12 - win
            for start_id in range(1, max_start + 1):
                src_pts, dst_pts = [], []
                for idx, (px, py, _) in enumerate(p_slice):
                    nid = start_id + idx
                    pn = self.nodes[nid]
                    src_pts.append([pn["u"], pn["v"]])
                    dst_pts.append([px, py])
                    # Pair nearest blue outer-arc sticker below/near this pink sticker
                    if blues:
                        bn = self.nodes[20 + nid]
                        near_b = min(blues, key=lambda b: math.hypot(b[0] - px, b[1] - (py + 28)))
                        if near_b[1] > py - 5 and math.hypot(near_b[0] - px, near_b[1] - py) < 120:
                            src_pts.append([bn["u"], bn["v"]])
                            dst_pts.append([near_b[0], near_b[1]])
                if len(src_pts) < 4:
                    continue
                H_cand, _ = cv2.findHomography(np.float32(src_pts), np.float32(dst_pts), cv2.RANSAC, 6.0)
                if H_cand is None:
                    continue
                matched, rmse = self._eval_homography(H_cand, stickers, max_dist_px=18.0)
                score = len(matched) - 0.5 * rmse
                if len(matched) >= 6 and score > best_score:
                    best_score = score
                    best_H = H_cand
                    best_matched = matched
                    best_rmse = rmse

        if best_H is None:
            return False

        # Two refinement passes over all color-matched inlier stickers
        H_cur = best_H
        for dist_tol in (16.0, 10.0):
            matched, rmse = self._eval_homography(H_cur, stickers, max_dist_px=dist_tol)
            if len(matched) < 6:
                break
            src = np.float32([[self.nodes[nid]["u"], self.nodes[nid]["v"]] for nid, _ in matched])
            dst = np.float32([[pt[0], pt[1]] for _, pt in matched])
            H_ref, mask = cv2.findHomography(src, dst, cv2.RANSAC, 4.0)
            if H_ref is None:
                break
            H_cur = H_ref
            best_matched = matched
            best_rmse = rmse

        # Final exact error report on matched inliers
        matched_final, rmse_final = self._eval_homography(H_cur, stickers, max_dist_px=10.0)
        self.H = H_cur
        self.inliers = len(matched_final) or len(best_matched)
        self.reproj_rmse = round(rmse_final if matched_final else best_rmse, 2)
        self.locked = self.inliers >= 6 and self.reproj_rmse <= self.max_reproj_px
        return self.locked

    def refine(self, frame: np.ndarray) -> bool:
        """Refine existing homography from the latest frame; falls back to auto_lock if lost."""
        if self.H is None:
            return self.auto_lock(frame)
        stickers = self.detect_stickers(frame)
        matched, _ = self._eval_homography(self.H, stickers, max_dist_px=14.0)
        if len(matched) < 6:
            return self.auto_lock(frame)
        src = np.float32([[self.nodes[nid]["u"], self.nodes[nid]["v"]] for nid, _ in matched])
        dst = np.float32([[pt[0], pt[1]] for _, pt in matched])
        H_ref, _ = cv2.findHomography(src, dst, cv2.RANSAC, 4.0)
        if H_ref is None:
            return False
        matched2, rmse2 = self._eval_homography(H_ref, stickers, max_dist_px=10.0)
        if len(matched2) >= 6 and rmse2 <= self.max_reproj_px * 1.5:
            self.H = H_ref
            self.inliers = len(matched2)
            self.reproj_rmse = round(rmse2, 2)
            self.locked = self.reproj_rmse <= self.max_reproj_px
            return self.locked
        return self.auto_lock(frame)

    # ------------------------------------------------------------------ projection & overlay
    def project_point(self, u: float, v: float) -> tuple[float, float] | None:
        if self.H is None:
            return None
        pt = cv2.perspectiveTransform(np.float32([[[u, v]]]), self.H)[0][0]
        return float(pt[0]), float(pt[1])

    def project_spot(self, node_id: int) -> tuple[float, float] | None:
        node = self.nodes.get(int(node_id))
        if node is None:
            return None
        return self.project_point(node["u"], node["v"])

    def slot_markers(self, frame_w: int, frame_h: int, marker_cm: float = 6.0, p2w=None,
                     margin: float = 1.0) -> list[dict]:
        """Workbench spots as mission slot `markers` (same dict shape the other detectors produce).

        Spot identity comes from the locked map registration, not from OCR, so every spot is reported with
        full confidence (`source="workbench"`). Spots slightly outside the picture are kept (planar
        extrapolation, up to `margin` x the frame size) so TRANSPORT can turn toward a spot it cannot see yet.
        The box is a `marker_cm`-wide square around the spot; its pixel width gives the range estimate
        (VisionSystem._geometry) unless the floor calibration `p2w` measures it directly.
        """
        if not self.locked or self.H is None or not self.nodes:
            return []
        grid = self.data.get("grid") or {}
        px_per_cm = float(grid.get("dx_px", 87.88)) / float(self.data.get("grid_pitch_cm", 10.0))
        half = 0.5 * float(marker_cm) * px_per_cm
        ids = list(self.nodes.keys())
        offs = ((0.0, 0.0), (-half, 0.0), (half, 0.0), (0.0, -half), (0.0, half))
        src = np.array([[self.nodes[i]["u"] + du, self.nodes[i]["v"] + dv, 1.0]
                        for i in ids for du, dv in offs], dtype=np.float64)
        P = (src @ self.H.T).reshape(len(ids), len(offs), 3)
        w = P[:, :, 2]
        safe_w = np.where(np.abs(w) < 1e-9, 1e-9, w)
        xy = P[:, :, :2] / safe_w[:, :, None]
        # findHomography's overall sign is arbitrary: points in front of the camera share the sign of the
        # spots that project inside the frame (the stickers the lock was fitted on)
        cx, cy = xy[:, 0, 0], xy[:, 0, 1]
        inside = (cx >= 0) & (cx < frame_w) & (cy >= 0) & (cy < frame_h)
        if not inside.any():
            return []
        sign = 1.0 if np.median(w[inside, 0]) > 0 else -1.0
        out = []
        for k, nid in enumerate(ids):
            if not np.all(w[k] * sign > 0):
                continue                                    # behind the camera
            x, y = float(cx[k]), float(cy[k])
            if not (-margin * frame_w <= x <= (1 + margin) * frame_w and -margin * frame_h <= y <= (1 + margin) * frame_h):
                continue
            bw = max(2.0, float(np.hypot(*(xy[k, 2] - xy[k, 1]))))
            bh = max(2.0, float(np.hypot(*(xy[k, 4] - xy[k, 3]))))
            rng = None
            if p2w is not None and getattr(p2w, "H", None) is not None:
                try:
                    wx, wy = p2w.map(x, y)
                    if wy > 0:
                        rng = round(float(math.hypot(wx, wy)), 1)
                except Exception:
                    rng = None
            out.append({
                "id": int(nid), "number": int(nid), "stable_number": int(nid), "number_conf": 1.0,
                "vote_share": 1.0, "hits": 99, "source": "workbench", "group": self.nodes[nid].get("group"),
                "in_view": bool(inside[k]),
                "box": [int(round(x - bw / 2)), int(round(y - bh / 2)), int(round(x + bw / 2)), int(round(y + bh / 2))],
                "spot_px": [round(x, 1), round(y, 1)],
                "range_cm_est": rng,
            })
        return out

    def draw_overlay(self, frame: np.ndarray, target_id: int | None = None,
                     show_all_ids: bool = False) -> np.ndarray:
        """Draw the projected `workbench-format.png` grid, edge spots, cylinder ring & target bullseye."""
        img = frame.copy()
        if self.H is None:
            return img
        H_img, W_img = img.shape[:2]

        # 1. Project & draw blueprint grid + radial cylinder rays
        if self._grid_segments:
            pts_in = np.float32([[[p[0], p[1]] for seg in self._grid_segments for p in seg]])
            pts_out = cv2.perspectiveTransform(pts_in, self.H)[0]
            overlay = img.copy()
            for i in range(0, len(pts_out), 2):
                p1 = (int(round(pts_out[i][0])), int(round(pts_out[i][1])))
                p2 = (int(round(pts_out[i + 1][0])), int(round(pts_out[i + 1][1])))
                if (-W_img <= p1[0] <= 2 * W_img and -W_img <= p2[0] <= 2 * W_img):
                    cv2.line(overlay, p1, p2, (255, 220, 80), 1, cv2.LINE_AA)
            cv2.addWeighted(overlay, 0.45, img, 0.55, 0.0, dst=img)

        # 2. Project cylinder keep-out arc
        cx, cy = self.data["cylinder"]["center_px"]
        r = self.data["cylinder"]["radius_px"]
        arc_pts = np.float32([
            [[cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))]
             for a in range(5, 176, 5)]
        ])
        arc_cam = cv2.perspectiveTransform(arc_pts, self.H)[0].astype(np.int32)
        cv2.polylines(img, [arc_cam], False, (0, 220, 255), 2, cv2.LINE_AA)

        # 3. Project all 123 workbench drop nodes
        colors = {"pink": (255, 60, 255), "blue": (255, 200, 40), "red": (40, 60, 255),
                  "green": (60, 230, 60), "grey": (220, 220, 220)}
        all_nodes = list(self.nodes.values())
        n_pts = np.float32([[[n["u"], n["v"]] for n in all_nodes]])
        n_cam = cv2.perspectiveTransform(n_pts, self.H)[0]
        for n, (px, py) in zip(all_nodes, n_cam):
            ix, iy = int(round(px)), int(round(py))
            if not (0 <= ix < W_img and 0 <= iy < H_img):
                continue
            col = colors.get(n["group"], (220, 220, 220))
            cv2.circle(img, (ix, iy), 4, col, 1, cv2.LINE_AA)
            if show_all_ids or n["group"] in ("pink", "red") or n["id"] == target_id:
                cv2.putText(img, str(n["id"]), (ix + 5, iy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.36, col, 1, cv2.LINE_AA)

        # 4. Highlight target drop spot bullseye
        if target_id is not None:
            tp = self.project_spot(int(target_id))
            if tp is not None:
                tx, ty = int(round(tp[0])), int(round(tp[1]))
                if 0 <= tx < W_img and 0 <= ty < H_img:
                    cv2.circle(img, (tx, ty), 14, (0, 255, 255), 2, cv2.LINE_AA)
                    cv2.circle(img, (tx, ty), 5, (0, 255, 120), -1, cv2.LINE_AA)
                    cv2.drawMarker(img, (tx, ty), (0, 255, 255), cv2.MARKER_CROSS, 24, 1, cv2.LINE_AA)
                    cv2.putText(img, f"DROP #{target_id}", (tx + 12, max(18, ty - 12)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)

        status = f"WORKBENCH {'LOCKED' if self.locked else 'DRAFT'} | inliers={self.inliers} rmse={self.reproj_rmse}px"
        cv2.putText(img, status, (8, H_img - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 220), 1, cv2.LINE_AA)
        return img
