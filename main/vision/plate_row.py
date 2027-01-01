"""The raised plate's first row of spots, seen by the front camera (2026-12-21, short arm).

With the short arm (D43) the robot reaches only the plate's front row: row 7 of the spot map (nodes 700-714),
10.8 cm in from the plate's front edge, 15 green dots 10 cm apart. Vials are placed there, side by side.

The dots are found by colour (green), and each dot's pixel goes through the floor homography and is then corrected
for the plate's height: the homography maps onto the desk, and a point on the plate top (5.5 cm up) lies on the same
camera ray but nearer. With the camera `cam_height_cm` above the desk and `cam_ahead_cm` ahead of the base axis, a
desk point (x, y) becomes (x * k, cam_ahead + (y - cam_ahead) * k) with k = (cam_height - plate_z) / cam_height.
In Webots this put the dots within 0.3 cm of their true positions from 17 to 50 cm away.

The first row is the row of dots nearest the robot. Positions are in the arm frame (cm: origin on the floor below
the base axis, +x right, +y ahead), like PixelToWorld.
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DEFAULTS = {
    "cam_height_cm": 13.2,          # front camera lens above the desk (mount ASSUMED, as in robot_geometry.json)
    "cam_ahead_cm": 3.7,            # front camera ahead of the base axis
    "plate_z_cm": 5.5,              # plate top above the desk
    "row_in_cm": 10.8,              # first row of spots, in from the plate's front edge
    "pitch_cm": 10.0,               # spot spacing along the row
    "row_band_cm": 4.0,             # dots within this of the nearest dot's distance are the same (first) row
    "place_in_cm": 6.5,             # vials are set down this far in from the plate's front edge, in line with
                                    # their dot: the short arm holds a vial upright only at its vertical reach
                                    # (~12.5 cm ahead of the base at plate height) and the bumper (4.5 cm ahead of
                                    # the base) must stay ~1.5 cm off the plate edge (D44, 2026-12-21)
    "occupied_cm": 4.0,             # a vial standing within this of a spot occupies it
    "min_stand_cm": 1.5,            # a "vial" on the plate that looks lower than this is print: the detector took the
                                    # number 709 and its dot (0.6 cm) for one. A vial lying on its side is 2.8 cm high
    # the plate must look bare where a vial is to be set down: from the side a vial lying there gives the detector only
    # scraps of cap or label (missed in 20 of 45 pictures, Webots, 2026-12-31). Tuned on Webots; check on the real plate
    "bare_side_cm": 4.0,            # how far the patch looked at reaches to each side of where the vial goes ...
    "bare_deep_cm": 3.0,            # ... and before and behind it (the printed row line is 4.3 cm behind)
    "bare_spread": 20,              # brightness range (2nd-98th percentile, thin lines and print removed) of a bare
                                    # plate is at most this (measured: up to 13; a vial lying there: 30 to 130)
    "bare_min_px": 24,              # the patch must be at least this high in the picture to judge it
    # the number printed at each spot tells which spot it is: the dots look alike, and with its position 9 cm off the
    # robot took the neighbour for the spot asked for (Webots, 2026-12-31). Tuned on Webots; check on the real plate
    "read_numbers": True,
    "number_min_score": 0.85,       # likeness (correlation) to the printed number, at least ...
    "number_min_margin": 0.02,      # ... and this much more than to the next best one, over all numbers in view
    # one number alone is trusted up to number_near_cm ahead of the arm's base (50 from the robot's centre), two or more
    # read together up to number_far_cm; farther off none (in simulation single ones were misread from 57 cm on)
    "number_near_cm": 44.0,
    "number_far_cm": 58.0,
    "hsv_lo": [35, 50, 60],         # green dots (printed map and Webots render)
    "hsv_hi": [75, 255, 255],
    "min_area_px": 6,
    # the plate itself, for finding it from afar (the dots blur away beyond ~55 cm): a large dark, grey area. Its
    # lowest outline is the front edge's underside. Tuned on Webots; check it on the real plate.
    "plate_v_max": 90,
    "plate_s_max": 80,
    "plate_thick_cm": 0.0,          # the outline seen is the top front edge (the side face reads lighter)
    "edge_min_cols": 40,
    # the plate is a wide dark band; a dark area narrower than this share of the picture is not the plate (the
    # black vial caps are dark too: lines through their bottoms were taken for the plate edge, see plate_edge)
    "edge_min_width_frac": 0.25,
    "edge_min_cover": 0.4,          # share of the edge's columns on the line (vial caps in front hide parts of it)
}


def plate_row_config(cfg):
    out = dict(DEFAULTS)
    out.update((cfg.get("mission") or {}).get("plate_row") or {})
    return out


class PlateRow:
    def __init__(self, cfg, p2w=None):
        self.c = plate_row_config(cfg)
        self.p2w = p2w
        self.r = float((cfg.get("mission") or {}).get("vial_radius_cm", 1.4))
        cam = cfg.get("camera") or {}
        self.f_px = float(cam.get("width", 640)) / 2.0 / math.tan(math.radians(float(cam.get("hfov_deg", 60.0))) / 2.0)

    # ------------------------------------------------------------------ geometry
    def to_plate(self, u, v, z=None):
        """Pixel -> arm-frame (x, y) cm of that point on the plate top (or at height z), or None (no calibration /
        not ahead)."""
        if self.p2w is None or getattr(self.p2w, "H", None) is None:
            return None
        try:
            x, y = self.p2w.map(float(u), float(v))
        except Exception:
            return None
        hc, cy = float(self.c["cam_height_cm"]), float(self.c["cam_ahead_cm"])
        if y <= cy:
            return None
        k = (hc - float(self.c["plate_z_cm"] if z is None else z)) / hc
        return x * k, cy + (y - cy) * k

    def to_pixel(self, x, y):
        """Arm-frame point on the plate top -> pixel (the inverse of to_plate), or None."""
        if self.p2w is None or getattr(self.p2w, "H", None) is None:
            return None
        hc, cy = float(self.c["cam_height_cm"]), float(self.c["cam_ahead_cm"])
        k = (hc - float(self.c["plate_z_cm"])) / hc
        q = np.linalg.inv(np.asarray(self.p2w.H, float)) @ np.array([x / k, cy + (y - cy) / k, 1.0])
        return (float(q[0] / q[2]), float(q[1] / q[2])) if abs(q[2]) > 1e-9 else None

    def bare(self, frame, place, n):
        """Is the plate bare at `place` (n: unit normal into the plate)? True / False, or None when that part of the
        plate is not wholly in the picture or too far to judge. Needs no detector: whatever lies there shows."""
        if frame is None:
            return None
        r, d, t = float(self.c["bare_side_cm"]), float(self.c["bare_deep_cm"]), (n[1], -n[0])
        w, h = int(round(16 * r)), int(round(16 * d))                                 # 8 px per cm
        quad = [self.to_pixel(place[0] + a * t[0] + b * n[0], place[1] + a * t[1] + b * n[1])
                for a, b in ((-r, d), (r, d), (r, -d), (-r, -d))]
        H, W = frame.shape[:2]
        if any(q is None or not (0 <= q[0] < W and 0 <= q[1] < H) for q in quad):
            return None
        if min(quad[2][1], quad[3][1]) - max(quad[0][1], quad[1][1]) < float(self.c["bare_min_px"]):
            return None
        M = cv2.getPerspectiveTransform(np.float32(quad), np.float32([(0, 0), (w, 0), (w, h), (0, h)]))
        g = cv2.warpPerspective(frame, M, (w, h)).max(axis=2)
        g = cv2.morphologyEx(g, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))           # grid lines and digits go
        g = cv2.morphologyEx(g, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        lo, hi = np.percentile(g, (2, 98))
        return bool(hi - lo <= float(self.c["bare_spread"]))

    # ------------------------------------------------------------------ printed spot numbers
    # where a number stands from its dot, cm: x to the right, y toward the robot; search room round it; px per cm
    NUM_BOX, NUM_PAD, NUM_PX = (-2.9, -0.4, 0.35, 1.75), 5, 16

    def _number_patterns(self):
        """{node: picture of its number}, cut from the artwork the plate's print is made from. {} without it."""
        if getattr(self, "_patterns", None) is None:
            self._patterns = {}
            art = cv2.imread(str(ROOT / "data/assets/workbench-format-engraved.png"), cv2.IMREAD_UNCHANGED)
            path = ROOT / "data/workbench_map.json"
            if self.c["read_numbers"] and art is not None and art.ndim == 3 and art.shape[2] == 4 and path.exists():
                m = json.loads(path.read_text(encoding="utf-8"))
                su, sv = art.shape[1] / m["image_size"]["width"], art.shape[0] / m["image_size"]["height"]
                du, dv = m["grid"]["dx_px"] * su / self.c["pitch_cm"], m["grid"]["dy_px"] * sv / self.c["pitch_cm"]
                (x0, x1, y0, y1), k = self.NUM_BOX, self.NUM_PX
                w, h = int(k * (x1 - x0)), int(k * (y1 - y0))
                for n in m["nodes"]:
                    if 700 <= n["id"] <= 714:
                        u, v = n["u"] * su, n["v"] * sv
                        q = [(u + a * du, v + b * dv) for a, b in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
                        M = cv2.getPerspectiveTransform(np.float32(q), np.float32([(0, 0), (w, 0), (w, h), (0, h)]))
                        self._patterns[int(n["id"])] = cv2.warpPerspective(art[..., 3], M, (w, h)).astype(np.float32)
        return self._patterns

    def reads_numbers(self):
        return bool(self._number_patterns())

    def _number_scores(self, frame, dot, n):
        """Likeness of the print beside `dot` to each number (in order of node), or None if it is not wholly in view."""
        pats, k = self._number_patterns(), self.NUM_PX
        (x0, x1, y0, y1), p, t = self.NUM_BOX, self.NUM_PAD / k, (n[1], -n[0])
        w, h = int(k * (x1 - x0)) + 2 * self.NUM_PAD, int(k * (y1 - y0)) + 2 * self.NUM_PAD
        q = [self.to_pixel(dot[0] + a * t[0] - b * n[0], dot[1] + a * t[1] - b * n[1])
             for a, b in ((x0 - p, y0 - p), (x1 + p, y0 - p), (x1 + p, y1 + p), (x0 - p, y1 + p))]
        H, W = frame.shape[:2]
        if any(c is None or not (0 <= c[0] < W and 0 <= c[1] < H) for c in q):
            return None
        rows = (q[3][1] - q[0][1]) / (y1 - y0 + 2 * p)               # picture rows per cm: the patterns get as blurred
        if rows <= 0:
            return None
        M = cv2.getPerspectiveTransform(np.float32(q), np.float32([(0, 0), (w, 0), (w, h), (0, h)]))
        g = cv2.GaussianBlur(cv2.warpPerspective(frame, M, (w, h)).max(axis=2).astype(np.float32), (0, 0), 0.8)
        if float(g.std()) < 2.0:
            return None                                              # nothing printed there
        sy = max(0.5, 0.45 * k / rows)
        return np.array([cv2.matchTemplate(g, cv2.GaussianBlur(pats[i], (0, 0), sigmaX=1.2, sigmaY=sy),
                                           cv2.TM_CCOEFF_NORMED).max() for i in sorted(pats)])

    def identify(self, frame, spots, heading=0.0):
        """Which spots are these? The node of each of `spots` (first_row) from the numbers printed beside them, read
        together: they stand in order, 10 cm apart. [] when no number can be read clearly. A single dot does not show how
        the row runs; the robot's `heading` (0 = square to the plate) then does."""
        if frame is None or not spots or not self.reads_numbers():
            return []
        ids, (x0, y0), (px, py) = sorted(self._number_patterns()), spots[0]["xy"], spots[0]["place"]
        h = math.radians(heading)
        n = _unit((x0 - px, y0 - py)) if len(spots) > 1 else (-math.sin(h), math.cos(h))
        along = [((s["xy"][0] - x0) * n[1] - (s["xy"][1] - y0) * n[0]) / float(self.c["pitch_cm"]) for s in spots]
        steps = [int(round(a)) for a in along]           # (a dot cut in two by a printed line counts as the same one)
        if any(abs(a - j) > 0.2 for a, j in zip(along, steps)):
            return []
        read = [(j, sc) for j, sc in ((j, self._number_scores(frame, s["xy"], n)) for j, s in zip(steps, spots)
                                      if s["xy"][1] <= float(self.c["number_far_cm"]))
                if sc is not None and sc.max() >= float(self.c["number_min_score"])]
        near = any(s["xy"][1] <= float(self.c["number_near_cm"]) for j, s in zip(steps, spots) if j in {q for q, _ in read})
        if len({j for j, _ in read}) < (1 if near else 2):
            return []                                                # all covered, cut off, too faint or too far off
        # numbers go down to the right
        total = [float(np.mean([sc[b - j] for j, sc in read])) if all(0 <= b - j < len(ids) for j in steps) else -1.0
                 for b in range(len(ids))]
        b = int(np.argmax(total))
        if total[b] < float(self.c["number_min_score"]) or total[b] - sorted(total)[-2] < float(self.c["number_min_margin"]):
            return []
        return [ids[b - j] for j in steps]

    def _is_print(self, b, y):
        """Is a sighting whose foot is `y` cm ahead on the plate too low to be a vial, even one lying down? Only for what
        the detector itself called a vial: any other object still occupies its spot."""
        if b.get("kind") == "ood" and b.get("ood_source") != "embedder":
            return False
        height = (b["box"][3] - b["box"][1]) * (y - float(self.c["cam_ahead_cm"])) / self.f_px
        return height < float(self.c["min_stand_cm"])

    # ------------------------------------------------------------------ detection
    def dots(self, frame):
        """Green spot dots in the picture: [(u, v, area_px)]."""
        if frame is None:
            return []
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lo, hi = np.array(self.c["hsv_lo"], np.uint8), np.array(self.c["hsv_hi"], np.uint8)
        m = cv2.morphologyEx(cv2.inRange(hsv, lo, hi), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in cnts:
            a = cv2.contourArea(c)
            if a < float(self.c["min_area_px"]):
                continue
            _, _, w, h = cv2.boundingRect(c)
            if w > 8 * h or h > 2 * w:                    # dots seen at a grazing angle are wide, never tall
                continue
            mo = cv2.moments(c)
            if mo["m00"] > 0:
                out.append((mo["m10"] / mo["m00"], mo["m01"] / mo["m00"], int(a)))
        return out

    def place_offset_cm(self):
        return float(self.c["row_in_cm"]) - float(self.c["place_in_cm"])

    def first_row(self, frame, bottles=()):
        """The visible first-row spots, nearest first: [{"xy": (x, y) dot, "place": (x, y) where its vial is set
        down, "px": (u, v), "free": bool, "bare": True/False/None}], arm frame. A spot is taken when a detected vial
        stands (its box bottom-centre, on the plate) within occupied_cm of the dot or of its place point, or when the
        plate does not look bare at its place point (see bare)."""
        pts = []
        for u, v, _ in self.dots(frame):
            p = self.to_plate(u, v)
            if p is not None:
                pts.append((p, (round(u, 1), round(v, 1))))
        if not pts:
            return []
        near = min(p[1] for p, _ in pts)
        row = [(p, px) for p, px in pts if p[1] <= near + float(self.c["row_band_cm"])]
        stand = []
        for b in bottles or ():
            box = b.get("box")
            if box:
                q = self.to_plate((box[0] + box[2]) / 2.0, box[3])
                if q is not None and not self._is_print(b, q[1]):
                    stand.append(q)
        if len(row) >= 2:                                # the row's own line gives the plate's normal
            a, b = min(row, key=lambda t: t[0][0])[0], max(row, key=lambda t: t[0][0])[0]
            t = _unit((b[0] - a[0], b[1] - a[1]))
            nrm = (-t[1], t[0]) if t[0] >= 0 else (t[1], -t[0])
            if nrm[1] < 0:
                nrm = (-nrm[0], -nrm[1])
        else:
            nrm = None
        back = self.place_offset_cm()
        out = []
        for (x, y), px in row:
            n = nrm or _unit((x, y))
            plc = (x - back * n[0], y - back * n[1])
            # the box bottom-centre is the vial's front edge; its axis is one radius farther
            occ = float(self.c["occupied_cm"])
            free = all(min(math.hypot(x - sx, y - (sy + self.r)), math.hypot(plc[0] - sx, plc[1] - (sy + self.r))) > occ
                       for sx, sy in stand)
            bare = self.bare(frame, plc, n)
            out.append({"xy": (round(x, 1), round(y, 1)), "place": (round(plc[0], 1), round(plc[1], 1)), "px": px,
                        "free": free and bare is not False, "bare": bare})
        out.sort(key=lambda s: math.hypot(*s["xy"]))
        return out


# ---------------------------------------------------------------------- frames
# Odometry: Navigator pose (x, y, heading) of the chassis centre, heading 0 = +y, right turn +. Arm frame: origin
# below the base axis, which is `base_ahead` cm ahead of the chassis centre (keep-out `base_axis_ahead_cm`).
def arm_to_odom(pose, xy, base_ahead):
    px, py, hd = pose
    h = math.radians(hd)
    x, y = float(xy[0]), float(xy[1]) + base_ahead
    return px + x * math.cos(h) + y * math.sin(h), py - x * math.sin(h) + y * math.cos(h)


def odom_to_arm(pose, w, base_ahead):
    px, py, hd = pose
    h = math.radians(hd)
    dx, dy = float(w[0]) - px, float(w[1]) - py
    return dx * math.cos(h) - dy * math.sin(h), dx * math.sin(h) + dy * math.cos(h) - base_ahead


def _unit(v):
    n = math.hypot(*v)
    return (v[0] / n, v[1] / n) if n > 1e-9 else (0.0, 1.0)


def edge_row_point(edge, near_xy, row_in):
    """The front-row point (edge + row_in cm into the plate) level with `near_xy` along the edge."""
    (ex, ey), (tx, ty), (nx, ny) = edge["p"], edge["t"], edge["n"]
    s = (near_xy[0] - ex) * tx + (near_xy[1] - ey) * ty
    return ex + s * tx + row_in * nx, ey + s * ty + row_in * ny


def plate_edge(row, frame):
    """The plate's front edge as a line in the arm frame, from its dark outline: {"p": point on the edge nearest
    the base axis, "t": unit along it, "n": unit normal into the plate, "dist": cm to it} or None."""
    if frame is None or row.p2w is None:
        return None
    c = row.c
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    m = ((hsv[..., 2] < int(c["plate_v_max"])) & (hsv[..., 1] < int(c["plate_s_max"]))).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    H, W = m.shape
    z = float(c["plate_z_cm"]) - float(c["plate_thick_cm"])
    # bottom outline of every large dark area (a vial standing on the plate splits it in two, and the wall or the
    # floor beyond the desk can be larger than what is left of the plate), then the line most of them agree on
    # Only WIDE dark areas: a line through the bottoms of a few black vial caps standing on the desk was taken for
    # the plate edge 30 cm ahead (true: 85 cm), the vial keep-out then ignored the vials beyond it as standing on the
    # plate, and the robot pushed one 17 cm (Webots, 2026-12-21).
    min_w = float(c.get("edge_min_width_frac", 0.25)) * W
    big = {i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= 1500 and st[i, cv2.CC_STAT_WIDTH] >= min_w}
    pts, cols = [], []
    for u in range(2, W - 2, 4):
        col = lab[:, u]
        for i in big:
            rows = np.nonzero(col == i)[0]
            if rows.size == 0 or rows[-1] >= H - 3:
                continue                                 # no outline in this column (the area fills it)
            q = row.to_plate(u, float(rows[-1]) + 0.5, z)
            if q is not None:
                pts.append(q)
                cols.append(u)
    need = max(6, int(c["edge_min_cols"]) // 4)
    if len(pts) < need:
        return None
    a = np.array(pts, np.float32)
    best = None
    rng = np.random.default_rng(0)
    for _ in range(200):
        i, j = rng.choice(len(a), 2, replace=False)
        d = a[j] - a[i]
        ln = float(np.hypot(*d))
        if ln < 5.0:
            continue
        nrm0 = np.array([-d[1], d[0]]) / ln
        inl = np.abs((a - a[i]) @ nrm0) < 1.0
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or int(best.sum()) < need:
        return None
    # the line must run along most of its own length (a real edge is continuous; caps give a few short pieces)
    uc = np.unique(np.array(cols)[best])
    span = (int(uc.max()) - int(uc.min())) // 4 + 1
    if uc.size < float(c.get("edge_min_cover", 0.4)) * span or (uc.max() - uc.min()) < min_w:
        return None
    a = a[best]
    vx, vy, x0, y0 = [float(v) for v in cv2.fitLine(a, cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()]
    t = _unit((vx, vy))
    nrm = (-t[1], t[0])
    if nrm[1] < 0:
        nrm = (-nrm[0], -nrm[1])                         # into the plate = away from the robot
    resid = np.abs((a[:, 0] - x0) * nrm[0] + (a[:, 1] - y0) * nrm[1])
    if float(np.median(resid)) > 1.5 or abs(nrm[1]) < 0.5:
        return None                                      # not a straight edge facing the robot
    proj = x0 * nrm[0] + y0 * nrm[1]
    foot = (proj * nrm[0], proj * nrm[1])               # the edge point nearest the base axis
    dist = abs(proj)
    return {"p": (round(foot[0], 1), round(foot[1], 1)), "t": t, "n": nrm, "dist": round(dist, 1),
            "x_range": (round(float(a[:, 0].min()), 1), round(float(a[:, 0].max()), 1))}


def refine_edge(row, frame, edge):
    """`edge` (plate_edge) measured again to a fraction of a pixel, or None. From ~1 m away the whole edge lies within
    two or three pixel rows, so the outline is a staircase and its line snaps to level: it read 2-3 deg less tilt than
    there was, and the robot drifted 7 cm out of its lane (Webots, 2026-12-22)."""
    if edge is None or frame is None or row.p2w is None:
        return None
    z = float(row.c["plate_z_cm"]) - float(row.c["plate_thick_cm"])
    g = cv2.GaussianBlur(frame.max(axis=2), (3, 3), 0).astype(np.float32)
    H, W = g.shape
    off = edge["p"][0] * edge["n"][0] + edge["p"][1] * edge["n"][1]
    pts = []
    for u in range(4, W - 4, 3):
        # the row where this column's ray meets the edge line: signed distance to the line, zero crossing
        vs = np.arange(2, H - 2, 6, dtype=float)
        prev = None
        v0 = None
        for v in vs[::-1]:                                   # from the bottom of the picture (near) up (far)
            q = row.to_plate(u, float(v), z)
            if q is None:
                break
            d = q[0] * edge["n"][0] + q[1] * edge["n"][1] - off
            if prev is not None and prev[1] < 0 <= d:
                v0 = v + 6.0 * d / (d - prev[1])
                break
            prev = (v, d)
        if v0 is None or not 9 <= v0 < H - 9:
            continue
        r0 = int(round(v0))
        grad = np.diff(g[r0 - 6:r0 + 8, u - 1:u + 2].mean(axis=1))      # dark plate above, lighter desk below: > 0
        for k in range(1, len(grad) - 1):
            if grad[k] >= max(6.0, 0.25 * float(grad.max())) and grad[k] >= grad[k - 1] and grad[k] > grad[k + 1]:
                a, b, c = grad[k - 1], grad[k], grad[k + 1]
                pts.append((u, r0 - 5.0 + k + 0.5 * (a - c) / (a - 2 * b + c), b))
    if len(pts) < 20:
        return None
    # The front face gives two parallel lines (upper and lower rim), the wall beyond the plate's end others: the line
    # with the most contrast along it, in the picture (where a straight edge is straight and the error is even)
    p = np.array(pts, float)
    rng, best, top = np.random.default_rng(0), None, 0.0
    for _ in range(300):
        i, j = rng.choice(len(p), 2, replace=False)
        if abs(p[i, 0] - p[j, 0]) < 60:
            continue
        m = (p[j, 1] - p[i, 1]) / (p[j, 0] - p[i, 0])
        ok = np.abs(p[:, 1] - p[i, 1] - m * (p[:, 0] - p[i, 0])) < 0.6
        if p[ok, 2].sum() > top:
            best, top = ok, float(p[ok, 2].sum())
    if best is None:
        return None
    q = p[best][np.argsort(p[best, 0], kind="stable")]
    runs = np.split(q, np.nonzero(np.diff(q[:, 0]) > 40)[0] + 1)         # one unbroken stretch, not the wall as well
    q = max(runs, key=len)
    if len(q) < 25 or np.ptp(q[:, 0]) < 0.2 * W:
        return None
    m, v0 = np.polyfit(q[:, 0], q[:, 1], 1)
    a, b = (row.to_plate(u, m * u + v0, z) for u in (q[0, 0], q[-1, 0]))
    if a is None or b is None:
        return None
    t = _unit((b[0] - a[0], b[1] - a[1]))
    nrm = (-t[1], t[0])
    dist = a[0] * nrm[0] + a[1] * nrm[1]
    if nrm[1] < 0.5 or dist <= 0:
        return None
    return dict(edge, n=nrm, t=t, dist=round(dist, 1), p=(round(dist * nrm[0], 1), round(dist * nrm[1], 1)))
