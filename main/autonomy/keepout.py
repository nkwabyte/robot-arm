"""Vial keep-out: refuse or shorten any drive that would bring the robot within a clearance of a vial.

The HC-SR04 only sees a vial almost dead ahead: in the Webots stress test the robot drove into vials standing 3 cm
or more off its centre line (the bumper is 21 cm wide). The proximity sensors look down (edge) or are inductive (P5),
so nothing on the robot protects the rest of the bumper or the sides. The vials hold hazardous chemicals, so the
software keeps its own map:

  * every front-camera frame: each detected vial's floor position (box bottom-centre through the floor homography,
    moved one radius farther to the vial axis) goes into the odometry frame (Navigator pose), merged with earlier
    sightings. Vials stay in the map when they leave the camera's view (the camera cannot see the last ~13 cm in
    front of the bumper), and are dropped only after being missed repeatedly while plainly in view, or when picked.
  * every AUTO drive pulse first waits for a map frame taken since the robot last stopped (long moves run as
    several pulses; without this a 70 cm relocation drove blind past a vial, then a scan turn hit it).
  * dead reckoning drifts (no gyro; a 30 deg turn pulse turned 20-30 deg in Webots): every vial carries a position
    uncertainty that grows with every move since it was last seen and widens its clearance. A vial is only
    forgotten for not being seen where it should be while that uncertainty is small.
  * every drive (RobotController.drive): the motion is swept in small steps against the robot footprint grown by
    vial radius + clearance. The drive is shortened to stop before the first vial, or refused. The same clearance
    holds for the pick target (the arm grasps a vial 6.8 cm ahead of the bumper, so it never needs to be closer).
    A vial that is already inside the clearance only allows motion that moves away from it.

Frames: chassis frame cm, origin at the chassis centre on the floor, +x right, +y ahead. Odometry frame: Navigator
(heading 0 = +y, right turn +). The floor homography maps to the arm frame (origin below the base axis), which is
`base_axis_ahead_cm` ahead of the chassis centre.
"""
import math
import threading
import time

import numpy as np

from ..core.settings import turn_deg, turn_ms

KNOWN_MAX_CM = 15.0                 # largest sideways correction from read spot numbers (the spots are 10 cm apart)

DEFAULTS = {
    "enabled": True,
    "clearance_cm": 3.0,              # robot footprint <-> vial surface, any direction (the pick target too)
    "half_width_cm": 10.7,            # chassis footprint incl. bumper and sensor outriggers (Fusion model)
    "front_cm": 10.7,
    "rear_cm": 10.7,
    "base_axis_ahead_cm": 6.2,
    "overrun_cm": 1.5,                # ramp-down / coasting past the commanded distance
    "overrun_deg": 5.0,
    "turn_drift_cm": 4.0,             # a skid-steer pivot is not clean: the centre wanders ~4-5 cm (Webots)
    "turn_err_frac": 0.15,            # a turn pulse may run this much past its commanded angle
    # dead reckoning only (no gyro): the same 352 ms pulse turned 20-30 deg in Webots (model 25), so every
    # remembered vial carries an uncertainty that grows with each move and resets when the camera sees it again:
    # a bearing part (heading error: the vial may be anywhere within +-ua deg around the robot) and a distance
    # part (ur cm: the pivot centre slides, straight moves are not exact)
    "sight_unc_cm": 1.5,
    # re-measured in Webots after the turn model fix (drive.turn_ramp_ms): heading error <= 3 % of the degrees
    # turned (22 deg after 750 deg of scanning), up to ~8 deg scatter from one pulse to the next; the pivot centre
    # slides ~2.8 cm per 30 deg pulse but round a circle, so the position error stayed below 7 cm. The 25 %
    # used before (from the old turn model) boxed the robot in while transporting a vial (2026-12-20).
    "unc_turn_frac": 0.10,            # heading error per degree turned
    "unc_turn_min_deg": 10.0,         # at least this much after any turn (pulse-to-pulse scatter)
    "unc_turn_shift_cm_per_deg": 0.1, # the pivot centre slides ~2.8 cm per 30 deg pulse...
    "unc_turn_shift_max_cm": 8.0,     # ...but round a circle: turning alone never adds more than this
    "unc_move_frac": 0.05,            # x distance driven straight
    "unc_max_deg": 180.0,
    "unc_max_cm": 40.0,
    "box_bottom_frac": 0.0,           # how far the vial's base is below its detection box, as a part of the box height
    "map_fresh_s": 2.5,               # AUTO pulses wait this long for a map frame taken since the last stop
    "min_move_cm": 0.5,
    "min_turn_deg": 2.0,
    "merge_cm": 5.0,                  # sightings closer than this are the same vial
    "confirm_hits": 2,                # sightings before a new vial blocks (single false detections are ignored)
    "unconfirmed_s": 3.0,
    "rod_judge_px": 18.0,             # a sighting at a rod's place is judged once a vial there would look this wide (~85 cm)
    "miss_frames": 20,                # consecutive in-view frames without it before a vial is dropped
    "forget_s": 600.0,
}


def keepout_config(cfg):
    out = dict(DEFAULTS)
    out.update(cfg.get("safety", {}).get("vial_keepout") or {})
    return out


class VialKeepOut:
    def __init__(self, cfg):
        self.c = keepout_config(cfg)
        self.r = float(cfg.get("mission", {}).get("vial_radius_cm", 1.4))
        self.d = cfg["drive"]
        cam = (cfg.get("cameras") or {}).get("front") or cfg.get("camera", {})
        self.frame_wh = (int(cam.get("width", 640)), int(cam.get("height", 480)))
        self.f_px = self.frame_wh[0] / 2.0 / math.tan(math.radians(float(cfg["camera"].get("hfov_deg", 60.0))) / 2.0)
        self.vials = []                                  # dicts: x, y (odometry cm), hits, seen_t, miss
        self.lock = threading.Lock()
        self.last_refusal = None
        self.last_obs_t = 0.0                            # when the map last took a front-camera frame
        self.obs_times = []
        self.moved_t = self.fix_t = 0.0
        self.dx_cm, self.dh_deg = 0.0, 1.0               # sideways / heading drift possible since the last vial fix
        self.p_deg = self.p_cm = 0.0                     # variance of the odometry error since the last pose fix
        self.dot_fix = None                              # (time of the move, pose) from the last frame's plate dots
        self.plate_t, self.sx_cm = 0.0, 1.0           # last fix from the dots; sideways error of the last fix (cm)
        self.off_desk = None                             # (x, y) -> True beyond the desk's sides (set by the app)
        self.is_rod = None                               # (x, y, width / a vial's) -> True for a support rod of the plate
        self.mv, self.mv_sum = [0.0, 0.0], [0.0, 0.0]    # drive since the last fix; sums of drive and correction along it
        self.moves = [0.0, 0.0, 0.0]                     # straight cm since the last look, and the sums of those moves
        self.moved_ok_t = 0.0                            # and of how far the vials then were from where they should be
        self.plate = None                                # (edge point, normal into the plate), odometry
        pr = (cfg.get("mission") or {}).get("plate_row") or {}
        self.cam_h = float(pr.get("cam_height_cm", 13.2))  # front camera above the desk / ahead of the base axis
        self.cam_y = float(pr.get("cam_ahead_cm", 3.7))
        self.vial_h = float(cfg.get("mission", {}).get("vial_height_cm", 7.2))

    # ------------------------------------------------------------------ the raised plate (D44)
    def set_plate(self, pose, edge):
        """The plate's front edge, seen by the mission while it drives to the plate (plate_row.plate_edge, arm
        frame). Mapped vials behind that edge are ignored by the drive checks: they stand ON the plate, or they are
        its support rods (the detector takes the silver M10 rods for vials), and the chassis cannot get under the
        plate to touch either. Everything in front of the edge is still guarded."""
        ahead = self.c["base_axis_ahead_cm"]
        p = self._to_odom(pose, edge["p"][0], edge["p"][1] + ahead)
        q = self._to_odom(pose, edge["p"][0] + edge["n"][0], edge["p"][1] + edge["n"][1] + ahead)
        with self.lock:
            self.plate = (p, (q[0] - p[0], q[1] - p[1]))

    def clear_plate(self):
        with self.lock:
            self.plate = None

    def _behind_plate(self, v, margin=1.5):
        if self.plate is None:
            return False
        (px, py), (nx, ny) = self.plate
        return (v["x"] - px) * nx + (v["y"] - py) * ny > margin

    # ------------------------------------------------------------------ map
    def _to_odom(self, pose, xc, yc):
        px, py, hd = pose
        h = math.radians(hd)
        return px + xc * math.cos(h) + yc * math.sin(h), py - xc * math.sin(h) + yc * math.cos(h)

    def _to_chassis(self, pose, x, y):
        px, py, hd = pose
        h = math.radians(hd)
        dx, dy = x - px, y - py
        return dx * math.cos(h) - dy * math.sin(h), dx * math.sin(h) + dy * math.cos(h)

    def observe(self, obs, pose, p2w):
        """One front-camera observation (VisionSystem.inspect output) at odometry pose (x, y, heading)."""
        if not self.c["enabled"] or p2w is None or getattr(p2w, "H", None) is None:
            return
        now = time.time()
        self.last_obs_t = now
        seen = []
        # vials AND unrecognised objects ("ood": the embedder demoted some real vials in Webots): anything on the
        # desk is kept clear of
        for b in list(obs.get("bottles", [])) + list(obs.get("ood", [])):
            # both filters were set for positions as detected; a rod's box does end at its foot, and corrected like a
            # vial it came out in front of the plate's edge and stopped the robot (Webots, 2026-12-22)
            at = self.locate(b.get("box"), pose, p2w, raw=True)
            if at is None or (self.off_desk is not None and self.off_desk(*at)):
                continue
            x1, y1, x2, y2 = (float(q) for q in b["box"])
            if self.off_desk is not None and self.off_desk(*at, -6.0) and x2 - x1 > y2 - y1 and y2 < self.frame_wh[1] - 3:
                # at the desk's side and wider than tall: floor tiles past the edge. A standing vial is 2.5 x taller than
                # wide. Mapped 2-5 cm inside the edge, they stopped the robot short of spot 700 (Webots, trials 46, 91, 121)
                continue
            if self.is_rod is not None:
                if self.is_rod(*at, self._width_ratio(b["box"], pose, at)):
                    continue
                if self.is_rod(*at, 0.0) and self._vial_px(pose, at) < self.c["rod_judge_px"]:
                    continue                             # too far off to tell a rod from a vial by its width: decide nearer by
                if self.is_rod(*at, 0.0):                # at a rod's place, but too wide to be sure: kept, as detected
                    seen.append(at)
                    continue
            if self.off_desk is not None and self.off_desk(*at, 0.0):
                seen.append(at)                          # just past the desk's side: mostly floor tiles - kept, as detected
                continue
            xy = self.locate(b.get("box"), pose, p2w)
            if xy is not None:
                seen.append(xy)
        with self.lock:
            matched = set()
            for sx, sy in seen:
                unc = {id(v): self.unc_cm(v, pose) for v in self.vials}
                near = [v for v in self.vials if math.hypot(v["x"] - sx, v["y"] - sy) <= self.c["merge_cm"] + unc[id(v)]]
                best = min(near, key=lambda v: math.hypot(v["x"] - sx, v["y"] - sy) - unc[id(v)], default=None)
                if best is not None:
                    # seen where the map has it: the earlier, better placed sighting still vouches for the position
                    err = self._pose_err(math.hypot(sx - pose[0], sy - pose[1]))
                    agrees = math.hypot(best["x"] - sx, best["y"] - sy) <= 4.0
                    best["pe"] = max(2.0, min(err, best.get("pe", 40.0))) if agrees else err
                    off, d = math.hypot(best["x"] - sx, best["y"] - sy), math.hypot(sx - pose[0], sy - pose[1])
                    if agrees and best["hits"] >= 5 and d > 0.8 * best.get("d", 0.0):
                        # Already mapped from nearer: keep that position. Averaging every far sighting in made the map
                        # creep (and the pose with it, see relocalize): 9 cm after a few tasks (Webots, 2026-12-22).
                        keep_ur = off
                    else:
                        # a drifted memory snaps to the new sighting; a fresh one is averaged
                        k = min(best["hits"], 4) if unc[id(best)] <= 2 * self.c["sight_unc_cm"] else 0
                        best["x"], best["y"] = (best["x"] * k + sx) / (k + 1), (best["y"] * k + sy) / (k + 1)
                        best["d"], keep_ur = d, 0.0
                    best["hits"] += 1
                    best["seen_t"], best["miss"] = now, 0
                    best["ua"], best["ur"] = 0.0, max(self.c["sight_unc_cm"], keep_ur)     # cover both positions
                    matched.add(id(best))
                else:
                    v = {"x": sx, "y": sy, "hits": 1, "seen_t": now, "miss": 0, "ua": 0.0, "ur": self.c["sight_unc_cm"],
                         "d": math.hypot(sx - pose[0], sy - pose[1]), "pe": self._pose_err(math.hypot(sx - pose[0], sy - pose[1]))}
                    self.vials.append(v)
                    matched.add(id(v))
            Hinv = np.linalg.inv(p2w.H)
            keep = []
            for v in self.vials:
                if id(v) not in matched and self._in_view(Hinv, pose, v):
                    v["miss"] += 1
                confirmed = v["hits"] >= self.c["confirm_hits"]
                if v["miss"] >= self.c["miss_frames"]:
                    continue
                if not confirmed and now - v["seen_t"] > self.c["unconfirmed_s"]:
                    continue
                if now - v["seen_t"] > self.c["forget_s"]:
                    continue
                keep.append(v)
            # two vials cannot stand closer than one vial's width: such a pair is one vial entered twice (a drifted
            # sighting became a new entry and then snapped to the same place). Keep the better known one.
            out = []
            for v in sorted(keep, key=lambda v: (v["ur"] + v["ua"], -v["hits"])):
                twin = next((o for o in out if math.hypot(o["x"] - v["x"], o["y"] - v["y"]) < 1.8 * self.r), None)
                if twin is None:
                    out.append(v)
                else:
                    twin["hits"], twin["seen_t"] = max(twin["hits"], v["hits"]), max(twin["seen_t"], v["seen_t"])
            self.vials = out
        # only now does the frame count as "seen" for AUTO driving (controller._map_fresh): counted at the start, a
        # map that failed on every frame let the robot drive with no vials on it, into two of them (Webots, 2026-12-22)
        self.obs_times = (self.obs_times + [now])[-3:]

    def picture_of(self, xy, pose, p2w):
        """Where a vial standing at odometry `xy` appears: ((u, v_top, v_bottom, half width) px, cm from the camera), or
        None when it is not fully in the picture or another mapped vial stands in front of it."""
        xc, yc = self._to_chassis(pose, *xy)
        ax, ay = xc, yc - self.c["base_axis_ahead_cm"]
        d, z = math.hypot(ax, ay), ay - self.cam_y
        if z < 8.0 or self.vial_h >= self.cam_h:
            return None
        with self.lock:
            others = [self._to_chassis(pose, v["x"], v["y"]) for v in self.vials
                      if v["hits"] >= self.c["confirm_hits"] and math.hypot(v["x"] - xy[0], v["y"] - xy[1]) > self.c["merge_cm"]]
        for ox, oy in others:
            oz = oy - self.c["base_axis_ahead_cm"] - self.cam_y
            if 1.0 < oz < z and abs(ox / oz - ax / z) < self.r * (1.0 / oz + 1.0 / z) + 0.02:
                return None
        Hinv = np.linalg.inv(p2w.H)

        def px(x, y):
            q = Hinv @ np.array([x, y, 1.0])
            return q[0] / q[2], q[1] / q[2]
        fx, fy = ax * (d - self.r) / d, ay * (d - self.r) / d              # its near side
        k = self.cam_h / (self.cam_h - self.vial_h)
        u, v2 = px(fx, fy)
        _, v1 = px(fx * k, self.cam_y + (fy - self.cam_y) * k)
        hw = self.f_px * self.r / z
        W, H = self.frame_wh
        return ((u, v1, v2, hw), z) if u - 1.2 * hw > 0 and u + 1.2 * hw < W and v2 < H - 2 else None

    def _width_ratio(self, box, pose, xy):
        """Apparent width of a sighting / that of a vial standing there."""
        return (float(box[2]) - float(box[0])) / self._vial_px(pose, xy)

    def _vial_px(self, pose, xy):
        """How wide (px) a vial standing at `xy` looks from here."""
        yc = self._to_chassis(pose, *xy)[1] - self.c["base_axis_ahead_cm"] - self.cam_y
        return self.f_px * 2.0 * self.r / max(yc, 1.0)

    def _pose_err(self, dist):
        """How far off the robot's own position may put something sighted `dist` cm away now (2 sigma, cm)."""
        return 2.0 * (math.sqrt(self.p_cm) + dist * math.radians(math.sqrt(self.p_deg)))

    def confirmed(self, hits=0):
        """[(x, y)] odometry cm of every vial that blocks (`hits`: only those seen at least that often)."""
        with self.lock:
            return [(v["x"], v["y"]) for v in self.vials if v["hits"] >= max(hits, self.c["confirm_hits"])]

    def relocalize(self, obs, pose, p2w, edge=None):
        """Correct the odometry pose from vials seen again after a move -> new (x, y, heading), or None.

        A dead-reckoning error shifts ALL remembered vials together, so two or more of them seen again show how far
        the pose is off. That also bounds the vials still out of view: what remains uncertain about them is what
        built up between their last sighting and that of the ones just seen, plus the error of this fix. Without it
        the robot was ~6 cm off after one pick, and vials beside it grew too uncertain to drive past (2026-12-22).
        Nothing is changed unless the vials match one to one and fit. `edge` = the robot's (heading, y, deg error, cm
        error) measured from the plate's front edge, whose place is known: it keeps the map from turning along with its own errors."""
        if not self.c["enabled"] or p2w is None or getattr(p2w, "H", None) is None:
            return None
        if self.moved_t <= self.fix_t:
            return None                                  # not moved since the last fix
        seen = []
        for b in obs.get("bottles", []):
            xy = self.locate(b.get("box"), pose, p2w)
            if xy is not None and float(b["box"][3]) < self.frame_wh[1] - 3:
                xc, yc = self._to_chassis(pose, *xy)
                if math.hypot(xc, yc) <= 100.0:
                    seen.append((xy, (xc, yc)))
        with self.lock:
            vs = [v for v in self.vials if v["hits"] >= 4 and not self._behind_plate(v)]
            if self.moves[0] > 0.0 and seen and vs:
                # vials where the odometry says they should be = the robot really moved (used by the stuck check: far
                # from everything the picture hardly changes, which paused the mission as "wheels stuck")
                off = [min(math.hypot(v["x"] - xy[0], v["y"] - xy[1]) for v in vs) for xy, _ in seen]
                go, total, miss = self.moves
                total, miss = total + go, miss + sorted(off)[len(off) // 2]
                self.moves = [0.0, total, miss]
                if total >= 6.0:                         # (single pulses near a target are only ~3 cm)
                    if miss <= 0.4 * total:
                        self.moved_ok_t = time.time()
                    self.moves = [0.0, 0.0, 0.0]
            pairs, used = [], set()
            for xy, ch in seen:
                ds = sorted(((math.hypot(v["x"] - xy[0], v["y"] - xy[1]), i) for i, v in enumerate(vs)))
                if not ds or ds[0][0] > 11.0 or (len(ds) > 1 and ds[1][0] < 1.6 * ds[0][0] + 2.0):
                    continue                             # nothing near, or it could be either of two vials
                if ds[0][1] in used:
                    return None
                used.add(ds[0][1])
                pairs.append((vs[ds[0][1]], ch))
            est = self._estimate_pose(pose, pairs, edge)
            if est is None:
                return None
            (x, y, h), self.p_cm, self.p_deg, pairs = est
            # wheels turning on the spot would show here: every fix would take back much of the drive just made
            go = math.hypot(*self.mv)
            if go > 0.5:
                self.mv_sum[0] += go
                self.mv_sum[1] += ((x - pose[0]) * self.mv[0] + (y - pose[1]) * self.mv[1]) / go
                self.mv = [0.0, 0.0]
                if self.mv_sum[0] >= 6.0:
                    if self.mv_sum[1] >= -0.15 * self.mv_sum[0]:
                        self.moved_ok_t = time.time()
                    self.mv_sum = [0.0, 0.0]
            # A remembered vial does not move: in the map it is as good as the sighting that put it there ("pe": the
            # pose error at that moment). What the dead reckoning added since is replaced by the error of this fix.
            left_deg, left_cm = 2.0 * math.sqrt(self.p_deg), 2.0 * math.sqrt(self.p_cm)
            ref = min([v.get("pe", 40.0) for v, _ in pairs] or [left_cm])
            ids = {id(v) for v, _ in pairs}
            for v in self.vials:
                if id(v) not in ids:
                    v["ua"] = min(v.get("ua", 0.0), left_deg)
                    v["ur"] = min(v.get("ur", 0.0), self.c["sight_unc_cm"] + math.sqrt(
                        v.get("pe", 40.0) ** 2 + ref ** 2 + left_cm ** 2))     # independent errors
            self.fix_t = time.time()
            self.dx_cm, self.dh_deg = max(1.0, 2.0 * self.sx_cm), max(1.0, left_deg)
            return float(x), float(y), float(h % 360.0)

    def _estimate_pose(self, pose, pairs, edge=None):
        """Best pose from dead reckoning (with its own uncertainty) and the matched vials. -> (pose, variance cm^2,
        variance deg^2, pairs used) or None. The camera measures a vial's direction well (~0.5 deg) and its distance
        poorly (2-3 cm, always a little too far), so the two are weighed separately: treated alike, two vials behind
        each other gave headings 4-5 deg off (Webots, 2026-12-22)."""
        cam = self.c["base_axis_ahead_cm"] + self.cam_y
        prior = np.diag([1.0 / max(self.p_cm, 0.25)] * 2 + [1.0 / math.radians(math.sqrt(max(self.p_deg, 0.25))) ** 2])
        p0 = np.array([pose[0], pose[1], math.radians(pose[2])])
        use = list(pairs)
        if edge is not None and (abs((edge[0] - pose[2] + 180.0) % 360.0 - 180.0) > 10.0 or abs(edge[1] - pose[1]) > 10.0):
            edge = None                                      # too far from the expected edge: something else dark
        while use or edge is not None:
            q = p0.copy()
            for _ in range(6):
                H, g = prior.copy(), prior @ (p0 - q)
                worst = (0.0, None)
                if edge is not None:
                    eh = math.radians((edge[0] - math.degrees(q[2]) + 180.0) % 360.0 - 180.0)
                    for i, e, sd in ((2, eh, math.radians(edge[2])), (1, edge[1] - q[1], edge[3])):
                        H[i, i] += 1.0 / sd ** 2
                        g[i] += e / sd ** 2
                c, s = math.cos(q[2]), math.sin(q[2])
                for k, (v, (zx, zy)) in enumerate(use):
                    dx, dy = v["x"] - q[0], v["y"] - q[1]
                    px, py = dx * c - dy * s, dx * s + dy * c
                    J = np.array([[-c, s, -dx * s - dy * c], [-s, -c, dx * c - dy * s]])
                    d = math.hypot(zx, zy - cam)
                    ray = np.array([zx, zy - cam]) / max(d, 1e-6)
                    R = np.array([[ray[1], -ray[0]], ray])       # sideways, along the ray
                    e = R @ np.array([zx - px, zy - py])
                    sd = np.array([math.hypot(0.4 + 0.01 * d, 0.8), math.hypot(2.5, 0.01 * d)])
                    A = R @ J / sd[:, None]
                    H += A.T @ A
                    g += A.T @ (e / sd)
                    z = float(np.abs(e / sd).max())
                    worst = max(worst, (z, k), key=lambda t: t[0])
                q = q + np.linalg.solve(H, g)
            if worst[0] <= 3.0 or not use:
                break
            use.pop(worst[1])                                # a mismatch: without it
        if (not use and edge is None) or len(use) * 3 < len(pairs) * 2:
            return None
        h = math.degrees(q[2])
        if math.hypot(q[0] - pose[0], q[1] - pose[1]) > 15.0 or abs(h - pose[2]) > 15.0:
            return None
        C = np.linalg.inv(H)
        self.sx_cm = math.sqrt(float(C[0, 0]))
        # (never surer than this: errors of the same vials seen again and again do not average out)
        return ((float(q[0]), float(q[1]), h % 360.0), max(1.0, float(C[0, 0] + C[1, 1]) / 2.0),
                max(0.25 if edge is not None else 1.0, math.degrees(math.sqrt(C[2, 2])) ** 2), use)

    def relocalize_plate(self, dots, pose, row, hidden=(), holding=False, known=()):
        """Correct the pose from the plate's front-row dots in view: `dots` = chassis-frame (x, y), `row` = their known
        odometry points (desk_route.py), `hidden` = those with a vial on them, `holding`: a vial in the carry
        pose hides what is ahead to the right. -> new pose or None.

        The dots are 10 cm apart and look alike, so the fix could be one dot off. Each shift is tried: under the right
        one every dot that should be in view is there and none is beyond the end of the row (the lanes are at the
        plate's ends, so an end dot is in view). If more than one shift fits, the nearest is taken, and only while the
        possible sideways drift is under half a pitch. Two frames in a row must agree.
        `known`: the odometry point of each dot, once the numbers printed beside them were read. Then there is nothing to
        guess; one dot is enough to move it, not to turn it. A correction of more than KNOWN_MAX_CM sideways is not
        believed: the robot is never that lost, and misread numbers (700 for 706) were 40 to 80 cm off."""
        if len(dots) < (1 if known else 2) or not row or self.moved_t <= self.plate_t:
            return None
        row = sorted(row)
        if known:
            f = self._fit_known(dots, pose, known)
            return self._agreed([f] if f is not None and abs(f[0] - pose[0]) <= KNOWN_MAX_CM else [])
        fits = []
        near = min(d[1] for d in dots) <= 50.0           # farther off, single dots are missed: an end proves nothing
        for k in ((-1, 0, 1) if near else (0,)):
            f = self._fit_dots(dots, pose, row, k, hidden if near else row, holding)
            if f is not None and abs(f[0] - pose[0]) <= (7.0 if near else 4.0) and (near or self.dx_cm <= 4.5):
                fits.append(f)
        if len(fits) > 1:
            fits = [min(fits, key=lambda f: abs(f[0] - pose[0]))]
            if self.dx_cm > 4.5 or abs(fits[0][0] - pose[0]) > 4.5:
                fits = []
        return self._agreed(fits)

    def _agreed(self, fits):
        """The pose in `fits`, once two frames in a row agree on it."""
        last, self.dot_fix = self.dot_fix, (self.moved_t, fits[0]) if fits else None
        if not fits or last is None or last[0] != self.moved_t or math.hypot(last[1][0] - fits[0][0],
                                                                             last[1][1] - fits[0][1]) > 1.5:
            return None
        with self.lock:
            self.fix_t = self.plate_t = time.time()
            self.mv = [0.0, 0.0]
            self.p_deg, self.p_cm = 1.0, 1.0
            self.dx_cm, self.dh_deg = 1.5, 1.5
            # remembered vials: how well they were mapped, and how well the map's frame fits the desk (3 cm)
            for v in self.vials:
                v["ua"] = min(v.get("ua", 0.0), 2.0)
                v["ur"] = min(v.get("ur", 0.0), self.c["sight_unc_cm"] + math.hypot(v.get("pe", 40.0), 3.0))
        return fits[0]

    def off_by(self, dx, dy, placed=()):
        """The pose was (dx, dy) wrong and has been put right. A support rod of the plate, known by its place, was then
        seen that far from it and mapped as a vial; it shut the way home (Webots, 2026-12-31). Drop such entries, but
        never one at `placed`: a vial set down by the robot."""
        if self.is_rod is None:
            return
        with self.lock:
            self.vials = [v for v in self.vials if not self.is_rod(v["x"] + dx, v["y"] + dy, 0.0)
                          or any(math.hypot(v["x"] - q[0], v["y"] - q[1]) < 4.0 for q in placed)]

    def _fit_known(self, dots, pose, known):
        if len(dots) == 1:
            o = self._to_odom(pose, *dots[0])
            return pose[0] + known[0][0] - o[0], pose[1] + known[0][1] - o[1], pose[2] % 360.0
        return self._fit_pairs(list(zip(known, dots)), pose)

    def _fit_dots(self, dots, pose, row, k, hidden, holding):
        pairs = []
        for d in dots:
            o = self._to_odom(pose, *d)
            i = min(range(len(row)), key=lambda i: abs(row[i][0] - o[0])) + k
            if not 0 <= i < len(row) or abs(row[i][1] - o[1]) > 25.0:
                return None
            pairs.append((row[i], d))
        if len({n for n, _ in pairs}) != len(pairs):
            return None
        fit = self._fit_pairs(pairs, pose)
        if fit is None:
            return None
        x, y, fit = fit
        got = {n for n, _ in pairs}
        far = max(d[1] for d in dots) + 3.0
        cam = self.c["base_axis_ahead_cm"] + self.cam_y
        for n in row:
            if n in got or any(abs(n[0] - q[0]) < 1.0 for q in hidden):
                continue
            xc, yc = self._to_chassis((x, y, fit), *n)
            if holding and xc > 2.0:
                continue
            if 26.0 < yc < far and abs(math.degrees(math.atan2(xc, yc - cam))) < 24.0:
                return None                              # this dot would be in view, but it is not there
        return x, y, fit

    @staticmethod
    def _fit_pairs(pairs, pose):
        """The pose that puts the dots seen on their known points, or None if they do not fit."""
        m, s = np.array([n for n, _ in pairs], float), np.array([d for _, d in pairs], float)
        mc, sc = m.mean(0), s.mean(0)
        dm, dd = m - mc, s - sc
        fit = math.degrees(math.atan2(float((dm[:, 0] * dd[:, 1] - dm[:, 1] * dd[:, 0]).sum()),
                                      float((dm * dd).sum())))
        f = math.radians(fit)
        res = dm - np.stack([dd[:, 0] * math.cos(f) + dd[:, 1] * math.sin(f),
                             -dd[:, 0] * math.sin(f) + dd[:, 1] * math.cos(f)], 1)
        if float(np.hypot(res[:, 0], res[:, 1]).max()) > 1.5 or abs((fit - pose[2] + 180.0) % 360.0 - 180.0) > 12.0:
            return None
        x = float(mc[0] - (sc[0] * math.cos(f) + sc[1] * math.sin(f)))
        y = float(mc[1] - (-sc[0] * math.sin(f) + sc[1] * math.cos(f)))
        return x, y, fit % 360.0

    def locate(self, box, pose, p2w, raw=False):
        """Odometry position (cm) of the axis of the vial in detection box `box`, or None. The box bottom-centre
        goes through the floor homography and is moved one vial radius farther away (the axis, not the front).
        `raw`: without the box_bottom_frac correction."""
        if not box or p2w is None or getattr(p2w, "H", None) is None:
            return None
        x1, _, x2, y2 = box
        try:
            ax, ay = p2w.map((x1 + x2) / 2.0, float(y2))
            if ay <= 0 or not self._standing_size(box, ax, ay, p2w):      # (judged on the box as detected)
                return None
            # the detector's box ends a little above the vial's base (box_bottom_frac of its height), which put vials
            # 2-2.5 cm too far away; not for a box cut off by the picture's edge
            if not raw and float(y2) < self.frame_wh[1] - 3:
                ax, ay = p2w.map((x1 + x2) / 2.0, float(y2) + self.c["box_bottom_frac"] * (float(y2) - float(box[1])))
        except Exception:
            return None
        dist = math.hypot(ax, ay)
        if ay <= 0 or dist < 1e-6:
            return None
        ax, ay = ax * (dist + self.r) / dist, ay * (dist + self.r) / dist
        return self._to_odom(pose, ax, ay + self.c["base_axis_ahead_cm"])

    def _standing_size(self, box, ax, ay, p2w, slack=1.7):
        """Is the box about the size of a vial STANDING on the desk at (ax, ay)? A vial held up in the gripper (while
        it is lifted after a pick) has its bottom edge high in the picture, so the floor homography puts it far
        away - where a real vial would look much smaller. Those sightings made phantom vials that blocked the
        drive to the plate (Webots, 2026-12-21). Too-small boxes are kept (a vial partly hidden is still a vial)."""
        if self.vial_h >= self.cam_h:
            return True
        k = self.cam_h / (self.cam_h - self.vial_h)      # the vial's top lies on the ray through this floor point
        tx, ty = ax * k, self.cam_y + (ay - self.cam_y) * k
        try:
            q = np.linalg.inv(p2w.H) @ np.array([tx, ty, 1.0])
        except Exception:
            return True
        if abs(q[2]) < 1e-9:
            return True
        v_top = q[1] / q[2]
        expected = float(box[3]) - v_top
        return expected <= 0 or (float(box[3]) - float(box[1])) <= slack * expected

    def reach_blocker(self, pose, target_xy, stop_cm):
        """Can the robot reach the vial at odometry `target_xy` by turning to face it and driving straight until
        its bumper is `stop_cm` from the vial's surface? -> None if the swept path keeps the clearance from every
        other mapped vial, else the blocking vial's chassis-frame position (cm, before the turn).

        The vial grid in Webots has 22 cm gaps between neighbours and the robot is 21.4 cm wide: a back-row vial
        cannot be reached through the front row. The keep-out refuses that drive anyway; this lets the mission
        choose a vial it can reach instead of trying (and asking for a detour the keep-out also refuses)."""
        c = self.c
        if not c["enabled"] or target_xy is None:
            return None
        tx, ty = self._to_chassis(pose, *target_xy)
        dist = math.hypot(tx, ty)
        if dist < 1e-6:
            return None
        face = math.atan2(tx, ty)                         # turn right by `face` to look at the target
        cf, sf = math.cos(face), math.sin(face)
        end_front = dist - self.r - stop_cm               # bumper position along the path at the pick
        with self.lock:
            vials = [(v, self.unc_cm(v, pose)) for v in self.vials
                     if v["hits"] >= c["confirm_hits"] and not self._behind_plate(v)]
        for v, unc in vials:
            if math.hypot(v["x"] - target_xy[0], v["y"] - target_xy[1]) <= c["merge_cm"] + unc:
                continue                                  # the target itself
            xc, yc = self._to_chassis(pose, v["x"], v["y"])
            # into the frame of the robot after it has turned to face the target (+y toward the target)
            px, py = xc * cf - yc * sf, xc * sf + yc * cf
            need = self.r + c["clearance_cm"] + max(0.0, v.get("ur", 0.0) - c["sight_unc_cm"])
            if abs(px) < c["half_width_cm"] + need and -c["rear_cm"] - need < py < max(end_front, c["front_cm"]) + need:
                return (round(xc, 1), round(yc, 1))
        return None

    def _in_view(self, Hinv, pose, v):
        """Is the vial well inside the front camera's view (so it should be detected)? With an uncertain position,
        every point it may be at must be in view."""
        u = self.unc_cm(v, pose)
        if u > self.c["merge_cm"]:
            xc, yc = self._to_chassis(pose, v["x"], v["y"])
            pts = [(xc + dx, yc + dy) for dx, dy in ((0, 0), (u, 0), (-u, 0), (0, u), (0, -u))]
            return all(self._pt_in_view(Hinv, x, y) for x, y in pts)
        return self._pt_in_view(Hinv, *self._to_chassis(pose, v["x"], v["y"]))

    def unc_cm(self, v, pose):
        """Position uncertainty of a remembered vial in cm (bearing part at its distance + distance part)."""
        xc, yc = self._to_chassis(pose, v["x"], v["y"])
        return v.get("ur", 0.0) + math.hypot(xc, yc) * math.radians(min(v.get("ua", 0.0), 90.0))

    def moved(self, pose_before, direction, amount):
        """The robot moved (odometry `amount`: degrees for a turn, cm otherwise): grow every vial's uncertainty."""
        c = self.c
        with self.lock:
            self.moved_t = time.time()
            if direction in ("left", "right"):
                self.dh_deg += 0.06 * abs(amount)
            else:
                self.moves[0] += abs(amount)
                go = -amount if direction == "back" else amount
                self.mv = [self.mv[0] + go * math.sin(math.radians(pose_before[2])),
                           self.mv[1] + go * math.cos(math.radians(pose_before[2]))]
                h = math.radians(pose_before[2])
                self.dx_cm += abs(amount) * (0.05 * abs(math.sin(h)) + math.radians(self.dh_deg) * abs(math.cos(h)))
            if direction in ("left", "right"):
                self.p_deg += (0.06 * abs(amount)) ** 2 + 4.0
                self.p_cm += 1.0
            else:
                self.p_cm += (0.06 * abs(amount)) ** 2 + (math.radians(math.sqrt(self.p_deg)) * abs(amount)) ** 2
            for v in self.vials:
                ua, ur = v.get("ua", 0.0), v.get("ur", 0.0)
                if direction in ("left", "right"):
                    ua = max(ua + c["unc_turn_frac"] * abs(amount), c["unc_turn_min_deg"])
                    cap = max(ur, c["sight_unc_cm"] + c["unc_turn_shift_max_cm"])
                    ur = min(ur + c["unc_turn_shift_cm_per_deg"] * abs(amount), cap)
                else:                      # a straight move after a heading error shifts the vial sideways too
                    ur += (c["unc_move_frac"] + math.radians(min(ua, 90.0))) * abs(amount)
                v["ua"], v["ur"] = min(c["unc_max_deg"], ua), min(c["unc_max_cm"], ur)

    def frames_since(self, t):
        return sum(1 for ts in self.obs_times if ts > t)

    def _pt_in_view(self, Hinv, xc, yc):
        ax, ay = xc, yc - self.c["base_axis_ahead_cm"]
        dist = math.hypot(ax, ay)
        if ay <= 0 or dist < 1e-6:
            return False
        ax, ay = ax * (dist - self.r) / dist, ay * (dist - self.r) / dist
        p = Hinv @ np.array([ax, ay, 1.0])
        if p[2] <= 0:
            return False
        u, w = p[0] / p[2], p[1] / p[2]
        W, H = self.frame_wh
        return 0.08 * W < u < 0.92 * W and 0.1 * H < w < 0.92 * H

    def occupied(self, pose, target_xy, radius_cm):
        """Is a mapped vial within radius_cm of arm-frame point target_xy? Uncertainty as in check(): a heading
        error turns a remembered vial round the robot at the same distance (anywhere within +-ua deg), and the
        distance part ur widens the radius."""
        if target_xy is None:
            return False
        sx, sy = float(target_xy[0]), float(target_xy[1]) + self.c["base_axis_ahead_cm"]
        with self.lock:
            vials = [self._to_chassis(pose, v["x"], v["y"]) + (v.get("ua", 0.0), v.get("ur", 0.0))
                     for v in self.vials if v["hits"] >= self.c["confirm_hits"]]
        for vx0, vy0, ua, ur in vials:
            n = max(1, int(math.ceil(2 * ua / 2.0)) + 1) if ua > 0.5 else 1
            for i in range(n):
                b = math.radians(-ua + 2 * ua * i / (n - 1)) if n > 1 else 0.0
                vx, vy = vx0 * math.cos(b) - vy0 * math.sin(b), vx0 * math.sin(b) + vy0 * math.cos(b)
                if math.hypot(vx - sx, vy - sy) <= radius_cm + ur:
                    return True
        return False

    def picked(self, pose, target_xy):
        """The vial at arm-frame target (x, y) cm was lifted: it moves with the robot now."""
        if target_xy is None:
            return
        xo, yo = self._to_odom(pose, float(target_xy[0]), float(target_xy[1]) + self.c["base_axis_ahead_cm"])
        with self.lock:
            near = [v for v in self.vials if math.hypot(v["x"] - xo, v["y"] - yo) <= self.c["merge_cm"]]
            for v in near:
                self.vials.remove(v)

    def placed(self, pose, target_xy):
        """A vial was set down at arm-frame target (x, y): it blocks from now on."""
        if target_xy is None:
            return
        xo, yo = self._to_odom(pose, float(target_xy[0]), float(target_xy[1]) + self.c["base_axis_ahead_cm"])
        with self.lock:
            # "pe" as for a seen vial: without it the uncertainty of a delivered vial grew to 20-40 cm with the driving
            # after it, and it stopped the robot 50 cm short of the plate with the next one (Webots, 2026-12-22)
            self.vials.append({"x": xo, "y": yo, "hits": self.c["confirm_hits"], "seen_t": time.time(), "miss": 0,
                               "ua": 0.0, "ur": self.c["sight_unc_cm"],
                               "pe": max(2.0, self._pose_err(math.hypot(xo - pose[0], yo - pose[1])))})

    def clear(self):
        with self.lock:
            self.vials = []

    def forget_unseen(self, fresh_s=1.5):
        """Drop every remembered vial the front camera has not sighted in the last fresh_s seconds (vials in view
        are re-sighted every frame, so they stay and keep blocking). Only on a person's request in MANUAL mode:
        a vial behind the robot is never re-sighted, so its uncertainty only grows and in the end blocks turning
        and reversing (2026-12-21). -> list of the dropped vials (odometry x, y cm)."""
        now = time.time()
        with self.lock:
            keep = [v for v in self.vials if now - v["seen_t"] <= fresh_s]
            dropped = [(round(v["x"], 1), round(v["y"], 1)) for v in self.vials
                       if v not in keep and v["hits"] >= self.c["confirm_hits"]]
            self.vials = keep
        return dropped

    def snapshot(self, pose=None):
        with self.lock:
            out = []
            for v in self.vials:
                if v["hits"] < self.c["confirm_hits"]:
                    continue
                e = {"x_cm": round(v["x"], 1), "y_cm": round(v["y"], 1), "hits": v["hits"],
                     "unc_deg": round(v.get("ua", 0.0), 1), "unc_cm": round(v.get("ur", 0.0), 1)}
                if pose is not None:
                    xc, yc = self._to_chassis(pose, v["x"], v["y"])
                    e["robot_cm"] = [round(xc, 1), round(yc, 1)]
                out.append(e)
            return out

    # ------------------------------------------------------------------ motion check
    def _gap(self, xc, yc):
        """Distance from point (chassis frame) to the footprint rectangle; negative inside."""
        c = self.c
        dx = abs(xc) - c["half_width_cm"]
        dy = yc - c["front_cm"] if yc > 0 else -c["rear_cm"] - yc
        if dx <= 0 and dy <= 0:
            return max(dx, dy)
        return math.hypot(max(dx, 0.0), max(dy, 0.0))

    def check(self, direction, ms, speed, pose, approach=False):
        """-> (ok, ms_allowed, reason). ms_allowed may be shorter than ms (stop before the vial)."""
        c, d = self.c, self.d
        if not c["enabled"]:
            return True, ms, ""
        with self.lock:
            vials = [self._to_chassis(pose, v["x"], v["y"]) + (v.get("ua", 0.0), v.get("ur", 0.0))
                     for v in self.vials if v["hits"] >= c["confirm_hits"] and not self._behind_plate(v)]
        if not vials:
            return True, ms, ""
        turn = direction in ("left", "right")
        if turn:
            scale = speed / d["turn_speed"]
            total = turn_deg(d, ms) * scale * (1.0 + c["turn_err_frac"]) + c["overrun_deg"]
            step, sign = 1.0, (1 if direction == "right" else -1)
        else:
            rate = d["forward_cm_per_s"] * speed / d["speed"]
            total = rate * ms / 1000.0 + c["overrun_cm"]
            step, sign = 0.25, (1 if direction == "forward" else -1)
        safe = total
        culprit = None
        for vx0, vy0, ua, ur in vials:
            # a pivot drifts: grow the clearance for turns by the measured wander of the chassis centre; a vial
            # not seen since the last moves may be up to ur farther in, and anywhere within +-ua deg around us
            # (the clearance already covers a fresh sighting's error: only what has built up since widens it)
            ur = max(0.0, ur - c["sight_unc_cm"])
            need = self.r + c["clearance_cm"] + ur + (c["turn_drift_cm"] if turn else 0.0)
            n = max(1, int(math.ceil(2 * ua / 5.0)) + 1) if ua > 0.5 else 1
            for i in range(n):
                b = math.radians(-ua + 2 * ua * i / (n - 1)) if n > 1 else 0.0
                vx, vy = vx0 * math.cos(b) - vy0 * math.sin(b), vx0 * math.sin(b) + vy0 * math.cos(b)
                prev = self._gap(vx, vy)
                s = 0.0
                while s < min(total, safe + step):
                    s = min(total, s + step)
                    if turn:
                        a = math.radians(sign * s)               # robot turns by a: the vial turns by -a in its frame
                        px, py = vx * math.cos(a) - vy * math.sin(a), vx * math.sin(a) + vy * math.cos(a)
                    else:
                        px, py = vx, vy - sign * s
                    g = self._gap(px, py)
                    if g < need and g < prev - 1e-6:             # entering the clearance, or getting closer inside it
                        if s - step < safe:
                            safe, culprit = s - step, (vx0, vy0, self._gap(vx0, vy0) - ur)
                        break
                    prev = g
        if culprit is None:
            return True, ms, ""
        vx, vy, gap = culprit
        where = f"{abs(vx):.0f} cm {'right' if vx >= 0 else 'left'}, {abs(vy):.0f} cm {'ahead' if vy >= 0 else 'behind'}"
        allowed = (safe - c["overrun_deg"]) / (1.0 + c["turn_err_frac"]) if turn else safe - c["overrun_cm"]
        if turn:
            ms_ok = int(turn_ms(d, allowed / scale)) if allowed > 0 else 0
        else:
            rate = d["forward_cm_per_s"] * speed / d["speed"]
            ms_ok = int(allowed / rate * 1000.0)
        if allowed < (c["min_turn_deg"] if turn else c["min_move_cm"]):
            self.last_refusal = {"t": time.time(), "direction": direction, "vial_robot_cm": [round(vx, 1), round(vy, 1)]}
            return False, 0, f"vial {where} ({max(gap - self.r, 0.0):.1f} cm from the robot)"
        return True, min(ms, ms_ok), f"shortened: vial {where}"
