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
    "map_fresh_s": 2.5,               # AUTO pulses wait this long for a map frame taken since the last stop
    "min_move_cm": 0.5,
    "min_turn_deg": 2.0,
    "merge_cm": 5.0,                  # sightings closer than this are the same vial
    "confirm_hits": 2,                # sightings before a new vial blocks (single false detections are ignored)
    "unconfirmed_s": 3.0,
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
        self.vials = []                                  # dicts: x, y (odometry cm), hits, seen_t, miss
        self.lock = threading.Lock()
        self.last_refusal = None
        self.last_obs_t = 0.0                            # when the map last took a front-camera frame
        self.obs_times = []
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
        self.obs_times = (self.obs_times + [now])[-3:]
        self.last_obs_t = now
        seen = []
        # vials AND unrecognised objects ("ood": the embedder demoted some real vials in Webots): anything on the
        # desk is kept clear of
        for b in list(obs.get("bottles", [])) + list(obs.get("ood", [])):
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
                    # a drifted memory snaps to the new sighting; a fresh one is averaged
                    k = min(best["hits"], 4) if unc[id(best)] <= 2 * self.c["sight_unc_cm"] else 0
                    best["x"], best["y"] = (best["x"] * k + sx) / (k + 1), (best["y"] * k + sy) / (k + 1)
                    best["hits"] += 1
                    best["seen_t"], best["miss"] = now, 0
                    best["ua"], best["ur"] = 0.0, self.c["sight_unc_cm"]
                    matched.add(id(best))
                else:
                    v = {"x": sx, "y": sy, "hits": 1, "seen_t": now, "miss": 0, "ua": 0.0, "ur": self.c["sight_unc_cm"]}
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
            self.vials = keep

    def locate(self, box, pose, p2w):
        """Odometry position (cm) of the axis of the vial in detection box `box`, or None. The box bottom-centre
        goes through the floor homography and is moved one vial radius farther away (the axis, not the front)."""
        if not box or p2w is None or getattr(p2w, "H", None) is None:
            return None
        x1, _, x2, y2 = box
        try:
            ax, ay = p2w.map((x1 + x2) / 2.0, float(y2))
        except Exception:
            return None
        dist = math.hypot(ax, ay)
        if ay <= 0 or dist < 1e-6:
            return None
        if not self._standing_size(box, ax, ay, p2w):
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
            self.vials.append({"x": xo, "y": yo, "hits": self.c["confirm_hits"], "seen_t": time.time(), "miss": 0,
                               "ua": 0.0, "ur": self.c["sight_unc_cm"]})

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
