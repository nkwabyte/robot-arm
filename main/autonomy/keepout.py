"""Vial keep-out: refuse or shorten any drive that would bring the robot within a clearance of a vial.

The HC-SR04 only sees a vial almost dead ahead: in the Webots stress test the robot drove into vials standing 3 cm
or more off its centre line (the bumper is 21 cm wide). The proximity sensors look down (edge) or are inductive (P5),
so nothing on the robot protects the rest of the bumper or the sides. The vials hold hazardous chemicals, so the
software keeps its own map:

  * every front-camera frame: each detected vial's floor position (box bottom-centre through the floor homography,
    moved one radius farther to the vial axis) goes into the odometry frame (Navigator pose), merged with earlier
    sightings. Vials stay in the map when they leave the camera's view (the camera cannot see the last ~13 cm in
    front of the bumper), and are dropped only after being missed repeatedly while plainly in view, or when picked.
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

DEFAULTS = {
    "enabled": True,
    "clearance_cm": 3.0,              # robot footprint <-> vial surface, any direction (the pick target too)
    "half_width_cm": 10.7,            # chassis footprint incl. bumper and sensor outriggers (Fusion model)
    "front_cm": 10.7,
    "rear_cm": 10.7,
    "base_axis_ahead_cm": 6.2,
    "overrun_cm": 1.5,                # ramp-down / coasting past the commanded distance
    "overrun_deg": 5.0,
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
        seen = []
        # vials AND unrecognised objects ("ood": the embedder demoted some real vials in Webots): anything on the
        # desk is kept clear of
        for b in list(obs.get("bottles", [])) + list(obs.get("ood", [])):
            if not b.get("box"):
                continue
            x1, _, x2, y2 = b["box"]
            try:
                ax, ay = p2w.map((x1 + x2) / 2.0, float(y2))
            except Exception:
                continue
            dist = math.hypot(ax, ay)
            if ay <= 0 or dist < 1e-6:
                continue
            ax, ay = ax * (dist + self.r) / dist, ay * (dist + self.r) / dist
            seen.append(self._to_odom(pose, ax, ay + self.c["base_axis_ahead_cm"]))
        with self.lock:
            matched = set()
            for sx, sy in seen:
                best = min(self.vials, key=lambda v: math.hypot(v["x"] - sx, v["y"] - sy), default=None)
                if best is not None and math.hypot(best["x"] - sx, best["y"] - sy) <= self.c["merge_cm"]:
                    k = min(best["hits"], 4)
                    best["x"], best["y"] = (best["x"] * k + sx) / (k + 1), (best["y"] * k + sy) / (k + 1)
                    best["hits"] += 1
                    best["seen_t"], best["miss"] = now, 0
                    matched.add(id(best))
                else:
                    v = {"x": sx, "y": sy, "hits": 1, "seen_t": now, "miss": 0}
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

    def _in_view(self, Hinv, pose, v):
        """Is the vial's nearest floor point well inside the front camera's view (so it should be detected)?"""
        xc, yc = self._to_chassis(pose, v["x"], v["y"])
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
            self.vials.append({"x": xo, "y": yo, "hits": self.c["confirm_hits"], "seen_t": time.time(), "miss": 0})

    def clear(self):
        with self.lock:
            self.vials = []

    def snapshot(self, pose=None):
        with self.lock:
            out = []
            for v in self.vials:
                if v["hits"] < self.c["confirm_hits"]:
                    continue
                e = {"x_cm": round(v["x"], 1), "y_cm": round(v["y"], 1), "hits": v["hits"]}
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
            vials = [self._to_chassis(pose, v["x"], v["y"]) for v in self.vials if v["hits"] >= c["confirm_hits"]]
        if not vials:
            return True, ms, ""
        turn = direction in ("left", "right")
        if turn:
            rate = d["turn_deg_per_s"] * speed / d["turn_speed"]
            total = rate * ms / 1000.0 + c["overrun_deg"]
            step, sign = 1.0, (1 if direction == "right" else -1)
        else:
            rate = d["forward_cm_per_s"] * speed / d["speed"]
            total = rate * ms / 1000.0 + c["overrun_cm"]
            step, sign = 0.25, (1 if direction == "forward" else -1)
        safe = total
        culprit = None
        for vx, vy in vials:
            need = self.r + c["clearance_cm"]
            prev = self._gap(vx, vy)
            s = 0.0
            while s < total:
                s = min(total, s + step)
                if turn:
                    a = math.radians(sign * s)                   # robot turns by a: the vial turns by -a in its frame
                    px, py = vx * math.cos(a) - vy * math.sin(a), vx * math.sin(a) + vy * math.cos(a)
                else:
                    px, py = vx, vy - sign * s
                g = self._gap(px, py)
                if g < need and g < prev - 1e-6:                 # entering the clearance, or getting closer inside it
                    if s - step < safe:
                        safe, culprit = s - step, (vx, vy, prev)
                    break
                prev = g
        if culprit is None:
            return True, ms, ""
        vx, vy, gap = culprit
        where = f"{abs(vx):.0f} cm {'right' if vx >= 0 else 'left'}, {abs(vy):.0f} cm {'ahead' if vy >= 0 else 'behind'}"
        allowed = safe - (c["overrun_deg"] if turn else c["overrun_cm"])
        if allowed < (c["min_turn_deg"] if turn else c["min_move_cm"]):
            self.last_refusal = {"t": time.time(), "direction": direction, "vial_robot_cm": [round(vx, 1), round(vy, 1)]}
            return False, 0, f"vial {where} ({max(gap - self.r, 0.0):.1f} cm from the robot)"
        return True, int(allowed / rate * 1000.0), f"shortened: vial {where}"
