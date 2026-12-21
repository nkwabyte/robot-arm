"""Camera -> world -> inverse kinematics for the arm (base, shoulder, elbow, wrist pitch, gripper).

    frame  = camera.read()
    px, py = detect_object(frame)            # ink detector (bottle label centre)
    x, y   = PixelToWorld.map(px, py)        # homography, calibrated in the LOOK pose
    angles = inverse_kinematics(x, y, z)     # this module
    arm.move_to(angles); close gripper; move to drop; open gripper

Camera position: with the camera FIXED to the robot body (camera_on_arm = false, the default) a pixel always maps
to the same floor point, so one calibration is enough. If the camera is mounted on the arm (camera_on_arm = true)
a pixel only maps to a floor point in the pose used for calibration, so the loop first moves to `look_pose`.
Recalibrate whenever the camera is moved or bumped.

Robot frame (cm): origin on the floor directly below the base axis, +y straight ahead, +x to the right, +z up.

Geometry (MEASURE these on the real arm; the defaults are placeholders):
  base_height_cm   floor -> shoulder pivot
  shoulder_fwd_cm  base axis -> shoulder pivot, horizontally forward (0 if the shoulder sits on the axis)
  upper_arm_cm     shoulder pivot -> elbow pivot
  forearm_cm       elbow pivot -> wrist pivot (or -> point between the fingertips if there is no wrist)
  forearm_min_cm   telescoping forearm (D39): shortest elbow -> wrist length; forearm_cm is then the longest. The
                   "extend" servo (a linear servo, servo_min = fully retracted, servo_max = fully extended) sets it.
                   Each IK point uses the length that keeps every joint inside its limits with the least elbow fold
                   up to max_bend_deg (shortest first), staying at the previous length when that still works.
  upper_arm_min_cm telescoping upper arm (D40): shortest shoulder -> elbow length; upper_arm_cm is then the longest.
                   The "upper_extend" linear servo sets it. The IK keeps the upper arm fully out unless a shorter one
                   is needed to reach or to keep the elbow fold <= max_bend_deg; the folded (driving) pose retracts it.
  gripper_cm       wrist pivot -> point between the fingertips with the gripper hanging straight down
                   (0 = no wrist joint: the gripper follows the forearm)

With a wrist (gripper_cm > 0 and a "wrist" entry in arm.limits) every IK pose holds the gripper vertical, so a vial
stays upright wherever it is picked, carried or placed (D38). Without one a vial is only upright where the forearm
hangs straight down (vertical_reach).

Servo mapping (each joint: servo_deg = offset + sign * geometric_deg):
  base      geometric 0 = straight ahead, + = to the right
  shoulder  geometric 0 = upper arm horizontal, pointing forward; + = raised
  elbow     geometric 0 = forearm in line with the upper arm; + = folded down (elbow bends toward the floor)
  wrist     geometric 0 = gripper at right angles to the forearm, on its underside; + = fingertips swing forward
            (away from the elbow). Vertical gripper: wrist = elbow - shoulder (geometric degrees).
Find each offset by putting the joint at its geometric 0 with `tools/calibrate_arm.py` and reading the servo angle;
find the sign by checking which way a bigger servo angle moves it. `tools/calibrate_ik.py --check` helps.
"""
import json
import math
from pathlib import Path

import numpy as np

DEFAULT_IK = {
    "base_height_cm": 12.0,
    "shoulder_fwd_cm": 3.0,
    "upper_arm_cm": 10.5,
    "forearm_cm": 15.0,
    "gripper_cm": 0.0,                  # wrist pivot -> fingertips; 0 = no wrist joint
    "forearm_min_cm": None,             # telescoping forearm: shortest length (None = fixed forearm_cm)
    "extend": {"servo_min": 45.0, "servo_max": 135.0},   # linear servo: 1.0 ms = retracted, 2.0 ms = extended
    "upper_arm_min_cm": None,           # telescoping upper arm: shortest length (None = fixed upper_arm_cm)
    "upper_extend": {"servo_min": 45.0, "servo_max": 135.0},
    "max_bend_deg": 150.0,              # prefer forearm lengths that fold the elbow no more than this
    "base":     {"offset": 90.0, "sign": 1.0},
    "shoulder": {"offset": 90.0, "sign": -1.0},
    "elbow":    {"offset": 160.0, "sign": -1.0},
    "wrist":    {"offset": 45.0, "sign": 1.0},
    "elbow_up": True,                   # elbow above the line shoulder->target (the usual choice for picking)
    "grasp_z_cm": 3.0,                  # height of the gripper point when it closes on a bottle
    "approach_dz_cm": 6.0,              # hover this much above the grasp point first
    "place_z_cm": 0.0,
    "travel_z_cm": 25.0,                # wrist arms: fingertip height for moves across the workspace (clears
                                        # vials standing on the raised plate with a held vial)
    "path_step_cm": 0.5,                # wrist arms: straight-line moves are split into steps this long ...
    "path_speed_cm_s": 10.0,            # ... and run at this fingertip speed                  # height of the place surface above the robot's floor (raised plate: 5.5)
    "camera_on_arm": False,             # True only if the camera rides on the arm (then look_pose is used)
    "look_pose": [90, 100, 120, 35],    # arm pose for calibration and detection when camera_on_arm is True
    "drop_pose": "place_reach",         # named pose, or [x, y, z] in cm for an IK drop point
    "calibration_file": "data/ik_homography.json",
}


class Unreachable(ValueError):
    pass


def ik_config(cfg):
    out = json.loads(json.dumps(DEFAULT_IK))
    for k, v in (cfg.get("arm", {}).get("ik") or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k].update(v)
        else:
            out[k] = v
    return out


class ArmIK:
    def __init__(self, cfg):
        self.k = ik_config(cfg)
        self.limits = cfg["arm"]["limits"]
        self.has_wrist = float(self.k.get("gripper_cm", 0.0)) > 0.0 and "wrist" in self.limits
        lmin = self.k.get("forearm_min_cm")
        self.has_slide = (lmin is not None and float(lmin) < float(self.k["forearm_cm"]) and "extend" in self.limits)
        self.l_min = float(lmin) if self.has_slide else float(self.k["forearm_cm"])
        self.l_max = float(self.k["forearm_cm"])
        umin = self.k.get("upper_arm_min_cm")
        self.has_lift = (umin is not None and float(umin) < float(self.k["upper_arm_cm"])
                         and "upper_extend" in self.limits)
        self.u_min = float(umin) if self.has_lift else float(self.k["upper_arm_cm"])
        self.u_max = float(self.k["upper_arm_cm"])

    def _range(self, joint):
        return (self.l_min, self.l_max) if joint == "extend" else (self.u_min, self.u_max)

    # -------------------------------------------------------------- geometric <-> servo
    def _servo(self, joint, geo_deg):
        if joint in ("extend", "upper_extend"):                     # geo = forearm / upper arm length (cm)
            e, (lo, hi) = self.k[joint], self._range(joint)
            f = (geo_deg - lo) / max(1e-9, hi - lo)
            return e["servo_min"] + f * (e["servo_max"] - e["servo_min"])
        m = self.k[joint]
        return m["offset"] + m["sign"] * geo_deg

    def _geo(self, joint, servo_deg):
        if joint in ("extend", "upper_extend"):
            e, (lo, hi) = self.k[joint], self._range(joint)
            f = (servo_deg - e["servo_min"]) / (e["servo_max"] - e["servo_min"])
            return lo + f * (hi - lo)
        m = self.k[joint]
        return (servo_deg - m["offset"]) / m["sign"]

    def _in_limits(self, joint, a):
        lo, hi = self.limits[joint]
        return lo - 1e-6 <= a <= hi + 1e-6

    # -------------------------------------------------------------- kinematics
    def _uppers(self, prefer=None):
        """Upper arm lengths to try: prefer first, then longest -> shortest (whole cm)."""
        if not self.has_lift:
            return [self.u_max]
        n = int(round(self.u_max - self.u_min))
        out = [self.u_max - i for i in range(n + 1)]
        if prefer is not None:
            p = max(self.u_min, min(self.u_max, float(prefer)))
            out = [p] + [u for u in out if abs(u - p) > 1e-6]
        return out

    def inverse(self, x, y, z, gripper=None, forearm_cm=None, prefer_cm=None, upper_cm=None, prefer_upper_cm=None):
        """(x, y, z) cm in the robot frame -> {'base','shoulder','elbow'[, 'wrist', 'extend', 'upper_extend',
        'gripper']} servo degrees. Raises Unreachable if the point is out of reach or a joint would leave its limits.
        Telescoping forearm: forearm_cm forces a length; otherwise prefer_cm (the current length) is kept if it
        works, else the shortest length that folds the elbow no more than max_bend_deg, else the least fold.
        Telescoping upper arm: upper_cm forces a length; otherwise prefer_upper_cm, then the longest upper arm that
        gives a fold <= max_bend_deg, else the least fold."""
        lim = float(self.k.get("max_bend_deg", 150.0))
        bend = lambda a: abs(self._geo("elbow", a["elbow"]))          # noqa: E731
        why, fallback = None, []
        for L1 in ([float(upper_cm)] if upper_cm is not None else self._uppers(prefer_upper_cm)):
            try:
                a = self._inverse_l2(x, y, z, gripper, L1, forearm_cm, prefer_cm)
            except Unreachable as exc:
                why = exc
                continue
            if forearm_cm is not None or upper_cm is not None or bend(a) <= lim:
                return a
            fallback.append(a)
        if fallback:
            return min(fallback, key=bend)
        raise why or Unreachable(f"({x:.1f}, {y:.1f}, {z:.1f}) is out of reach")

    def _inverse_l2(self, x, y, z, gripper, L1, forearm_cm, prefer_cm):
        if not self.has_slide or forearm_cm is not None:
            return self._solve(x, y, z, gripper, self.l_max if forearm_cm is None else float(forearm_cm), L1)
        sols, why = [], None
        n = int(round(self.l_max - self.l_min))
        for i in range(n + 1):
            L = self.l_min + (self.l_max - self.l_min) * i / max(1, n)
            try:
                sols.append((L, self._solve(x, y, z, gripper, L, L1)))
            except Unreachable as exc:
                why = exc
        if not sols:
            raise why or Unreachable(f"({x:.1f}, {y:.1f}, {z:.1f}) is out of reach")
        bend = lambda a: abs(self._geo("elbow", a["elbow"]))          # noqa: E731
        lim = float(self.k.get("max_bend_deg", 150.0))
        if prefer_cm is not None:
            try:
                a = self._solve(x, y, z, gripper, max(self.l_min, min(self.l_max, float(prefer_cm))), L1)
                if bend(a) <= lim:
                    return a
            except Unreachable:
                pass
        ok = [a for L, a in sols if bend(a) <= lim]
        return ok[0] if ok else min((a for _, a in sols), key=bend)

    def _solve(self, x, y, z, gripper, L2, L1=None):
        k = self.k
        L1 = self.u_max if L1 is None else float(L1)
        yaw = math.degrees(math.atan2(x, y))                       # 0 = straight ahead, + right
        r = math.hypot(x, y) - k["shoulder_fwd_cm"]                 # horizontal distance from the shoulder
        zw = z + float(k["gripper_cm"]) if self.has_wrist else z    # the wrist pivot sits above the fingertips
        h = zw - k["base_height_cm"]                                # height relative to the shoulder
        d2 = r * r + h * h
        c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
        if not -1.0 <= c2 <= 1.0:
            raise Unreachable(f"({x:.1f}, {y:.1f}, {z:.1f}) is {math.sqrt(d2):.1f} cm from the shoulder; "
                              f"the arm reaches {abs(L1 - L2):.1f}-{L1 + L2:.1f} cm")
        q2 = math.acos(c2)                                          # elbow bend, 0 = straight
        if not k["elbow_up"]:
            q2 = -q2
        # shoulder elevation: angle to the target plus the correction for the bent elbow
        q1 = math.atan2(h, r) + math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
        out = {"base": self._servo("base", yaw),
               "shoulder": self._servo("shoulder", math.degrees(q1)),
               "elbow": self._servo("elbow", math.degrees(q2))}
        if self.has_wrist:
            out["wrist"] = self._servo("wrist", math.degrees(q2 - q1))   # gripper hanging straight down
        if self.has_slide:
            out["extend"] = self._servo("extend", L2)
        if self.has_lift:
            out["upper_extend"] = self._servo("upper_extend", L1)
        bad = [f"{j} {a:.0f} deg (limits {self.limits[j][0]}-{self.limits[j][1]})"
               for j, a in out.items() if not self._in_limits(j, a)]
        if bad:
            raise Unreachable(f"({x:.1f}, {y:.1f}, {z:.1f}) needs " + ", ".join(bad))
        if gripper is not None:
            out["gripper"] = gripper
        return {j: round(a, 1) if j not in ("extend", "upper_extend") else round(a, 2) for j, a in out.items()}

    def upper_of(self, angles):
        """Upper arm length (cm) in a pose: from its upper_extend angle, else the longest."""
        if self.has_lift and "upper_extend" in angles:
            return self._geo("upper_extend", angles["upper_extend"])
        return self.u_max

    def forearm_of(self, angles):
        """Forearm length (cm) in a pose: from its extend angle, else the longest."""
        if self.has_slide and "extend" in angles:
            return self._geo("extend", angles["extend"])
        return self.l_max

    def vertical_reach(self, z):
        """Horizontal distance from the base axis at which the gripper reaches height z with the forearm hanging
        straight down (a vertical vial is only gripped square there), or None. With a wrist the gripper is vertical
        everywhere, so there is no single square-grip reach: None."""
        k = self.k
        if self.has_wrist:
            return None
        s = (z - k["base_height_cm"] + k["forearm_cm"]) / k["upper_arm_cm"]
        if not -1.0 <= s <= 1.0:
            return None
        return k["shoulder_fwd_cm"] + k["upper_arm_cm"] * math.sqrt(1.0 - s * s)

    def look_above(self, x, y, cam_fwd_cm, cam_down_cm, gripper=None):
        """Servo degrees that hold the forearm level with an arm camera (cam_fwd_cm along the forearm from the elbow
        pivot, cam_down_cm below it, looking straight down) directly above floor point (x, y) cm.
        Returns (angles, camera height above the floor in cm). Raises Unreachable."""
        k = self.k
        yaw = math.degrees(math.atan2(x, y))
        c1 = (math.hypot(x, y) - k["shoulder_fwd_cm"] - cam_fwd_cm) / k["upper_arm_cm"]
        if not -1.0 <= c1 <= 1.0:
            raise Unreachable(f"camera cannot look straight down at ({x:.1f}, {y:.1f})")
        q1 = math.degrees(math.acos(c1))                            # upper arm raised; forearm level -> q2 = q1
        out = {"base": self._servo("base", yaw), "shoulder": self._servo("shoulder", q1),
               "elbow": self._servo("elbow", q1)}
        if self.has_wrist:
            out["wrist"] = self._servo("wrist", 90.0)                  # gripper pointing ahead, clear of the camera
        if self.has_slide:
            out["extend"] = self._servo("extend", self.l_max)          # camera_fwd_cm is measured fully extended
        if self.has_lift:
            out["upper_extend"] = self._servo("upper_extend", self.u_max)
        bad = [f"{j} {a:.0f} deg" for j, a in out.items() if not self._in_limits(j, a)]
        if bad:
            raise Unreachable(f"look pose above ({x:.1f}, {y:.1f}) needs " + ", ".join(bad))
        if gripper is not None:
            out["gripper"] = gripper
        cam_z = k["base_height_cm"] + k["upper_arm_cm"] * math.sin(math.radians(q1)) - cam_down_cm
        return {j: round(a, 1) for j, a in out.items()}, cam_z

    def via_travel(self, angles, x, y, hover_z, z):
        """Waypoints for a wrist arm from its current pose (servo `angles`) down onto (x, y, z): straight up to the
        travel height, across at that height, then straight down through hover_z. A held vial or the open jaws are
        never swung low across the workspace."""
        x0, y0, z0 = self.forward(angles)
        top = max(z0, hover_z, float(self.k.get("travel_z_cm", 25.0)))
        return [(x0, y0, top), (x, y, top), (x, y, hover_z), (x, y, z)]

    def line_path(self, angles, waypoints, gripper=None):
        """Servo angles that move the fingertips from the pose `angles` in straight lines through waypoints (cm),
        in steps of path_step_cm, with the gripper vertical. Raises Unreachable before anything moves.

        Telescoping forearm (D39): each straight run keeps ONE forearm length: a run that starts at the travel height
        takes the shortest length that works for all of it (fold <= max_bend_deg); a run that starts lower keeps the
        current length if it works. A length
        change is made on its own at the segment's start, in 0.5 cm slide steps with the fingertips held still, so
        the slide never moves during a descent next to a vial."""
        step = max(0.1, float(self.k.get("path_step_cm", 0.5)))
        cur = self.forward(angles)
        L, U = self.forearm_of(angles), self.upper_of(angles)
        out = []
        runs, prev, start = [], None, cur                       # collinear waypoints form one straight run
        for wp in waypoints:
            d = [w - c for c, w in zip(start, wp)]
            n = math.hypot(*d)
            u = tuple(v / n for v in d) if n > 1e-9 else None
            if runs and u is not None and prev is not None and sum(a * b for a, b in zip(u, prev)) > 0.9999:
                runs[-1].append(tuple(wp))
            else:
                runs.append([tuple(wp)])
            prev, start = (u if u is not None else prev), tuple(wp)
        for run in runs:
            here, pts = cur, []
            for wp in run:
                n = max(1, int(math.ceil(math.dist(cur, wp) / step)))
                pts += [tuple(c + (w - c) * i / n for c, w in zip(cur, wp)) for i in range(1, n + 1)]
                cur = wp
            if not (self.has_slide or self.has_lift):
                out += [self.inverse(*p, gripper) for p in pts]
                continue
            low = here[2] < float(self.k.get("travel_z_cm", 25.0)) - 0.1
            best = self._segment_length(pts, gripper, L, keep=low, U=U)
            if best is None:                                    # no single pair of lengths works: per step (rare)
                for p in pts:
                    a = self.inverse(*p, gripper, prefer_cm=L, prefer_upper_cm=U)
                    L, U = self.forearm_of(a), self.upper_of(a)
                    out.append(a)
                continue
            Us, Ls = best
            out += self._slide_steps(here, gripper, (U, L), (Us, Ls))   # fingertips held still at `here`
            out += [self.inverse(*p, gripper, forearm_cm=Ls, upper_cm=Us) for p in pts]
            L, U = Ls, Us
        return out

    def _slide_steps(self, here, gripper, frm, to):
        """Steps (0.5 cm per slide at most) from lengths frm = (upper, forearm) to `to` with the fingertips still."""
        (U, L), (Us, Ls) = frm, to
        k = int(math.ceil(max(abs(Us - U), abs(Ls - L)) / 0.5 - 1e-6))
        return [self.inverse(*here, gripper, forearm_cm=L + (Ls - L) * i / k, upper_cm=U + (Us - U) * i / k)
                for i in range(1, k + 1)]

    def slide_to(self, angles, forearm_cm, gripper=None, upper_cm=None):
        """Steps that change only the arm lengths (to forearm_cm and, if given, upper_cm; 0.5 cm each) with the
        fingertips held still. Empty without telescoping or when the lengths already match."""
        if not (self.has_slide or self.has_lift):
            return []
        U, L = self.upper_of(angles), self.forearm_of(angles)
        Us = U if upper_cm is None or not self.has_lift else float(upper_cm)
        Ls = L if not self.has_slide else float(forearm_cm)
        return self._slide_steps(self.forward(angles), gripper, (U, L), (Us, Ls))

    def _segment_length(self, pts, gripper, L, keep=True, U=None):
        """One (upper arm, forearm) length pair (cm) that reaches every point in pts. keep (a run that starts below
        the travel height, next to the vials): the current pair if it works, so no slide moves there. Otherwise:
        the longest upper arm with the shortest forearm whose folds stay <= max_bend_deg, else the closest
        workable pair. None if none works."""
        lim = float(self.k.get("max_bend_deg", 150.0))
        U = self.u_max if U is None else U

        def fold(Uc, Lc):
            worst = 0.0
            for p in pts:
                try:
                    a = self._solve(*p, gripper, Lc, Uc)
                except Unreachable:
                    return None
                worst = max(worst, abs(self._geo("elbow", a["elbow"])))
            return worst

        if keep:
            f = fold(U, L)
            if f is not None and f <= lim:
                return U, L
        fores = ([self.l_min + i for i in range(int(round(self.l_max - self.l_min)) + 1)] if self.has_slide
                 else [self.l_max])
        pairs = [(u, c) for u in self._uppers() for c in fores]
        for u, c in pairs:                                      # longest upper arm, shortest forearm first
            fc = fold(u, c)
            if fc is not None and fc <= lim:
                return u, c
        ok = [(abs(c - L) + abs(u - U), (u, c)) for u, c in pairs if fold(u, c) is not None]
        return min(ok)[1] if ok else None

    def path_step_s(self):
        """Seconds per path step (path_step_cm at path_speed_cm_s). The arm driver itself slows each step down
        further when the telescoping forearm's linear servo has to move (arm.max_deg_per_s)."""
        return float(self.k.get("path_step_cm", 0.5)) / max(0.5, float(self.k.get("path_speed_cm_s", 10.0)))

    def forward(self, angles):
        """Servo degrees -> gripper point (x, y, z) cm. Used to check calibration and in the tests."""
        k = self.k
        yaw = math.radians(self._geo("base", angles["base"]))
        q1 = math.radians(self._geo("shoulder", angles["shoulder"]))
        q2 = math.radians(self._geo("elbow", angles["elbow"]))
        L1, L2 = self.upper_of(angles), self.forearm_of(angles)
        r = L1 * math.cos(q1) + L2 * math.cos(q1 - q2)
        h = L1 * math.sin(q1) + L2 * math.sin(q1 - q2)
        if self.has_wrist:
            # gripper direction: straight down turned by (wrist - vertical wrist); vertical if no wrist angle is given
            w = math.radians(self._geo("wrist", angles["wrist"])) if "wrist" in angles else q2 - q1
            g = (q1 - q2) - math.pi / 2 + w                         # gripper elevation, -90 deg = straight down
            r += k["gripper_cm"] * math.cos(g)
            h += k["gripper_cm"] * math.sin(g)
        rr = r + k["shoulder_fwd_cm"]
        return rr * math.sin(yaw), rr * math.cos(yaw), h + k["base_height_cm"]


class PixelToWorld:
    """Floor homography: image pixel -> (x, y) cm on the floor, valid only in the LOOK pose."""

    def __init__(self, H=None):
        self.H = None if H is None else np.asarray(H, np.float64)

    @classmethod
    def fit(cls, pixels, world):
        import cv2
        if len(pixels) < 4:
            raise ValueError("need at least 4 point pairs")
        H, _ = cv2.findHomography(np.asarray(pixels, np.float64), np.asarray(world, np.float64), 0)
        if H is None:
            raise ValueError("points are degenerate (three on one line?)")
        return cls(H)

    def map(self, px, py):
        if self.H is None:
            raise RuntimeError("camera not calibrated - run tools/calibrate_ik.py")
        v = self.H @ np.array([px, py, 1.0])
        return float(v[0] / v[2]), float(v[1] / v[2])

    def error_cm(self, pixels, world):
        return max(math.dist(self.map(*p), w) for p, w in zip(pixels, world))

    def save(self, path, pixels, world, look_pose):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps({"H": self.H.tolist(), "pixels": pixels, "world_cm": world,
                                          "look_pose": look_pose, "max_error_cm": round(self.error_cm(pixels, world), 2)},
                                         indent=2))

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text())
        return cls(d["H"]), d


def detect_object(frame, min_px=8):
    """Biggest bottle label in the frame (black ink on white) -> its centre pixel, or None."""
    from ..vision.handwritten import find_candidates
    c = [x for x in find_candidates(frame, min_px) if x["kind"] == "bottle"]
    if not c:
        return None
    b = max(c, key=lambda x: x["size"])["box"]
    return (b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0
