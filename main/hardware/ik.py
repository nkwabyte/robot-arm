"""Camera -> world -> inverse kinematics for the 4-DOF arm (base, shoulder, elbow, gripper).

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
  forearm_cm       elbow pivot -> point between the gripper fingertips

Servo mapping (each joint: servo_deg = offset + sign * geometric_deg):
  base      geometric 0 = straight ahead, + = to the right
  shoulder  geometric 0 = upper arm horizontal, pointing forward; + = raised
  elbow     geometric 0 = forearm in line with the upper arm; + = folded down (elbow bends toward the floor)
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
    "base":     {"offset": 90.0, "sign": 1.0},
    "shoulder": {"offset": 90.0, "sign": -1.0},
    "elbow":    {"offset": 160.0, "sign": -1.0},
    "elbow_up": True,                   # elbow above the line shoulder->target (the usual choice for picking)
    "grasp_z_cm": 3.0,                  # height of the gripper point when it closes on a bottle
    "approach_dz_cm": 6.0,              # hover this much above the grasp point first
    "place_z_cm": 0.0,                  # height of the place surface above the robot's floor (raised plate: 5.5)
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

    # -------------------------------------------------------------- geometric <-> servo
    def _servo(self, joint, geo_deg):
        m = self.k[joint]
        return m["offset"] + m["sign"] * geo_deg

    def _geo(self, joint, servo_deg):
        m = self.k[joint]
        return (servo_deg - m["offset"]) / m["sign"]

    def _in_limits(self, joint, a):
        lo, hi = self.limits[joint]
        return lo - 1e-6 <= a <= hi + 1e-6

    # -------------------------------------------------------------- kinematics
    def inverse(self, x, y, z, gripper=None):
        """(x, y, z) cm in the robot frame -> {'base','shoulder','elbow'[, 'gripper']} servo degrees.
        Raises Unreachable if the point is out of reach or a joint would leave its limits."""
        k = self.k
        L1, L2 = k["upper_arm_cm"], k["forearm_cm"]
        yaw = math.degrees(math.atan2(x, y))                       # 0 = straight ahead, + right
        r = math.hypot(x, y) - k["shoulder_fwd_cm"]                 # horizontal distance from the shoulder
        h = z - k["base_height_cm"]                                 # height relative to the shoulder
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
        bad = [f"{j} {a:.0f} deg (limits {self.limits[j][0]}-{self.limits[j][1]})"
               for j, a in out.items() if not self._in_limits(j, a)]
        if bad:
            raise Unreachable(f"({x:.1f}, {y:.1f}, {z:.1f}) needs " + ", ".join(bad))
        if gripper is not None:
            out["gripper"] = gripper
        return {j: round(a, 1) for j, a in out.items()}

    def vertical_reach(self, z):
        """Horizontal distance from the base axis at which the gripper reaches height z with the forearm hanging
        straight down (a vertical vial is only gripped square there), or None."""
        k = self.k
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
        bad = [f"{j} {a:.0f} deg" for j, a in out.items() if not self._in_limits(j, a)]
        if bad:
            raise Unreachable(f"look pose above ({x:.1f}, {y:.1f}) needs " + ", ".join(bad))
        if gripper is not None:
            out["gripper"] = gripper
        cam_z = k["base_height_cm"] + k["upper_arm_cm"] * math.sin(math.radians(q1)) - cam_down_cm
        return {j: round(a, 1) for j, a in out.items()}, cam_z

    def forward(self, angles):
        """Servo degrees -> gripper point (x, y, z) cm. Used to check calibration and in the tests."""
        k = self.k
        yaw = math.radians(self._geo("base", angles["base"]))
        q1 = math.radians(self._geo("shoulder", angles["shoulder"]))
        q2 = math.radians(self._geo("elbow", angles["elbow"]))
        r = k["upper_arm_cm"] * math.cos(q1) + k["forearm_cm"] * math.cos(q1 - q2)
        h = k["upper_arm_cm"] * math.sin(q1) + k["forearm_cm"] * math.sin(q1 - q2)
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
