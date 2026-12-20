"""Wrist-camera grasp check: never close the gripper on a vial the jaws are not centred on.

The jaws only pick a vial cleanly within a few millimetres of their centre; outside that they shove or tip it (the
Webots stress test maps the window: about +-6 mm sideways, -6/+3 mm along the arm). The vials hold hazardous
chemicals, so before descending the arm:

  1. holds the forearm level with the wrist camera straight above the IK target (ArmIK.look_above),
  2. finds the vial cap in the wrist image (a dark disc of the expected size),
  3. converts its pixel offset to cm (pinhole model, the camera height is known from the arm pose),
  4. moves the target onto the cap centre and looks again,
until the offset is within `tolerance_cm`. If the cap is not found, or will not centre, the pick is abandoned
before the gripper goes anywhere near the vial.

Camera mount (arm.grasp_check): camera_fwd_cm along the forearm from the elbow pivot, camera_down_cm below it,
looking down when the forearm is level. Image right = the arm's right, image up = outward along the arm; flip
`u_sign` / `v_sign` if the real camera is mounted the other way.
"""
import math

import cv2
import numpy as np

from ..hardware.ik import Unreachable

DEFAULTS = {
    "enabled": True,
    "required": True,                 # no wrist camera -> refuse to pick (simulated 2D links are exempt)
    "camera_fwd_cm": 7.4,
    "camera_down_cm": 2.85,
    "hfov_deg": 60.0,
    "u_sign": 1.0,
    "v_sign": 1.0,
    "cap_top_cm": 7.2,                # vial height including the cap
    "cap_radius_cm": 1.5,
    "cap_max_value": 90,              # the cap is dark: HSV value at most this
    "tolerance_cm": 0.3,
    "max_correction_cm": 3.0,         # farther off than this -> not the vial we approached: give up
    "max_looks": 4,
    "square_tolerance_cm": 0.5,       # the vial may be this far off the forearm-vertical reach (about 2 deg tilt);
    "max_repositions": 2,             # farther -> the robot drives the difference and looks again
    "settle_s": 0.4,
}


def grasp_check_config(cfg):
    out = dict(DEFAULTS)
    out.update(cfg.get("arm", {}).get("grasp_check") or {})
    return out


def find_cap(frame, expect_r_px, max_value=90, search=None):
    """Dark disc of about expect_r_px radius -> (u, v, r_px) of the one nearest `search` (u, v) / the image
    centre, or None."""
    H, W = frame.shape[:2]
    cu, cv_ = search if search is not None else (W / 2.0, H / 2.0)
    val = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)[:, :, 2]
    mask = (val <= max_value).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < 0.4 * math.pi * expect_r_px ** 2 or area > 2.0 * math.pi * expect_r_px ** 2:
            continue
        (u, v), r = cv2.minEnclosingCircle(c)
        if area / (math.pi * r * r) < 0.75:                      # round, not a strip of shadow or chassis
            continue
        if u - r < 1 or v - r < 1 or u + r > W - 2 or v + r > H - 2:  # cut by the image border: unreliable centre
            continue
        d = math.hypot(u - cu, v - cv_)
        if best is None or d < best[0]:
            best = (d, u, v, r)
    return None if best is None else (best[1], best[2], best[3])


class GraspCheck:
    def __init__(self, cfg, ik, arm, grab_frame, say=lambda *a: None, sleep=None):
        self.c = grasp_check_config(cfg)
        self.ik, self.arm, self.grab_frame, self.say = ik, arm, grab_frame, say
        self.sleep = sleep
        self.last = None                                        # diagnostics of the last check

    def centre(self, tx, ty):
        """Look down at the target and walk it onto the cap. Returns (ok, (x, y) cm, reason)."""
        c = self.c
        x, y = float(tx), float(ty)
        x0, y0 = x, y
        looks = []
        for _ in range(int(c["max_looks"])):
            try:
                pose, cam_z = self.ik.look_above(x, y, c["camera_fwd_cm"], c["camera_down_cm"], self.arm.gripper_open)
            except Unreachable as exc:
                return self._done(False, (x, y), f"cannot look at the vial: {exc}", looks)
            if not self.arm.move_to(pose):
                return self._done(False, (x, y), "interrupted", looks)
            if self.sleep:
                self.sleep(c["settle_s"])
            frame = self.grab_frame()
            if frame is None:
                return self._done(False, (x, y), "no wrist camera frame", looks)
            H, W = frame.shape[:2]
            f_px = (W / 2.0) / math.tan(math.radians(c["hfov_deg"]) / 2.0)
            z = cam_z - c["cap_top_cm"]                          # camera -> cap top
            cap = find_cap(frame, c["cap_radius_cm"] * f_px / z, c["cap_max_value"])
            if cap is None:
                return self._done(False, (x, y), "vial cap not seen under the gripper", looks)
            u, v, _ = cap
            right = c["u_sign"] * (u - W / 2.0) * z / f_px
            out = -c["v_sign"] * (v - H / 2.0) * z / f_px
            yaw = math.atan2(x, y)
            x += right * math.cos(yaw) + out * math.sin(yaw)
            y += -right * math.sin(yaw) + out * math.cos(yaw)
            err = math.hypot(right, out)
            looks.append(round(err, 2))
            if math.hypot(x - x0, y - y0) > c["max_correction_cm"]:
                return self._done(False, (x, y), f"the vial is {math.hypot(x - x0, y - y0):.1f} cm from where it "
                                                 f"was expected", looks)
            if err <= c["tolerance_cm"]:
                return self._done(True, (x, y), f"centred to {err * 10:.0f} mm", looks)
        return self._done(False, (x, y), f"could not centre on the vial (last offset {looks[-1]:.1f} cm)", looks)

    def _done(self, ok, xy, reason, looks):
        self.last = {"ok": ok, "target": [round(xy[0], 2), round(xy[1], 2)], "reason": reason, "offsets_cm": looks,
                     "repositioned_cm": getattr(self, "moved", [])}
        return ok, xy, reason
