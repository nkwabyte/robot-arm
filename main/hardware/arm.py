"""Arm (base, shoulder, elbow, gripper[, wrist pitch][, forearm extend][, upper arm extend]) on PCA9685 channels 0-3 (+ 4 for the
wrist, D38; + 5 for the telescoping forearm's linear servo, D39; + 6 for the telescoping upper arm's, D40).

Poses list angles in JOINTS order; a pose without a wrist or extend value leaves that joint where it is.
A joint listed in arm.max_deg_per_s (the linear servo is far slower than the rotary ones) is never commanded
faster than that: the whole move is stretched so every joint still arrives together.

All motion is interpolated in small steps so the arm never snaps to a target, every angle is clamped to the
configured limits, and a running move can be aborted instantly (the arm then HOLDS its position - it does not
go limp, so a carried bottle is not dropped on an emergency stop).
"""
import math
import threading
import time

JOINTS = ("base", "shoulder", "elbow", "gripper", "wrist", "extend", "upper_extend")


class ArmController:
    def __init__(self, cfg, pca):
        a = cfg["arm"]
        self.pca = pca
        self.channels = a["channels"]
        self.joints = tuple(j for j in JOINTS if j in self.channels)
        self.limits = {k: tuple(v) for k, v in a["limits"].items()}
        self.poses = {k: list(v) for k, v in a["poses"].items()}
        self.step_deg = float(a["step_deg"])
        self.step_delay = float(a["step_delay_s"])
        # With the jaws closed the arm moves in smaller steps and eases in and out (0 = no difference). At full speed the
        # swing after a pick jolted the grip: the vial slipped in the jaws, in Webots up to the jaw carrier (cap touched)
        self.carry_step = float(a.get("carry_step_deg", 1.0))
        # ... and the jaws close slowly: closing at full speed they bounced on the vial and it crept up between them (Webots:
        # 5 of 52 closes, none of 151 at 0.5 deg per step)
        self.close_step = float(a.get("close_step_deg", 0.5))
        self.max_rate = {j: float(v) for j, v in a.get("max_deg_per_s", {}).items()}
        self.gripper_open = float(a["gripper_open"])
        self.gripper_closed = float(a["gripper_closed"])
        self.abort = threading.Event()
        self.last_move_t = 0.0
        self.lock = threading.RLock()
        home = self.poses["home"]
        self.angles = dict(zip(self.joints, map(float, home)))
        for j in self.joints:                # a short home pose: start the missing joints mid-range
            self.angles.setdefault(j, sum(self.limits[j]) / 2.0)
        self.simulated = getattr(pca, "simulated", False)
        self.time_scale = 1.0              # >1 speeds up simulation

    def clamp(self, joint, angle):
        lo, hi = self.limits[joint]
        return max(lo, min(hi, float(angle)))

    def _write(self, joint, angle):
        self.pca.set_angle(self.channels[joint], angle)
        if angle != self.angles.get(joint):
            self.last_move_t = time.time()          # the vial keep-out skips frames while the arm moves (app.py)
        self.angles[joint] = angle

    def start(self):
        """Move to the home pose gently (first move after power-up)."""
        self.abort.clear()
        for j in self.joints:                # energise at the assumed current position
            self._write(j, self.angles[j])
        return self.move_to(self.poses["home"])

    def move_to(self, target, joints=JOINTS, step_deg=None):
        """Smoothly move to a list/dict of angles (`step_deg`: smaller steps = slower). Returns False if aborted."""
        if isinstance(target, dict):
            tgt = {j: self.clamp(j, a) for j, a in target.items() if j in self.channels}
        else:
            tgt = {j: self.clamp(j, a) for j, a in zip(JOINTS, target) if j in joints and j in self.channels}
        with self.lock:
            if self.abort.is_set():
                return False
            start = {j: self.angles[j] for j in tgt}
            max_delta = max((abs(tgt[j] - start[j]) for j in tgt), default=0.0)
            if max_delta <= 1e-6:
                return True
            gentle = self.carry_step > 0 and self._closed() and "gripper" not in {j for j in tgt if abs(tgt[j] - start[j]) > 1e-6}
            steps = max(1, int(math.ceil(max_delta / (step_deg or (self.carry_step if gentle else self.step_deg)))))
            for j, rate in self.max_rate.items():          # slow joints stretch the whole move
                if j in tgt and rate > 0 and self.step_delay > 0:
                    steps = max(steps, int(math.ceil(abs(tgt[j] - start[j]) / (rate * self.step_delay))) + 1)
            for s in range(1, steps + 1):
                frac = s / float(steps)
                if gentle:
                    frac = frac * frac * (3.0 - 2.0 * frac)         # ease in and out: no jerk at either end
                for j, goal in tgt.items():
                    self._write(j, start[j] + (goal - start[j]) * frac)
                if self.abort.is_set():
                    return False
                if s < steps:
                    time.sleep(self.step_delay / self.time_scale)
            return True

    def _closed(self):
        """Are the jaws closed (so possibly on a vial)?"""
        return abs(self.angles.get("gripper", self.gripper_open) - self.gripper_closed) < 1.0

    def pose(self, name):
        if name not in self.poses:
            raise KeyError(f"unknown arm pose '{name}'")
        return self.move_to(self.poses[name])

    def set_joint(self, joint, angle):
        return self.move_to({joint: angle})

    def nudge(self, joint, delta):
        return self.set_joint(joint, self.angles[joint] + delta)

    def open_gripper(self):
        return self.move_to({"gripper": self.gripper_open})

    def close_gripper(self, angle=None):
        return self.move_to({"gripper": self.gripper_closed if angle is None else angle}, step_deg=self.close_step or None)

    def hold(self):
        """Stop moving right now and keep the current angles energised."""
        self.abort.set()

    def resume(self):
        self.abort.clear()

    def snapshot(self):
        return {j: round(a, 1) for j, a in self.angles.items()}
