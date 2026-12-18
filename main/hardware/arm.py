"""4-DOF arm (base, shoulder, elbow, gripper) on PCA9685 channels 0-3.

All motion is interpolated in small steps so the arm never snaps to a target, every angle is clamped to the
configured limits, and a running move can be aborted instantly (the arm then HOLDS its position - it does not
go limp, so a carried bottle is not dropped on an emergency stop).
"""
import math
import threading
import time

JOINTS = ("base", "shoulder", "elbow", "gripper")


class ArmController:
    def __init__(self, cfg, pca):
        a = cfg["arm"]
        self.pca = pca
        self.channels = a["channels"]
        self.limits = {k: tuple(v) for k, v in a["limits"].items()}
        self.poses = {k: list(v) for k, v in a["poses"].items()}
        self.step_deg = float(a["step_deg"])
        self.step_delay = float(a["step_delay_s"])
        self.gripper_open = float(a["gripper_open"])
        self.gripper_closed = float(a["gripper_closed"])
        self.abort = threading.Event()
        self.lock = threading.RLock()
        home = self.poses["home"]
        self.angles = dict(zip(JOINTS, map(float, home)))
        self.simulated = getattr(pca, "simulated", False)
        self.time_scale = 1.0              # >1 speeds up simulation

    def clamp(self, joint, angle):
        lo, hi = self.limits[joint]
        return max(lo, min(hi, float(angle)))

    def _write(self, joint, angle):
        self.pca.set_angle(self.channels[joint], angle)
        self.angles[joint] = angle

    def start(self):
        """Move to the home pose gently (first move after power-up)."""
        self.abort.clear()
        for j in JOINTS:                     # energise at the assumed current position
            self._write(j, self.angles[j])
        return self.move_to(self.poses["home"])

    def move_to(self, target, joints=JOINTS):
        """Smoothly move to a list/dict of angles. Returns False if aborted."""
        if isinstance(target, dict):
            tgt = {j: self.clamp(j, a) for j, a in target.items()}
        else:
            tgt = {j: self.clamp(j, a) for j, a in zip(JOINTS, target) if j in joints}
        with self.lock:
            if self.abort.is_set():
                return False
            start = {j: self.angles[j] for j in tgt}
            max_delta = max((abs(tgt[j] - start[j]) for j in tgt), default=0.0)
            if max_delta <= 1e-6:
                return True
            steps = max(1, int(math.ceil(max_delta / self.step_deg)))
            for s in range(1, steps + 1):
                frac = s / float(steps)
                for j, goal in tgt.items():
                    self._write(j, start[j] + (goal - start[j]) * frac)
                if self.abort.is_set():
                    return False
                if s < steps:
                    time.sleep(self.step_delay / self.time_scale)
            return True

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
        return self.move_to({"gripper": self.gripper_closed if angle is None else angle})

    def hold(self):
        """Stop moving right now and keep the current angles energised."""
        self.abort.set()

    def resume(self):
        self.abort.clear()

    def snapshot(self):
        return {j: round(a, 1) for j, a in self.angles.items()}
