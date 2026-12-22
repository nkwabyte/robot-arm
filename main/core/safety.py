"""Safety and action validator.

Architecture from the robot document:  decision engine / voice / web  ->  VALIDATOR  ->  controller  ->  serial.
Nothing reaches the motors or servos without passing `SafetyGuard.validate`, which checks permissions
(mode and source), the emergency-stop latch, battery, link health, obstacle distance and numeric limits,
and returns a *sanitised copy* of the action (clamped speeds, durations and angles).
"""
import threading
from dataclasses import dataclass

from .settings import turn_ms

MOTION_TYPES = {"drive", "pick", "drop", "gripper", "arm_pose", "arm_joint", "scan"}
ALWAYS_ALLOWED = {"stop", "estop", "status"}
HUMAN_SOURCES = {"manual", "voice", "web", "cli"}
AI_ALLOWED = {"mode", "mission", "status", "stop"}   # the AI planner can never drive, scan or move the arm
DIRECTIONS = {"forward", "back", "left", "right"}


@dataclass
class Verdict:
    ok: bool
    reason: str = ""
    action: dict = None


class SafetyGuard:
    def __init__(self, cfg, simulated=False):
        self.cfg = cfg
        self.simulated = simulated
        self._lock = threading.Lock()
        self.estop = False
        self.estop_reason = ""

    # -- latch -----------------------------------------------------------------------------
    def trigger_estop(self, reason="emergency stop"):
        with self._lock:
            self.estop, self.estop_reason = True, reason

    def clear_estop(self):
        with self._lock:
            self.estop, self.estop_reason = False, ""

    # -- validation ------------------------------------------------------------------------
    def validate(self, action, source, ctx):
        """ctx: mode, dist_cm, batt_pct, link_age_s, comms_ok."""
        a = dict(action)
        t = a.get("type")
        if t is None:
            return Verdict(False, "action has no type")
        if source == "ai" and t not in AI_ALLOWED:
            return Verdict(False, f"the AI planner may not issue '{t}' (high-level actions only)")
        if t in ALWAYS_ALLOWED:
            return Verdict(True, "", a)

        if t == "clear_estop":
            if source not in ("web", "cli"):
                return Verdict(False, "the emergency stop can only be cleared from the web page or the keyboard")
            return Verdict(True, "", a)
        if t == "forget_vials":
            # drops remembered vials the camera cannot see right now: only a person watching the robot may do it
            if source not in ("web", "cli"):
                return Verdict(False, "only a person on the web page or keyboard can make the robot forget vials")
            if ctx.get("mode") != "manual":
                return Verdict(False, "switch to manual first: only you can judge that the vials out of sight are clear")
            return Verdict(True, "", a)
        if self.estop:
            return Verdict(False, f"emergency stop is active ({self.estop_reason}); clear it first", a)

        if t in ("mode", "mission"):
            if t == "mission" and a.get("op") not in ("start", "pause", "resume", "reset", "stop", "return_home", "click"):
                return Verdict(False, f"unknown mission operation {a.get('op')}")
            batt = ctx.get("batt_pct")
            if t == "mission" and a.get("op") in ("start", "resume", "return_home", "click") and batt is not None \
                    and batt < self.cfg["safety"]["min_battery_pct"]:
                return Verdict(False, f"battery too low ({batt:.0f}%)")
            return Verdict(True, "", a)

        if t in MOTION_TYPES:
            mode = ctx.get("mode")
            if source == "ai":
                return Verdict(False, "the AI planner may not move the robot directly")
            if source == "auto" and mode != "auto":
                return Verdict(False, "the mission may only move the robot in auto mode")
            if source in HUMAN_SOURCES and mode == "auto" and not a.get("_override"):
                return Verdict(False, "robot is in AUTO mode - switch to manual to drive it yourself")
            batt = ctx.get("batt_pct")
            if batt is not None and batt < self.cfg["safety"]["min_battery_pct"] and not (
                    t == "arm_pose" and a.get("pose") == "home"):
                return Verdict(False, f"battery too low ({batt:.0f}%)")
            if not self.simulated and not ctx.get("comms_ok", True) and t in ("drive", "scan"):
                return Verdict(False, "no recent reply from the Arduino")
        if t == "drive":
            return self._drive(a, ctx)
        if t in ("arm_pose",):
            return Verdict(True, "", a)
        if t == "arm_joint":
            if a.get("joint") not in self.cfg["arm"]["limits"]:
                return Verdict(False, f"unknown joint {a.get('joint')}")
            lo, hi = self.cfg["arm"]["limits"][a["joint"]]
            if "angle" in a:
                a["angle"] = max(lo, min(hi, float(a["angle"])))
            else:
                a["delta"] = max(-20.0, min(20.0, float(a.get("delta", 0))))
            return Verdict(True, "", a)
        if t in ("pick", "drop", "gripper", "scan", "status"):
            if t == "gripper" and a.get("state") not in ("open", "close"):
                return Verdict(False, "gripper state must be open or close")
            if t in ("pick", "drop") and a.get("target_xy") is not None:
                xy = a["target_xy"]
                if not (isinstance(xy, (list, tuple)) and len(xy) == 2):
                    return Verdict(False, "target_xy must be [x_cm, y_cm]")
                a["target_xy"] = [float(xy[0]), float(xy[1])]
            if t == "drop" and a.get("surface_z_cm") is not None:
                try:
                    a["surface_z_cm"] = float(a["surface_z_cm"])
                except (TypeError, ValueError):
                    return Verdict(False, "surface_z_cm must be a number")
                if not 0.0 <= a["surface_z_cm"] <= 10.0:
                    return Verdict(False, "surface_z_cm must be 0-10 cm (desk 0, raised plate 5.5)")
            return Verdict(True, "", a)
        return Verdict(False, f"unknown action type '{t}'")

    def _drive(self, a, ctx):
        d, s = a.get("direction"), self.cfg["drive"]
        if d not in DIRECTIONS:
            return Verdict(False, f"unknown direction {d}")
        turning = d in ("left", "right")
        speed = a.get("speed") or (s["turn_speed"] if turning else s["speed"])
        a["speed"] = int(max(40, min(s["max_speed"], speed)))
        # convert distance / angle requests into a duration
        ms = a.get("ms")
        if ms is None and a.get("distance_cm") is not None and not turning:
            ms = 1000.0 * float(a["distance_cm"]) / s["forward_cm_per_s"]
        if ms is None and a.get("angle_deg") is not None and turning:
            ms = turn_ms(s, a["angle_deg"])
        if ms is None:
            ms = s["pulse_ms"]
        a["ms"] = int(max(50, min(s["max_pulse_ms"], ms)))
        # proximity sensors (firmware 2.1): the Arduino enforces the same rules; this refuses early with a reason
        if d == "forward" and ctx.get("edge_front"):
            return Verdict(False, "edge: table edge ahead", a)
        if d == "back" and ctx.get("edge_rear"):
            return Verdict(False, "edge: table edge behind", a)
        if turning and (ctx.get("edge_front") or ctx.get("edge_rear")):
            return Verdict(False, "edge: at the table edge - drive straight away from it before turning", a)
        if d == "forward" and ctx.get("contact"):
            return Verdict(False, "obstacle: front sensor touching the column", a)
        dist = ctx.get("dist_cm")
        if d == "forward" and dist is not None:
            floor = self.cfg["safety"]["approach_min_cm"] if a.get("approach") else self.cfg["safety"]["obstacle_stop_cm"]
            if dist < floor:
                return Verdict(False, f"obstacle {dist:.0f} cm ahead", a)
        return Verdict(True, "", a)
