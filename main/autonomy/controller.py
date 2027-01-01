"""Robot controller: the ONLY place that moves hardware, and only with actions approved by the SafetyGuard.

Owns: Arduino link (wheels + ultrasonic + battery), arm, RGB light, sensor polling loop, dead-reckoned
heading and radar samples, and high-level helpers (drive pulses, pick, place, scan).
"""
import logging
import math
import threading
import time
from collections import deque
from typing import Any

LOG = logging.getLogger("fef4sd")

from ..hardware.ik import ArmIK, Unreachable
from ..core.safety import SafetyGuard
from ..core.settings import turn_deg, turn_ms
from .grasp_check import GraspCheck, grasp_check_config
from .keepout import VialKeepOut
from ..hardware.arm import JOINTS


class RobotController:
    def __init__(self, cfg, link, arm, light, guard: SafetyGuard, memory):
        self.cfg, self.link, self.arm, self.light, self.guard, self.memory = cfg, link, arm, light, guard, memory
        self.mode = cfg["start_mode"]
        self.arm_ok: bool = True
        self.mission: Any = None                     # set by app.py
        self.holding = None                          # bottle number in the gripper, or None
        self.sensors = {"dist_cm": None, "batt_v": None, "batt_pct": None, "link_age_s": None, "comms_ok": True,
                        "edge_front": False, "edge_rear": False, "contact": False, "prox": None}
        self.heading_deg = 0.0                       # dead reckoning: sum of commanded turns
        self.radar = deque(maxlen=300)               # (time, heading at sample, distance)
        self.log = deque(maxlen=120)
        self.last_motion_end = 0.0
        self.moving = False
        self._lock = threading.RLock()
        self._run = True
        self.time_scale = 1.0
        self.on_estop = []                           # callbacks (e.g. mission pause)
        self.nav: Any = None                         # Navigator (pose + occupancy grid), set by the app
        self.ik = ArmIK(cfg)                         # 4-DOF closed-loop inverse kinematics
        self.p2w: Any = None                         # PixelToWorld calibration (set by app)
        self.events = []                             # callbacks(name) for spoken events / dashboard
        self.keepout = VialKeepOut(cfg)              # vial map + drive sweep check (fed by the app's front camera)
        self.grab_wrist = None                       # () -> fresh wrist-camera BGR frame or None (set by the app)
        self.grasp = GraspCheck(cfg, self.ik, arm, lambda: self.grab_wrist() if self.grab_wrist else None,
                                self.say, self._sleep)
        self.comms_lost_since = None
        threading.Thread(target=self._sensor_loop, daemon=True).start()

    # ------------------------------------------------------------------ logging / sensors
    def say(self, msg, level="info"):
        entry = {"t": time.time(), "level": level, "msg": msg}
        self.log.append(entry)
        LOG.log({"warn": logging.WARNING, "error": logging.ERROR}.get(level, logging.INFO), msg)
        self.memory.event("log", msg, level)

    def _battery(self, adc):
        b = self.cfg["battery"]
        if not b.get("enabled", True) or adc is None:
            return None, None
        v = adc / 1023.0 * 5.0 * b["divider_ratio"]
        if b.get("mode") == "supply":            # regulated USB-PD bus: volts only, no state of charge
            return round(v, 2), None
        per_cell = v / b["cells"]
        pct = (per_cell - b["empty_v_per_cell"]) / (b["full_v_per_cell"] - b["empty_v_per_cell"]) * 100.0
        return round(v, 2), max(0.0, min(100.0, pct))

    PROX_NAMES = (("FL", 0x01), ("FR", 0x02), ("RL", 0x04), ("RR", 0x08), ("COL", 0x10))

    @classmethod
    def _prox(cls, st):
        """Decode firmware 2.1 proximity bits: corners without metal = table edge; COL with metal = column contact."""
        bits, en = st.get("prox"), st.get("prox_en")
        if bits is None or not en:
            return {"edge_front": False, "edge_rear": False, "contact": False, "prox": None}
        bits, en = int(bits), int(en)
        no_metal = ~bits & en
        return {"edge_front": bool(no_metal & 0x03), "edge_rear": bool(no_metal & 0x0C),
                "contact": bool(en & 0x10 and bits & 0x10),
                "prox": {n: ("off" if not en & b else ("metal" if bits & b else "none")) for n, b in cls.PROX_NAMES}}

    def _sensor_loop(self):
        low_warned = False
        supply_warned = False
        while self._run:
            st = self.link.status()
            age = st.get("age_s")
            dist = st.get("dist_cm")
            v, pct = self._battery(st.get("batt_adc"))
            comms = (age is not None and age < self.cfg["safety"]["comms_watchdog_s"]) or self.link.simulated
            self.sensors.update(dist_cm=dist, batt_v=v, batt_pct=pct, link_age_s=age, comms_ok=comms, **self._prox(st))
            b = self.cfg["battery"]
            if b.get("mode") == "supply" and b.get("enabled", True) and v is not None and comms:
                if v < float(b.get("supply_min_v", 17.0)):
                    if not supply_warned:
                        supply_warned = True
                        self.say(f"Supply voltage low ({v:.1f} V) - power bank sagging or nearly empty", "error")
                        self.memory.event("safety", {"rule": "supply_low", "v": v}, "error")
                        self.light.set("low_battery")
                        self.link.stop()
                        self.emit("supply_low")
                        if self.mission is not None and self.mission.state not in ("IDLE", "PAUSED", "COMPLETE", "FAILED"):
                            self.mission.pause("supply voltage low")
                else:
                    supply_warned = False
            if st.get("estop") and not self.guard.estop:       # the firmware latched an e-stop on its own
                self.emergency_stop("Arduino reported an emergency stop")
            if not comms and not self.guard.estop:
                if self.light.state != "estop":
                    self.light.set("stopped")
            self._comms_rule(comms)
            if pct is not None and pct < self.cfg["safety"]["min_battery_pct"]:
                if not low_warned:
                    self.say(f"Battery low ({pct:.0f}%) - motion disabled", "warn")
                    self.memory.event("safety", {"rule": "low_battery", "pct": pct}, "error")
                    low_warned = True
                    self.light.set("low_battery")
                    self.link.stop()
                    self.emit("low_battery")
                    if self.mission is not None and self.mission.state not in ("IDLE", "PAUSED", "COMPLETE", "FAILED"):
                        self.mission.pause("battery low")
            else:
                low_warned = False
            time.sleep(0.2)

    def emit(self, name):
        for cb in self.events:
            try:
                cb(name)
            except Exception:
                pass

    def _comms_rule(self, comms):
        """Safety rule 'communication loss': stop and pause the mission (the Arduino's own watchdog has already
        stopped the wheels after comms_watchdog_s; this makes the Pi side agree and tells the operator)."""
        if comms:
            if self.comms_lost_since is not None:
                self.say("Arduino link restored", "warn")
            self.comms_lost_since = None
            return
        if self.comms_lost_since is None:
            self.comms_lost_since = time.time()
            self.say("Communication with the Arduino lost - motors stopped", "error")
            self.memory.event("safety", {"rule": "comms_loss"}, "error")
            try:
                self.link.stop()
            except Exception:
                pass
            if self.mission is not None and self.mission.state not in ("IDLE", "PAUSED", "COMPLETE", "FAILED"):
                self.mission.pause("communication lost")

    def close(self):
        self._run = False

    # ------------------------------------------------------------------ requests
    def ctx(self):
        return {"mode": self.mode, **self.sensors}

    def _carry_gain(self):
        """How far a turn pulse turns with a vial held out in the carry pose, relative to an empty gripper."""
        return float(self.cfg["drive"].get("turn_carry_gain", 1.0)) if self.holding is not None else 1.0

    def _total_ms(self, a):
        d = self.cfg["drive"]
        if a.get("ms") is not None:
            return a["ms"]
        if a.get("distance_cm") is not None and a.get("direction") in ("forward", "back"):
            return 1000.0 * float(a["distance_cm"]) / d["forward_cm_per_s"]
        if a.get("angle_deg") is not None and a.get("direction") in ("left", "right"):
            return turn_ms(d, a["angle_deg"])
        return None

    def request(self, action, source="manual"):
        """Validate then execute an action. Returns {'ok': bool, 'reason': str, ...}."""
        if action.get("type") == "drive" and action.get("angle_deg") is not None and self._carry_gain() != 1.0 \
                and action.get("ms") is None:
            action = dict(action, angle_deg=float(action["angle_deg"]) / self._carry_gain())
        if action.get("type") == "drive":
            total = self._total_ms(action)
            cap = self.cfg["drive"]["max_pulse_ms"]
            if total is not None and total > cap:                 # long moves run as several short, re-validated pulses
                remaining, res = total, {"ok": True, "reason": "done"}
                while remaining > 0:
                    chunk = min(cap, remaining)
                    step = {k: v for k, v in action.items() if k not in ("distance_cm", "angle_deg")}
                    step["ms"] = int(chunk)
                    res = self.request(step, source)
                    if not res["ok"] or res.get("reason") in ("obstacle", "stopped", "estop"):
                        break
                    remaining -= chunk
                return res
        v = self.guard.validate(action, source, self.ctx())
        if not v.ok:
            self.say(f"Refused {action.get('type')} from {source}: {v.reason}", "warn")
            return {"ok": False, "reason": v.reason}
        a, t = v.action, v.action["type"]
        if t in ("arm_pose", "arm_joint", "gripper", "pick", "drop") and not self.guard.estop:
            self.arm.resume()                  # a new, validated arm request clears an earlier STOP
        try:
            if t == "stop":
                if self.mission is not None and source != "auto":
                    self.mission.pause(f"stop from {source}")
                return self.stop()
            if t == "estop":
                self.emergency_stop(f"requested by {source}")
                return {"ok": True, "reason": "emergency stop"}
            if t == "clear_estop":
                return self.clear_estop()
            if t == "forget_vials":
                return self.forget_vials(source)
            if t == "drive":
                return self.drive(a["direction"], a["ms"], a["speed"], approach=a.get("approach", False))
            if t == "arm_pose":
                return self._arm(lambda: self.arm.pose(a["pose"]), f"arm pose {a['pose']}")
            if t == "arm_joint":
                if "angle" in a:
                    return self._arm(lambda: self.arm.set_joint(a["joint"], a["angle"]), f"{a['joint']} servo")
                return self._arm(lambda: self.arm.nudge(a["joint"], a["delta"]), f"{a['joint']} servo")
            if t == "gripper":
                fn = self.arm.open_gripper if a["state"] == "open" else self.arm.close_gripper
                return self._arm(fn, f"gripper {a['state']}")
            if t == "pick":
                return self.do_pick(a.get("number"), target_xy=a.get("target_xy"))
            if t == "drop":
                return self.do_place(a.get("platform"), target_xy=a.get("target_xy"), surface_z_cm=a.get("surface_z_cm"))
            if t == "scan":
                return self.scan()
            if t == "mode":
                return self.set_mode(a["mode"])
            if t == "mission":
                return self.mission_op(a["op"], a.get("targets"))
            if t == "status":
                return {"ok": True, "status": self.snapshot()}
        except Exception as exc:
            self.say(f"Error executing {t}: {exc}", "error")
            self.stop()
            return {"ok": False, "reason": f"error: {exc}"}
        return {"ok": False, "reason": f"unhandled action {t}"}

    def forget_vials(self, source):
        if self.keepout is None:
            return {"ok": False, "reason": "the vial keep-out is not running"}
        dropped = self.keepout.forget_unseen()
        kept = len(self.keepout.snapshot())
        self.say(f"Vial keep-out: forgot {len(dropped)} vial(s) out of sight on request from {source}; "
                 f"{kept} in view still block", "warn")
        self.memory.event("safety", {"rule": "vial_keepout", "forgot": dropped, "kept": kept, "source": source},
                          "warn")
        return {"ok": True, "reason": f"forgot {len(dropped)} vial(s) out of sight; {kept} in view still block",
                "forgot": len(dropped), "kept": kept}

    # ------------------------------------------------------------------ wheels
    def drive(self, direction, ms, speed, approach=False, stop_limit_cm=None):
        sp = int(speed)
        sides = {"forward": (sp, sp), "back": (-sp, -sp), "left": (-sp, sp), "right": (sp, -sp)}[direction]
        limit = stop_limit_cm if stop_limit_cm is not None else (
            self.cfg["safety"]["approach_min_cm"] + 0.5 if approach else self.cfg["safety"]["obstacle_stop_cm"])
        if self.keepout is not None and self.nav is not None and self.mode == "auto" and not self._map_fresh():
            why = "vial map not updated since the last move (front camera)"
            self.say(f"Vial keep-out: {direction} refused - {why}", "warn")
            self.memory.event("safety", {"rule": "vial_keepout", "direction": direction, "why": why}, "warn")
            return {"ok": False, "reason": f"refused: {why}"}
        if self.keepout is not None and self.nav is not None:
            ok, ms_ok, why = self.keepout.check(direction, ms, sp, self.nav.pose(), approach=approach)
            if not ok:
                self.say(f"Vial keep-out: {direction} refused - {why}", "warn")
                self.memory.event("safety", {"rule": "vial_keepout", "direction": direction, "why": why}, "warn")
                return {"ok": False, "reason": f"obstacle: vial keep-out - {why}"}
            if ms_ok < ms:
                self.say(f"Vial keep-out: {direction} {why}", "info")
                ms = ms_ok
        self.light.set({"forward": "forward", "back": "backward", "left": "left", "right": "right"}[direction])
        self.moving = True
        before = self.link.status().get("dist_cm") if direction == "forward" else None
        try:
            self.link.set_limit(max(limit, self.cfg["safety"]["approach_min_cm"]))
            reason = self.link.drive(sides[0], sides[1], ms)
        finally:
            self.moving = False
            self.last_motion_end = time.time()
            self.light.set("estop" if self.guard.estop else "stopped")
        if reason == "contact":                 # front sensor touching the steel column: treat as an obstacle
            self.say("Front sensor is touching the column", "warn")
            reason = "obstacle"
        if reason == "edge":
            self.say(f"Table edge detected - {direction} drive stopped", "error")
            self.memory.event("safety", {"rule": "table_edge", "direction": direction}, "error")
            self.emit("edge")
        done = 1.0 if reason in ("time", "MOVE_DONE", "done") else (0.5 if reason in ("obstacle", "edge") else 0.0)
        # cut short by a stop, or the link went quiet: the robot moved all the same, so count what it drove
        cut = reason in ("stopped", "estop", "comm_timeout", "timeout") and ms > 0
        if cut:
            done = max(0.0, min(1.0, float(getattr(self.link, "last_run_ms", 0) or 0) / ms))
            if done:
                self.say(f"The {direction} drive ended early or unheard ({reason}): counted {100 * done:.0f} % of it", "warn")
        if reason == "obstacle" and before is not None and before < 150:
            # stopped early by the obstacle limit: the ultrasonic tells how far we actually went
            after = self.link.status().get("dist_cm")
            full = self.cfg["drive"]["forward_cm_per_s"] * ms / 1000.0 * sp / self.cfg["drive"]["speed"]
            if after is not None and full > 0:
                done = max(0.0, min(1.0, (before - after) / full))
        if direction in ("left", "right") and (done == 1.0 or cut):
            self.heading_deg += (1 if direction == "right" else -1) * turn_deg(self.cfg["drive"], ms) * done
        if self.nav is not None and done:
            dc = self.cfg["drive"]
            pose0 = self.nav.pose()
            if direction in ("left", "right"):     # calibrated rates are for turn_speed / speed: scale linearly
                amount = turn_deg(dc, ms) * done * sp / dc["turn_speed"] * self._carry_gain()
                self.nav.moved(direction, deg=amount)
            else:
                amount = dc["forward_cm_per_s"] * ms / 1000.0 * done * sp / dc["speed"]
                self.nav.moved(direction, cm=amount)
            if self.keepout is not None:        # a cut move is an estimate: allow for the full one
                self.keepout.moved(pose0, direction, amount / done if cut else amount)
        elif self.keepout is not None and self.nav is not None and reason not in ("refused",):
            # stopped early for a reason we cannot measure (estop, timeout): assume up to the full commanded move
            dc = self.cfg["drive"]
            amount = (dc["turn_deg_per_s"] if direction in ("left", "right") else dc["forward_cm_per_s"]) * ms / 1000.0
            self.keepout.moved(self.nav.pose(), direction, amount)
        if reason == "obstacle":
            self.emit("obstacle")
        self._radar_sample()
        if reason == "edge":
            return {"ok": False, "reason": "edge: table edge detected"}
        return {"ok": reason not in ("refused", "estop", "timeout"), "reason": reason}

    def _map_fresh(self):
        """AUTO: wait until the vial map has taken a front-camera frame since the robot last stopped, so every
        pulse is checked against what is in front of it now. With no camera feeding the map at all (bench / unit
        tests) there is nothing to wait for."""
        ko = self.keepout
        if not ko.c["enabled"] or ko.last_obs_t == 0.0:
            return True
        deadline = time.time() + float(ko.c["map_fresh_s"])
        while ko.frames_since(self.last_motion_end) < 2:          # two frames: a new sighting is confirmed
            if time.time() > deadline or self.guard.estop:
                return False
            time.sleep(0.03)
        return True

    def stop(self):
        self.link.stop()
        self.arm.hold()                        # cuts any arm move short; the arm keeps its position
        self.light.set("estop" if self.guard.estop else "stopped")
        return {"ok": True, "reason": "stopped"}

    def emergency_stop(self, reason="emergency stop"):
        self.guard.trigger_estop(reason)
        self.link.estop()
        self.arm.hold()                        # freeze the arm in place (keeps holding a bottle)
        self.light.set("estop")
        self.say(f"EMERGENCY STOP: {reason}", "error")
        self.memory.event("safety", {"rule": "estop", "reason": reason}, "error")
        self.emit("estop")
        for cb in self.on_estop:
            try:
                cb()
            except Exception:
                pass

    def clear_estop(self):
        try:
            ok = self.link.clear_estop()
        except Exception as exc:
            return {"ok": False, "reason": f"Arduino did not confirm: {exc}"}
        if ok:
            self.guard.clear_estop()
            self.arm.resume()
            self.light.set("stopped")
            self.say("Emergency stop cleared by operator", "warn")
        return {"ok": bool(ok), "reason": "cleared" if ok else "Arduino refused"}

    # ------------------------------------------------------------------ arm sequences
    def _arm(self, fn, label):
        self.light.set("arm")
        try:
            ok = fn()
        finally:
            self.light.set("estop" if self.guard.estop else "stopped")
        return {"ok": bool(ok), "reason": label if ok else f"{label} interrupted"}

    def _sleep(self, s):
        end = time.time() + s / self.time_scale
        while time.time() < end and not self.arm.abort.is_set():
            time.sleep(0.02)

    def do_pick(self, number=None, target_xy=None):
        self.say(f"Picking bottle {number if number is not None else '?'}")
        self.light.set("arm")
        try:
            g_open = self.arm.gripper_open
            g_closed = self.arm.gripper_closed
            hover = reach = None
            gc = grasp_check_config(self.cfg)
            if gc["enabled"] and not getattr(self.link, "simulated", False):
                # never close the jaws on a vial they are not centred on (it would be shoved or tipped)
                if self.grab_wrist is None:
                    if gc["required"]:
                        self.say("Pick refused: the grasp check needs the wrist camera (cameras.wrist.enabled)", "error")
                        return {"ok": False, "reason": "grasp check: no wrist camera"}
                else:
                    if target_xy is None:
                        target_xy = self._pose_point("pick_reach")
                    self.grasp.moved = []
                    ok, target_xy, why = self.grasp.centre(target_xy[0], target_xy[1])
                    ok, target_xy, why = self._square_up(ok, target_xy, why, gc)
                    if not ok:
                        self.say(f"Pick abandoned before grasping: {why}", "warn")
                        self.memory.event("safety", {"rule": "grasp_check", "why": why,
                                                     "detail": self.grasp.last}, "warn")
                        self.arm.pose("home")
                        return {"ok": False, "reason": f"grasp check: {why}"}
                    self.say(f"Grasp check: {why}")
            if target_xy is not None:
                try:
                    tx, ty = float(target_xy[0]), float(target_xy[1])
                    z = float(self.ik.k["grasp_z_cm"])
                    dz = float(self.ik.k["approach_dz_cm"])
                    hover = self.ik.inverse(tx, ty, z + dz, g_open)
                    reach = self.ik.inverse(tx, ty, z, g_open)
                except Unreachable as exc:
                    self.say(f"IK pick fallback ({exc}); using calibrated pick pose", "warn")
                    hover = reach = None
                if reach is not None and not self.ik.has_wrist:
                    tilt = self._vial_tilt(reach)
                    if tilt > float(self.ik.k.get("max_place_tilt_deg", 5.0)):
                        # tilted jaws close on the vial's side and push it over (see _vial_tilt / do_place)
                        self.say(f"Not picking: the jaws would be tilted {tilt:.0f} deg at {ty:.0f} cm ahead - "
                                 "drive so the vial is about 13 cm ahead of the arm base", "error")
                        self.arm.pose("home")
                        return {"ok": False, "reason": f"the arm cannot grip upright {ty:.0f} cm ahead (tilt "
                                                       f"{tilt:.0f} deg)"}

            path_in = None
            if hover is not None and self.ik.has_wrist:
                try:
                    path_in = self._ik_path(self._down_to(tx, ty, z + dz, z), g_open)
                except Unreachable as exc:
                    self.say(f"IK pick fallback ({exc}); using calibrated pick pose", "warn")
                    hover = reach = None
            if path_in is not None:
                steps = (lambda: self._run_path(path_in),)
            elif hover is not None and reach is not None:
                steps = (lambda: self.arm.move_to(hover), lambda: self.arm.move_to(reach))
            else:
                steps = (lambda: self.arm.pose("pick_ready"), self.arm.open_gripper,
                         lambda: self.arm.pose("pick_reach"))
            for step in steps:
                if not step():
                    return {"ok": False, "reason": "pick interrupted"}
            self._sleep(0.3)
            if not self.arm.close_gripper():
                return {"ok": False, "reason": "pick interrupted"}
            self._sleep(0.6)
            if path_in is not None:
                if not self._run_path(self._ik_path(self._up_to_pose("carry", z + dz), g_closed, "carry")):
                    return {"ok": False, "reason": "pick interrupted"}
            elif hover is not None:
                if not self.arm.move_to(dict(hover, gripper=g_closed)):
                    return {"ok": False, "reason": "pick interrupted"}
            if not self.arm.pose("carry"):
                return {"ok": False, "reason": "pick interrupted"}
        finally:
            self.light.set("estop" if self.guard.estop else "stopped")
        self.holding = number if number is not None else -1
        if self.keepout is not None and self.nav is not None:
            self.keepout.picked(self.nav.pose(), target_xy or self._pose_point("pick_reach"))
        return {"ok": True, "reason": "picked"}

    def _square_up(self, ok, target_xy, why, gc):
        """The jaws grip a vertical vial square only where the forearm hangs vertical (ArmIK.vertical_reach).
        If the centred vial is farther or nearer than that, drive the difference straight (through the vial
        keep-out) and centre again. -> (ok, target_xy, reason)."""
        r_v = self.ik.vertical_reach(float(self.ik.k["grasp_z_cm"]))
        for _ in range(int(gc["max_repositions"])):
            if not ok or r_v is None or abs(target_xy[0]) >= r_v:
                break
            want_y = (r_v * r_v - target_xy[0] ** 2) ** 0.5
            dy = target_xy[1] - want_y
            if abs(dy) <= gc["square_tolerance_cm"]:
                break
            d = self.cfg["drive"]
            ms = int(1000.0 * abs(dy) / d["forward_cm_per_s"])
            res = self.drive("forward" if dy > 0 else "back", ms, d["speed"], approach=True)
            if not res.get("ok") or res.get("reason") not in ("time", "MOVE_DONE", "done"):
                return False, target_xy, f"could not move {abs(dy):.1f} cm to square up ({res.get('reason')})"
            self.grasp.moved.append(round(dy, 2))
            ok, target_xy, why = self.grasp.centre(target_xy[0], want_y)
        if ok and r_v is not None and abs(target_xy[0]) < r_v:
            off = target_xy[1] - (r_v * r_v - target_xy[0] ** 2) ** 0.5
            if abs(off) > gc["square_tolerance_cm"] + 0.3:
                return False, target_xy, f"the vial stays {off:+.1f} cm off the square grasp reach"
        return ok, target_xy, why

    # ------------------------------------------------------------------ straight-line arm moves (wrist arms)
    def _travel_z(self):
        return float(self.ik.k.get("travel_z_cm", 25.0))

    def _down_to(self, tx, ty, hover_z, reach_z):
        return self.ik.via_travel(self.arm.angles, tx, ty, hover_z, reach_z)

    def _up_to_pose(self, pose, hover_z):
        """Waypoints from the reach point: straight up through hover_z to the travel height, then across to the
        named pose's fingertip point."""
        x0, y0, _ = self.ik.forward(self.arm.angles)
        px, py, pz = self.ik.forward(dict(zip(JOINTS,
                                               self.cfg["arm"]["poses"][pose])))
        top = max(hover_z, self._travel_z(), pz)
        return [(x0, y0, hover_z), (x0, y0, top), (px, py, top), (px, py, pz)]

    def _ik_path(self, waypoints, gripper, end_pose=None):
        """Straight-line path; with end_pose, the telescoping forearm then slides (fingertips still) to that named
        pose's length, so the final joint move to the pose does not swing the fingertips (D39)."""
        path = self.ik.line_path(self.arm.angles, waypoints, gripper)
        if end_pose and path:
            pose = dict(zip(JOINTS, self.cfg["arm"]["poses"][end_pose]))
            path += self.ik.slide_to(path[-1], self.ik.forearm_of(pose), gripper, self.ik.upper_of(pose))
        return path

    def _run_path(self, path):
        dt = self.ik.path_step_s()
        for angles in path:
            if not self.arm.move_to(angles):
                return False
            self._sleep(dt)
            if self.arm.abort.is_set():
                return False
        return True

    def _pose_point(self, pose):
        x, y, _ = self.ik.forward(dict(zip(("base", "shoulder", "elbow"), self.cfg["arm"]["poses"][pose][:3])))
        return (x, y)

    def _vial_tilt(self, angles):
        """Degrees the held vial leans from upright in this pose (no wrist: the vial is in line with the forearm,
        upright when the forearm points straight down)."""
        q1 = self.ik._geo("shoulder", angles["shoulder"])
        q2 = self.ik._geo("elbow", angles["elbow"])
        return abs((q1 - q2) + 90.0)

    def do_place(self, platform=None, target_xy=None, surface_z_cm=None):
        """Set the held vial down at target_xy on a surface surface_z_cm above the robot's floor (default
        arm.ik.place_z_cm, the raised plate; 0 = back on the desk). It is released 0.5 cm above the surface."""
        self.say(f"Placing bottle {self.holding} on platform {platform if platform is not None else '?'}")
        self.light.set("arm")
        try:
            g_open = self.arm.gripper_open
            g_closed = self.arm.gripper_closed
            hover = reach = None
            if target_xy is not None:
                try:
                    tx, ty = float(target_xy[0]), float(target_xy[1])
                    surface = float(self.ik.k.get("place_z_cm", 0.0) if surface_z_cm is None else surface_z_cm)
                    z = float(self.ik.k["grasp_z_cm"]) + surface + 0.5
                    dz = float(self.ik.k["approach_dz_cm"])
                    hover = self.ik.inverse(tx, ty, z + dz, g_closed)
                    reach = self.ik.inverse(tx, ty, z, g_closed)
                except Unreachable as exc:
                    self.say(f"IK place fallback ({exc}); using calibrated place pose", "warn")
                    hover = reach = None
                if reach is not None and not self.ik.has_wrist:
                    tilt = self._vial_tilt(reach)
                    if tilt > float(self.ik.k.get("max_place_tilt_deg", 5.0)):
                        # no wrist: the vial is upright only with the forearm pointing straight down, which the
                        # short arm (D43) reaches ~12.5 cm ahead of the base at plate height. Released tilted, a
                        # vial can fall over (Webots 2026-12-21: 20 deg at 18 cm). Keep holding it instead.
                        self.say(f"Not placing: the arm would release the vial tilted {tilt:.0f} deg at "
                                 f"{ty:.0f} cm ahead - holding it", "error")
                        return {"ok": False, "reason": f"the arm cannot set the vial down upright {ty:.0f} cm ahead "
                                                       f"(it would tilt {tilt:.0f} deg) - still holding it"}
                    # come down with the vial upright the whole way: turn the base at the carry height, then one
                    # straight joint move to the release pose. Every upright pose has elbow = shoulder - 20 (servo
                    # degrees), so the straight move between two of them stays upright. The IK hover above the
                    # point leaned the vial ~10 deg on the way down (Webots, 2026-12-21).
                    carry = dict(zip(JOINTS, self.cfg["arm"]["poses"]["carry"]))
                    above = dict(reach, shoulder=carry["shoulder"], elbow=carry["elbow"])
                    if self._vial_tilt(above) <= 1.0:
                        hover = above

            path_in = None
            if hover is not None and self.ik.has_wrist:
                try:
                    path_in = self._ik_path(self._down_to(tx, ty, z + dz, z), g_closed)
                except Unreachable as exc:
                    self.say(f"IK place fallback ({exc}); using calibrated place pose", "warn")
                    hover = reach = None
            if path_in is not None:
                steps = (lambda: self._run_path(path_in),)
            elif hover is not None and reach is not None:
                steps = (lambda: self.arm.move_to(hover), lambda: self.arm.move_to(reach))
            else:
                steps = (lambda: self.arm.pose("place_ready"), lambda: self.arm.pose("place_reach"))
            for step in steps:
                if not step():
                    return {"ok": False, "reason": "place interrupted"}
            self._sleep(0.3)
            if not self.arm.open_gripper():
                return {"ok": False, "reason": "place interrupted"}
            self._sleep(0.5)
            if path_in is not None:
                after_steps = (lambda: self._run_path(self._ik_path(self._up_to_pose("home", z + dz), g_open, "home")),
                               self.arm.close_gripper, lambda: self.arm.pose("home"))
            elif hover is not None:
                after_steps = (lambda: self.arm.move_to(dict(hover, gripper=g_open)), self.arm.close_gripper,
                               lambda: self.arm.pose("home"))
            else:
                after_steps = (lambda: self.arm.pose("place_ready"), self.arm.close_gripper, lambda: self.arm.pose("home"))
            for step in after_steps:
                if not step():
                    return {"ok": False, "reason": "place interrupted"}
        finally:
            self.light.set("estop" if self.guard.estop else "stopped")
        self.holding = None
        if self.keepout is not None and self.nav is not None:
            self.keepout.placed(self.nav.pose(), target_xy or self._pose_point("place_reach"))
        return {"ok": True, "reason": "placed"}

    # ------------------------------------------------------------------ radar
    def _radar_sample(self):
        d = self.sensors.get("dist_cm")
        if d is not None:
            self.radar.append((time.time(), self.heading_deg, d))
            if self.nav is not None:
                self.nav.add_range(d)

    def scan(self, span_deg=60, step_deg=20):
        """Pivot in small validated steps, sampling the ultrasonic sensor, then return to the start heading."""
        d = self.cfg["drive"]
        offsets = list(range(-span_deg, span_deg + 1, step_deg))
        results, cur = [], 0
        for off in offsets:
            delta = off - cur
            if delta:
                r = self.request({"type": "drive", "direction": "right" if delta > 0 else "left",
                                  "angle_deg": abs(delta), "_override": True}, "manual" if self.mode == "manual" else "auto")
                if not r["ok"]:
                    break
                cur = off
            time.sleep(0.25 / self.time_scale)
            self._radar_sample()
            results.append((off, self.sensors.get("dist_cm")))
        if cur:
            self.request({"type": "drive", "direction": "left" if cur > 0 else "right", "angle_deg": abs(cur),
                          "_override": True}, "manual" if self.mode == "manual" else "auto")
        return {"ok": True, "reason": "scan complete", "samples": results}

    # ------------------------------------------------------------------ mode / mission
    def set_mode(self, mode):
        if mode == self.mode:
            return {"ok": True, "reason": f"already {mode}"}
        self.mode = mode
        self.stop()
        if mode == "manual" and self.mission:
            self.mission.pause("switched to manual")
        self.say(f"Mode set to {mode.upper()}")
        return {"ok": True, "reason": f"mode {mode}"}

    def mission_op(self, op, targets=None):
        if self.mission is None:
            return {"ok": False, "reason": "mission not available"}
        if op == "start":
            if self.mode != "auto":
                self.set_mode("auto")
            return self.mission.start(targets)
        if op == "pause":
            return self.mission.pause("operator")
        if op == "resume":
            if self.mode != "auto":
                self.set_mode("auto")
            return self.mission.resume()
        if op == "reset":
            return self.mission.reset()
        if op == "stop":
            return self.mission.stop("operator")
        if op == "click":
            if self.mode != "auto":
                self.set_mode("auto")
            return self.mission.start_click()
        if op == "return_home":
            if self.mode != "auto":
                self.set_mode("auto")
            return self.mission.return_home()
        return {"ok": False, "reason": f"unknown mission op {op}"}

    # ------------------------------------------------------------------ status
    def snapshot(self):
        return {
            "mode": self.mode, "estop": self.guard.estop, "estop_reason": self.guard.estop_reason,
            "dist_cm": self.sensors["dist_cm"], "battery_pct": self.sensors["batt_pct"],
            "battery_v": self.sensors["batt_v"], "comms_ok": self.sensors["comms_ok"],
            "power_mode": self.cfg["battery"].get("mode", "battery"),
            "supply_ok": (self.sensors["batt_v"] is None
                          or self.sensors["batt_v"] >= float(self.cfg["battery"].get("supply_min_v", 17.0))),
            "prox": self.sensors.get("prox"),
            "edge": {"front": self.sensors.get("edge_front", False), "rear": self.sensors.get("edge_rear", False),
                     "contact": self.sensors.get("contact", False)},
            "holding": self.holding, "moving": self.moving, "light": self.light.state,
            "light_rgb": [round(c, 2) for c in self.light.rgb], "arm": self.arm.snapshot(),
            "heading_deg": round(self.heading_deg % 360, 1),
            "radar": [[round(h - self.heading_deg, 1), d] for _, h, d in list(self.radar)[-60:]],
            "log": [{"t": e["t"], "level": e["level"], "msg": e["msg"]} for e in list(self.log)[-25:]],
            "simulated": bool(self.link.simulated),
        }
