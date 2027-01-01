"""Autonomous mission: find numbered bottles, pick them one after another and place each on the platform slot
with the same number, repeating until every bottle is arranged.

State machine (FEF-AI4SD spec)
  IDLE -> SEARCH -> DETECT -> TRACK -> APPROACH -> ALIGN -> PICK -> TRANSPORT -> DROP -> VERIFY -> SEARCH ...
                                                                                          ... -> COMPLETE
  SEARCH     360 deg sweeps for bottles; relocates toward open space when a sweep finds nothing
  DETECT     a bottle candidate is visible but its number is not confirmed: move closer until it is read
  TRACK      number confirmed: lock on to that track ID and turn to face it
  APPROACH   drive toward it (re-aimed every pulse); A* detour when the ultrasonic finds an obstacle in the way
  ALIGN      short pulses + tight centring at pick distance
  PICK       arm sequence (validated); optional camera check that the bottle left the floor
  TRANSPORT  carry it: find the slot with the same number, then drive to it (object-lost check while carrying)
  DROP       place it
  VERIFY     back off and confirm the bottle is on the slot (camera) -> registry status verified / delivered
  RETURN_HOME  back to where the mission started, round the vials, after a bottle was put on the plate
               (mission.return_home_at_end); as an operator command: A* back to the odometry origin
  PAUSED / FAILED

The mission never talks to hardware: every movement is a request to the RobotController, which passes it
through the safety validator.  It reads the same observation dict whether the source is the real camera or
the simulator.
"""
import math
import threading
import time
from collections import defaultdict
from typing import Any

from ..core.settings import turn_ms
from ..vision.label_book import LabelBook, facing
from ..vision.plate_row import PlateRow, arm_to_odom, edge_row_point, odom_to_arm, plate_edge, plate_row_config
from .monitor import FailureMonitor

LOOK_CM = (47.0, 43.5, 40.0, 36.5)      # labels are read from these distances (chassis centre to vial, D47)
ROW_DEEP_CM = 10.0                      # a vial this far behind the nearest one stands in another row
LOOK_BEHIND_CM = 8.0                    # to read a label from there, a vial of the next row may seem this near behind (map error)
CLICK_STATES = ("TRACK", "APPROACH", "ALIGN", "PICK", "TRANSPORT", "DROP")
STATES = ("IDLE", "SEARCH", "DETECT", "TRACK", "APPROACH", "ALIGN", "PICK", "TRANSPORT", "DROP", "VERIFY",
          "COMPLETE", "RETURN_HOME", "PAUSED", "FAILED")


class Mission:
    def __init__(self, cfg, ctrl, feed, memory, registry=None, nav=None):
        self.full_cfg = cfg
        self.registry, self.nav = registry, nav
        self.labels = LabelBook()                    # which number stands where (filled by the app, D47)
        self.can_read_labels = False                 # the app has a label reader feeding `labels`
        self.targeting: Any = None                   # ClickTargeting (set by the app)
        self.workbench: Any = None                   # WorkbenchOverlay (set by the app)
        self.camera: Any = None                      # CameraManager (set by the app)
        self.desk: Any = None                        # DeskRoute (set by the app; None in the built-in simulator)
        self.start_pose = None                       # odometry pose the running (or last) mission started from
        self.before_start: Any = None                # called before a run starts (Webots: robot moved by hand?)
        self.click_mode = False
        self.cfg = cfg["mission"]
        self.drive_cfg = cfg["drive"]
        self.ctrl, self.feed, self.mem = ctrl, feed, memory
        self.settle_s = float(self.cfg.get("settle_s", 0.35))
        self.state, self.detail = "IDLE", "waiting for start"
        self._resume_state = None
        self._thread = None
        self._quit = threading.Event()
        self._paused = threading.Event()
        self.monitor = FailureMonitor(cfg, memory, ctrl.say)    # execution monitor (see monitor.py)
        self._reset_progress()

    # ------------------------------------------------------------------ control API
    def _reset_progress(self):
        self.targets = None
        self.done, self.failed, self.seen = set(), set(), set()
        self.attempts = defaultdict(int)
        self.target = None
        self.swept = 0.0
        self.sweeps = 0
        self.lost = 0
        self.dwell = 0
        self.backoffs = 0
        self.target_track = None
        self.track_ref = None
        self.ignored = set()
        self.blocked = {}                            # bottle number -> why it cannot be reached right now
        self.sweep_profile = []                      # (angle from sweep start, ultrasonic cm) for exploring
        self.scan_heading = 0.0                      # heading turned since the sweep started (+ right)
        self.scan_sign = 1                           # sweep direction: +1 right, -1 left (when a vial blocks)
        self.turn_backoffs = 0
        self.unl_tries = 0
        self.turn_refused = False
        self.target_odom = None                      # (bottle number, odometry xy, time) last seen by the camera
        self.last_range = None
        self.state_since = time.time()
        self.started_at = None
        self.finished_reason = None
        self.steps = 0
        self.last_obs_ts = 0.0
        self.phase = "find"                          # TRANSPORT sub-phase: find the slot / go to it
        self.nav_fail = 0                            # consecutive failed drive pulses (navigation error check)
        self.detour = []                             # A* waypoints being followed
        self.verify_ref = None
        self.route = None                            # legs round the vials still to drive (desk_route.py)
        self.route_fail = 0
        self.lane_tries = 0                          # times it backed out of a lane with this vial
        self.lane_x = None                           # odometry x of the lane driven to that spot
        self.back_turned = False
        self.retreats = 0                            # times it drove back out of the gap before the plate with this vial
        self.taken_seen = 0
        self.placed = 0                              # objects this task has put on the plate
        self.after_return = None                     # (how to end, why, ok) once it is back where it started
        self.home_steps = 0
        self.auto_run = False                        # "auto start" for one vial: see _auto_search
        self.looks = {}                              # numbered start: how often it stood in front of a place to read it
        self.surveyed = []                           # numbered start: x of the places it stood at to look for more vials
        self.number_tries = defaultdict(int)         # bottle number -> failed picks
        self.auto_vial = None                        # odometry point of the vial it is going for
        self.vials_tried = []                        # map positions of vials gone to and not picked (this bottle)
        self.deferred_at = {}                        # bottle -> pose it could not be reached from
        self.row_node = None                         # workbench node of the front-row spot being placed on
        self.spot_asked = False                      # the operator named row_node: never use another without asking
        self.row_target = None                       # odometry point of the front-row spot being placed on
        self.row_used = []                           # front-row spots this run has filled (odometry)
        self.row_confirmed_t = 0.0                   # last time a free front-row dot was seen at row_target
        self.row_bare = None                         # odometry point of the spot whose set-down place was last seen bare
        self.row_looks = 0                           # times it backed up at the plate to look at that place
        self.row_read = None                         # odometry point of the spot whose printed number was last read as row_node
        self.row_other = 0                           # frames in a row in which another number stood there
        self.row_replan = False                      # the printed numbers showed the robot was well off to the side
        self.row_blocked = 0                         # forward pulses toward the plate stopped by an obstacle
        if hasattr(self, "monitor"):
            self.monitor.reset()

    def start(self, targets=None):
        if self._thread and self._thread.is_alive():
            if self.state == "PAUSED":
                return self.resume()
            return {"ok": True, "reason": "mission already running"}
        t = targets if targets is not None else self.cfg.get("targets", "auto")
        t = None if t == "auto" else sorted(int(x) for x in t)
        desk = self.desk is not None and self.targeting is not None and self.nav is not None
        if desk and t is not None and self.ctrl.holding is not None and self.ctrl.holding not in t:
            h = self.ctrl.holding                        # never deliver another bottle than the one asked for
            return {"ok": False, "reason": f"the gripper still holds {f'bottle {h}' if h > 0 else 'a bottle (number not read)'}"
                                           ": start without numbers to put it on the plate first"}
        resumed = self._carries_on()
        self._reset_progress()
        self.click_mode = False
        self.targets = t
        self.labels.clear()                              # vials may have been moved since the last run
        self.mem.start_run("auto")
        if self.registry is not None:
            self.registry.reset(self.targets)
        self._quit.clear()
        self._paused.clear()
        self.started_at = time.time()
        if self.before_start is not None:
            self.before_start()
        self._remember_start(resumed)
        self.auto_run = desk and (int(self.cfg.get("bottles_per_run", 1)) == 1 if t is None else self.can_read_labels)
        if self.auto_run and self.targeting.place is not None:
            self.row_node = self.targeting.place.get("node")     # a destination already chosen is used
            self.spot_asked = self.row_node is not None
        if self.auto_run and self.ctrl.holding is not None:      # after a stopped run: carry on with that vial
            self.click_mode = True
            self.target = self.ctrl.holding if self.ctrl.holding > 0 else None
            self._set("TRANSPORT", "already holding a bottle - taking it to the plate")
        else:
            self._set("SEARCH", "looking for bottles")
            self._route_front()
        self.ctrl.arm.resume()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="mission")
        self._thread.start()
        self.ctrl.say(f"Mission started (targets: {self.targets or 'any bottle found'})")
        self.ctrl.emit("mission_started")
        return {"ok": True, "reason": "mission started"}

    def stop(self, why="operator"):
        """Stop the mission completely (motors stopped, arm holds). A held bottle stays in the gripper."""
        running = self._thread and self._thread.is_alive()
        self._quit.set()
        self._paused.clear()
        self.click_mode = False
        self.ctrl.stop()
        if running and self.state not in ("COMPLETE", "FAILED", "IDLE") and not self._close_return(f"stopped, {why}"):
            self.mem.end_run(f"stopped ({why})")
        self._set("IDLE", f"stopped ({why})")
        self.ctrl.emit("mission_stopped")
        return {"ok": True, "reason": "mission stopped"}

    def return_home(self):
        """Drive back to the start pose with A* (runs in the mission thread, AUTO mode)."""
        if self.nav is None:
            return {"ok": False, "reason": "navigation not available"}
        if self._thread and self._thread.is_alive():
            self._quit.set()
            self._thread.join(timeout=3)
        self._close_return("home was asked for")
        self._quit.clear()
        self._paused.clear()
        self.detour = []
        self.home_tries = 0
        self._set("RETURN_HOME", "planning a path to the start position")
        self.ctrl.emit("returning_home")
        self._thread = threading.Thread(target=self._loop, daemon=True, name="mission")
        self._thread.start()
        return {"ok": True, "reason": "returning home"}

    def pause(self, why="operator"):
        if self.state in ("IDLE", "COMPLETE", "FAILED", "PAUSED"):
            return {"ok": True, "reason": f"mission {self.state.lower()}"}
        self._resume_state = self.state
        self._paused.set()
        self._set("PAUSED", why)
        self.ctrl.stop()
        self.ctrl.say(f"Mission paused ({why})", "warn")
        return {"ok": True, "reason": "paused"}

    def resume(self):
        if self.state != "PAUSED":
            return {"ok": False, "reason": "mission is not paused"}
        if self.ctrl.guard.estop:
            return {"ok": False, "reason": "clear the emergency stop first"}
        self.ctrl.arm.resume()
        self._paused.clear()
        if self.after_return is not None:            # the operator may have moved it: plan the way back again
            self.route, self.detour, self.home_tries, self.home_steps, self.route_fail = None, [], 0, 0, 0
        else:
            self.row_bare, self.row_looks = None, 0  # the operator may have changed what stands on the plate
            self.row_read, self.row_other, self.row_replan = None, 0, False
            self._take_new_spot()
        self._set(self._resume_state or "SEARCH", "resumed")
        self.ctrl.say("Mission resumed")
        return {"ok": True, "reason": "resumed"}

    def _take_new_spot(self):
        """Resuming: use the front-row spot the operator selected while the mission was paused, if any."""
        place = self.targeting.place if self.desk is not None and self.targeting is not None else None
        node = place.get("node") if place else None
        if node is None or node == self.row_node or self._resume_state in ("DROP", "VERIFY"):
            return                                   # (already setting the vial down: too late to change)
        self.row_node, self.spot_asked = node, True
        self.row_target = self.route = None
        self.lane_tries = self.route_fail = self.taken_seen = 0
        self.ctrl.say(f"Going to front-row spot {node} instead")

    def reset(self):
        self._quit.set()
        self._paused.clear()
        self.ctrl.stop()
        self._close_return("reset")
        self._reset_progress()
        self._set("IDLE", "reset")
        return {"ok": True, "reason": "mission reset"}

    def shutdown(self):
        self._quit.set()

    # ------------------------------------------------------------------ internals
    def _set(self, state, detail=""):
        self.state, self.detail, self.state_since = state, detail, time.time()
        ko = getattr(self.ctrl, "keepout", None)
        if state not in ("TRANSPORT", "DROP", "PAUSED") and ko is not None and hasattr(ko, "clear_plate"):
            ko.clear_plate()                         # only while driving to the plate (odometry drifts)
        if self.camera is not None and hasattr(self.camera, "set_active"):
            # Always the front camera. ALIGN, PICK (squaring up), DROP (backing off) and VERIFY all drive, and every
            # AUTO pulse waits for fresh front-camera frames for the vial keep-out map: with the wrist camera active
            # the map starved and each pulse was refused (Webots, 2026-12-20). Their code also reads front-camera
            # geometry (bearings, the floor calibration). The grasp check fetches its own wrist frames
            # (App._grab_wrist switches over for those frames only).
            try:
                self.camera.set_active("front")
            except Exception:
                pass

    # ---- back to where the mission started (D48)
    def _carries_on(self):
        """Does the task about to start belong to the one before (vial still in the gripper, or it was on its way back)?
        Then "where it started" is still where that one did."""
        return self.start_pose is not None and (self.ctrl.holding is not None or self.after_return is not None
                                                and self.state not in ("COMPLETE", "FAILED"))

    def _remember_start(self, resumed=False):
        if self.nav is not None and not resumed:
            self.start_pose = tuple(self.nav.pose())

    def _close_return(self, why):
        """The drive back is broken off: the task itself was already done. -> was there one?"""
        if self.after_return is None or self.state in ("COMPLETE", "FAILED"):
            return False
        self.mem.end_run(f"{self.after_return[1]}; not driven back to the start ({why})")
        self.after_return = None
        return True

    def _go_back(self, end, why, ok):
        """After something was put on the plate: first drive back to where the mission started, then `end`(why, ok).
        -> False if there is nothing to drive back for (or it has just done so)."""
        if (not self.cfg.get("return_home_at_end") or self.nav is None or self.start_pose is None or not (self.placed or self.done)
                or self.ctrl.holding is not None or self.after_return is not None):
            return False
        self.after_return = (end, why, ok)
        self.click_mode, self.route, self.detour = False, None, []
        self.home_tries = self.home_steps = self.route_fail = 0
        self.ctrl.say(f"{why[:1].upper()}{why[1:]} - driving back to where the mission started")
        self.ctrl.emit("returning_home")
        self._set("RETURN_HOME", "driving back to where the mission started")
        return True

    def _returned(self, problem=None):
        end, why, ok = self.after_return
        self.route = None
        if problem is None:
            end(f"{why}; back where it started", ok)
        else:
            self.ctrl.say(f"Could not drive all the way back to the start: {problem}", "warn")
            end(f"{why}; not all the way back at the start ({problem})", ok)
        self.after_return = None                     # over: the next mission has its own start

    def _desk_return(self):
        """One step of the way back, round the vials."""
        pose = self.nav.pose()
        self.home_steps += 1
        if self.home_steps > 150:
            return self._returned("it took too many steps")
        if self.route is None:
            self.home_tries += 1
            self.route = self.desk.route_back(pose, self._desk_vials(), self.start_pose)
        if self.route:
            return self._route_step("back to where the mission started")
        off = math.hypot(pose[0] - self.start_pose[0], pose[1] - self.start_pose[1])
        if off <= 8.0:
            return self._returned()
        if self.home_tries < 2:                      # the camera corrected the pose on arrival: once more
            self.route = None
            return
        self._returned(f"{off:.0f} cm away from it")

    def _finish(self, reason, ok=True):
        if not reason.startswith("internal error") and self._go_back(self._finish, reason, ok):
            return
        self.finished_reason = reason
        self._set("COMPLETE" if ok else "FAILED", reason)
        self.ctrl.stop()
        self.ctrl.light.set("done" if ok else "stopped")
        self.mem.end_run(reason)
        self.ctrl.say(f"Mission {'complete' if ok else 'failed'}: {reason}", "info" if ok else "error")
        self.ctrl.emit("mission_complete" if ok else "waiting")
        self._quit.set()

    def _loop(self):
        while not self._quit.is_set():
            if self._paused.is_set() or self.state == "PAUSED" or self.ctrl.guard.estop or self.ctrl.mode != "auto":
                if self.ctrl.guard.estop and self.state not in ("PAUSED", "IDLE"):
                    self.pause("emergency stop")
                time.sleep(0.1)
                continue
            obs = self._fresh_obs()
            if obs is None:
                if time.time() - self.state_since > 15 and self.state != "PICK":
                    self.ctrl.say("No fresh camera frames", "warn")
                    self.state_since = time.time()
                continue
            if time.time() - self.state_since > float(self.cfg["state_timeout_s"]) and self.state in (
                    "DETECT", "TRACK", "APPROACH", "ALIGN", "TRANSPORT"):
                self._timeout()
                continue
            if self.registry is not None:
                self._registry_status(obs)
            ko = getattr(self.ctrl, "keepout", None)
            if ko is not None and ko.moved_ok_t > self.ctrl.last_motion_end:
                self.monitor.strikes, self.monitor._pending = 0, None    # the vials in view show that it moved
            v = self.monitor.after_move(getattr(self.feed, "frame", None), self.ctrl.sensors.get("dist_cm"), self.state)
            if not v.ok:
                self._handle_stuck(v)
                continue
            try:
                self.steps += 1
                prefix = "_c_" if self.click_mode and self.state in CLICK_STATES else "_s_"
                getattr(self, prefix + self.state.lower())(obs)
            except Exception as exc:                          # keep the robot safe on any bug
                self.ctrl.say(f"Mission error in {self.state}: {exc!r}", "error")
                self._finish(f"internal error in {self.state}: {exc}", ok=False)

    def _fresh_obs(self):
        need = max(self.ctrl.last_motion_end + self.settle_s, self.last_obs_ts)
        obs = self.feed.wait_newer(need, timeout=1.0)
        if obs is None:
            return None
        if time.time() - obs["timestamp"] > float(self.cfg["frame_max_age_s"]) + 2:
            return None
        self.last_obs_ts = obs["timestamp"]
        return obs

    def _timeout(self):
        if self.click_mode:
            return self._click_end(f"timed out in {self.state}", ok=False)
        n = self.target
        self.ctrl.say(f"Timed out in {self.state} (target {n})", "warn")
        if self.state == "DETECT":
            self.ignored.add(self.target_track)
            self.target_track = None
            self._set("SEARCH", "candidate timed out")
        elif self.state != "TRANSPORT":
            self._bottle_failed(n, "timeout while approaching")
        else:
            self._drop_failed("could not reach the platform slot")

    # ---- helpers
    def _pulse(self, direction, ms, approach=False):
        self.monitor.begin_move(direction, ms, getattr(self.feed, "frame", None), self.ctrl.sensors.get("dist_cm"))
        r = self.ctrl.request({"type": "drive", "direction": direction, "ms": int(ms), "approach": approach}, "auto")
        self.monitor.end_move(r)
        return self._track_nav(r)

    def _track_nav(self, r):
        """Navigation-error safety rule: several drive pulses in a row that fail for a reason other than an
        obstacle (link timeout, refused, Arduino error) -> stop and pause instead of driving blind.
        Table edge (proximity sensors) -> pause at once: autonomous recovery next to a drop is not attempted."""
        if str(r.get("reason", "")).startswith("edge"):
            self.nav_fail = 0
            self.ctrl.stop()
            self.ctrl.say("Table edge detected - mission paused. Drive the robot back onto the table, then resume.", "error")
            self.pause("table edge")
            return r
        if str(r.get("reason", "")).startswith("obstacle"):
            r = dict(r, reason="obstacle")         # firmware stop or validator refusal: an obstacle, not a fault
        if r.get("ok") or r.get("reason") == "obstacle":
            self.nav_fail = 0
        else:
            self.nav_fail += 1
            if self.nav_fail >= int(self.cfg.get("nav_error_pulses", 4)):
                self.nav_fail = 0
                self.ctrl.say(f"Navigation error: {r.get('reason')} on several drive pulses - stopping", "error")
                self.ctrl.memory.event("safety", {"rule": "navigation_error", "reason": r.get("reason")}, "error")
                self.pause("navigation error")
        if r.get("reason") == "obstacle":
            self.ctrl.emit("obstacle")
        return r

    def _drive_with_limit(self, direction, ms, limit):
        """Forward pulse whose Arduino-side stop limit is `limit` cm (final approach)."""
        v = self.ctrl.guard.validate({"type": "drive", "direction": direction, "ms": int(ms), "approach": True},
                                     "auto", self.ctrl.ctx())
        if not v.ok:
            return self._track_nav({"ok": False, "reason": v.reason})
        self.monitor.begin_move(direction, v.action["ms"], getattr(self.feed, "frame", None), self.ctrl.sensors.get("dist_cm"))
        r = self.ctrl.drive(direction, v.action["ms"], v.action["speed"], approach=True, stop_limit_cm=limit)
        self.monitor.end_move(r)
        return self._track_nav(r)

    # ---- execution monitor reactions (main/monitor.py)
    def _handle_stuck(self, v):
        """Wheels stuck or slipping: back off and turn a little; pause for the operator if it keeps happening."""
        self.ctrl.say(f"Wheels stuck or slipping: {v.reason}", "warn")
        self.ctrl.stop()
        if v.action == "pause":
            self.pause("wheels stuck - check the robot and the floor")
            return
        self.ctrl.request({"type": "drive", "direction": "back", "ms": 400}, "auto")
        side = "left" if (self.monitor.counts["stuck"] % 2) else "right"
        self.ctrl.request({"type": "drive", "direction": side, "angle_deg": 20}, "auto")
        self.detour = []

    def _predicted_bearing(self, ref):
        """Bearing of a target seen at (bearing, range, heading) after the turns made since. A turn changes
        the tracker ID of everything in view, so matching on the old bearing never found the target again."""
        bearing, heading = ref[0], (ref[2] if len(ref) > 2 else None)
        now = self._heading()
        if heading is None or now is None:
            return bearing
        return ((bearing - (now - heading) + 180.0) % 360.0) - 180.0

    def _heading(self):
        """Odometry heading (deg, + right), or None without a navigator."""
        return self.nav.pose()[2] if self.nav is not None else None

    def _target_lost(self, key, back_state="SEARCH", back_detail="target lost"):
        """Turn back toward where the target was last seen before giving up on it. Returns True if a
        re-acquire turn was made (the mission stays in its state)."""
        v = self.monitor.lost_target(key, self.state, heading=self._heading())
        self.lost = 0
        if v.action == "reacquire":
            t = v.data["turn_deg"]
            self.ctrl.say(f"Lost sight of {key} - turning {t:+.0f} deg toward where it was last seen", "warn")
            if abs(t) >= float(self.cfg["center_tolerance_deg"]):
                self.ctrl.request({"type": "drive", "direction": "right" if t > 0 else "left", "angle_deg": abs(t)}, "auto")
            else:
                self._pulse("back", 400)                 # straight ahead but not visible: step back to see it
            return True
        self.ctrl.say(f"Lost sight of {key}", "warn")
        return False

    def _number_conflict(self, obs, kind):
        """Wrong-number guard before PICK (kind 'bottle') and DROP (kind 'slot'). Returns True if handled."""
        n = self.target
        items, off = (obs["bottles"], "pick_offset_deg") if kind == "bottle" else (obs["markers"], "place_offset_deg")
        v = self.monitor.number_conflict(items, n, float(self.cfg.get(off, 0.0)), self.state, kind)
        if v.ok:
            return False
        self.ctrl.say(f"Number check failed: {v.reason}", "warn")
        if v.action == "give_up":
            if kind == "bottle":
                self._bottle_failed(n, "number could not be confirmed at pick distance")
            else:
                self._drop_failed(f"slot {n} could not be confirmed")
            return True
        self._pulse("back", 600)                          # step back so the reader sees the labels again
        if kind == "bottle":
            self._set("TRACK", f"re-reading bottle {n} ({v.reason})")
        else:
            self.phase = "find"
            self._set("TRANSPORT", f"re-reading slot {n} ({v.reason})")
        return True

    def _approach_ms(self, remaining_cm):
        """Pulse length for the remaining distance: long when far, short near the target (re-aimed every pulse)."""
        cap = 900.0 if remaining_cm > 30 else float(self.drive_cfg["pulse_ms"])
        return max(120.0, min(cap, remaining_cm / self.drive_cfg["forward_cm_per_s"] * 1000.0 * 0.6))

    def _min_turn_deg(self):
        from ..core.settings import turn_deg
        return float(turn_deg(self.drive_cfg, 120))

    def _turn_ms(self, bearing):
        ms = turn_ms(self.drive_cfg, abs(bearing) * 0.8)
        return max(120, min(600, ms))

    def _turn_to(self, bearing):
        """One corrective turn pulse if needed. Returns True when already centred. Sets self.turn_refused when
        the vial keep-out refused the turn (retrying it every tick only repeats the refusal)."""
        self.turn_refused = False
        if abs(bearing) <= float(self.cfg["center_tolerance_deg"]):
            return True
        side = "right" if bearing > 0 else "left"
        r = self._pulse(side, self._turn_ms(bearing))
        self.turn_refused = r.get("reason") == "obstacle" and self._keepout_refused(side)
        return False

    def _wanted(self, number):
        return number not in self.done and number not in self.failed and (self.targets is None or number in self.targets)

    def _find(self, obs, kind, number):
        items = [d for d in obs[kind] if d.get("stable_number") == number]
        return max(items, key=lambda d: d["box"][3] - d["box"][1]) if items else None

    def _distance(self, det):
        """Prefer the ultrasonic distance when it agrees with the camera estimate (it is looking at the target)."""
        us = self.ctrl.sensors.get("dist_cm")
        est = det.get("range_cm_est")
        if us is not None and est is not None and abs(us - est) < max(15.0, 0.6 * est):
            return us
        return est if est is not None else us

    def _explore(self):
        """A full sweep found nothing: relocate toward the most open direction seen by the ultrasonic sensor that
        the vial keep-out map also allows (the HC-SR04 does not see vials, so it alone led into the vial rows)."""
        prof = self.sweep_profile
        cands = [(120.0, 90.0)]
        if len(prof) >= 4:
            ds = [d if d is not None else 250.0 for _, d in prof]
            n = len(ds)
            smooth = [(ds[i - 1] + ds[i] + ds[(i + 1) % n]) / 3.0 for i in range(n)]
            cands = sorted(((prof[i][0], smooth[i]) for i in range(n)), key=lambda c: -c[1])
        self.sweep_profile = []
        d = self.drive_cfg
        ko, nav = getattr(self.ctrl, "keepout", None), getattr(self.ctrl, "nav", None)
        for ang, free in cands:
            turn = ((ang - self.scan_heading + 180.0) % 360.0) - 180.0
            dist = max(15.0, min(float(self.cfg.get("explore_cm", 45.0)) + 15.0, 0.5 * free - 5.0))
            if ko is not None and nav is not None:
                px, py, ph = nav.pose()
                side = "right" if turn > 0 else "left"
                if abs(turn) > 5 and not ko.check(side, turn_ms(d, abs(turn)), d["turn_speed"], (px, py, ph))[0]:
                    continue
                ok, ms_ok, _ = ko.check("forward", 1000.0 * dist / d["forward_cm_per_s"], d["speed"], (px, py, ph + turn))
                dist = min(dist, ms_ok / 1000.0 * d["forward_cm_per_s"]) if ok else 0.0
                if dist < 15.0:
                    continue
            self.ctrl.say(f"No bottle around here (full 360 deg scan) - relocating toward the most open direction ({turn:+.0f} deg, {free:.0f} cm free)")
            if abs(turn) > 5:
                self.ctrl.request({"type": "drive", "direction": "right" if turn > 0 else "left", "angle_deg": abs(turn)}, "auto")
            self.ctrl.request({"type": "drive", "direction": "forward", "distance_cm": dist}, "auto")
            self.scan_heading = 0.0
            return
        self.ctrl.say("No bottle around here (full 360 deg scan) and no direction clear of the vials to relocate to - scanning again")

    def _keepout_refused(self, direction, within_s=1.0):
        ko = getattr(self.ctrl, "keepout", None)
        last = ko.last_refusal if ko is not None else None
        return bool(last) and last["direction"] == direction and time.time() - last["t"] < within_s

    def _off_desk(self, b):
        """A detection beyond the desk's edge (a floor tile taken for a vial): never drive toward it."""
        ko, p2w = getattr(self.ctrl, "keepout", None), getattr(self.targeting, "p2w", None)
        if self.desk is None or ko is None or p2w is None:
            return False
        xy = ko.locate(b.get("box"), self.nav.pose(), p2w)
        return xy is not None and self.desk.off_desk(*xy)

    def _reach_blocked(self, b):
        """Is the straight path to bottle detection `b` blocked by another mapped vial? -> a short reason, or None
        (also None when there is no vial map, floor calibration or navigator to tell)."""
        ko = getattr(self.ctrl, "keepout", None)
        p2w = getattr(self.targeting, "p2w", None) or getattr(self.ctrl, "p2w", None)
        if ko is None or self.nav is None or p2w is None:
            return None
        pose = self.nav.pose()
        xy = ko.locate(b.get("box"), pose, p2w)
        hit = ko.reach_blocker(pose, xy, float(self.cfg["pick_distance_cm"])) if xy is not None else None
        if hit is None:
            return None
        vx, vy = hit
        return f"another vial is in the way ({abs(vx):.0f} cm {'right' if vx >= 0 else 'left'}, {abs(vy):.0f} cm ahead)"

    def _defer(self, n, why):
        """Leave bottle n for later (another vial blocks the way; once that one is picked, it may be reachable)."""
        if self.blocked.get(n) is None:
            self.ctrl.say(f"Bottle {n} cannot be reached from here: {why} - picking reachable bottles first", "warn")
        self.blocked[n] = why
        if self.nav is not None and self.desk is not None:
            self.deferred_at[n] = self.nav.pose()
        if self.registry is not None:
            self.registry.set_status("bottle", n, "seen")
        self.target, self.target_track, self.detour = None, None, []
        self.lost, self.dwell = 0, 0
        self._set("SEARCH", f"bottle {n} blocked by other vials")

    def _search_turn(self, step_deg=30, explore=False):
        if explore:
            time.sleep(0.05)
            self.sweep_profile.append((self.scan_heading % 360.0, self.ctrl.link.status().get("dist_cm")))
        side = "right" if self.scan_sign > 0 else "left"
        r = self._pulse(side, turn_ms(self.drive_cfg, step_deg))
        if r.get("reason") == "obstacle" and self._keepout_refused(side):
            # a mapped vial is inside the circle the corners sweep: scan the other way round instead; if that is
            # blocked too, back away (the back pulse is checked by the keep-out too); never count a turn that did
            # not happen
            other = "left" if side == "right" else "right"
            r = self._pulse(other, turn_ms(self.drive_cfg, step_deg))
            if r.get("reason") == "obstacle" and self._keepout_refused(other):
                self.turn_backoffs += 1
                if self.turn_backoffs <= 3:
                    back = self._pulse("back", 6.0 / self.drive_cfg["forward_cm_per_s"] * 1000.0)
                    if back.get("ok") and back.get("reason") != "obstacle":
                        self.ctrl.say("Vial too close to turn - backed away 6 cm")
                        return False
                self.ctrl.say("Boxed in by vials: the robot cannot turn or back away without coming inside the safety "
                              "clearance - mission paused. Move it to open space, then resume.", "error")
                self.turn_backoffs = 0
                self.pause("boxed in by vials")
                return False
            self.scan_sign = -self.scan_sign
            side = other
        if not r.get("ok") and r.get("reason") != "obstacle":
            return False                   # refused or failed for another reason (_track_nav counts and pauses)
        self.turn_backoffs = 0
        self.scan_heading += step_deg if side == "right" else -step_deg
        self.swept += step_deg
        if self.swept >= 360:
            self.swept = 0.0
            self.sweeps += 1
            self.scan_sign = 1
            if explore and self.sweeps < int(self.cfg["max_search_turns"]):
                self._explore()
        return self.sweeps >= int(self.cfg["max_search_turns"])

    # ---- states
    def _s_idle(self, obs):
        time.sleep(0.1)

    # ---- one automatic mission on the desk: one vial, round the others, onto the plate (D46)
    def _auto_search(self, obs):
        """Choose one vial from the map that has a free way to it, stand straight in front of it if needed, then pick
        and carry it exactly like a clicked one (its place is fixed; nothing else distracts from it). No turning on
        the spot to look around, and no driving up to half-read labels between the rows: that brought the robot so
        near a vial that it touched it (Webots, 2026-12-22). The number is read on the way if the label shows."""
        if self.route:
            return self._route_step("to the front of the next bottle")
        self.route = None
        vials, pose = self._desk_vials(), self.nav.pose()
        if self.targets is not None and not any(self._wanted(n) for n in self.targets):
            return self._numbers_done()
        if self.desk.on_desk(vials) and not self.desk.free(self._without(vials, self.auto_vial), pose[0]):
            return self._finish("no free front-row spot the robot can get to (the plate's ends are full, or vials stand in "
                                "the way)", ok=False)        # before picking, not after
        v = self.auto_vial
        if v is None and self.targets is not None:
            v = self._number_search(vials, pose)
            if v is None:
                return
        if v is None:
            v = self.desk.next_vial(vials, pose[0], self.vials_tried)
            if v is None:
                self.dwell += 1
                if self.dwell < 12:                  # the map needs a few frames
                    return
                self.dwell = 0
                if self.vials_tried or self.desk.on_desk(vials):
                    return self._finish("no bottle the robot can get to" + (
                        f" ({len(self.vials_tried)} tried)" if self.vials_tried else ""), ok=False)
                if self.sweeps >= 1:
                    return self._finish("no bottles found", ok=False)
                self._search_turn()                  # nothing in view at all: look round once
                return self._set("SEARCH", "looking round for bottles")
            self.dwell, self.auto_vial = 0, v
            self.vials_tried.append(v)
            dx, dy = v[0] - pose[0], v[1] - pose[1]
            off = abs((pose[2] + 180.0) % 360.0 - 180.0)
            straight = dy > 40.0 and abs(dx) < 15.0 and off < 20.0 and self.ctrl.keepout.reach_blocker(
                pose, v, float(self.cfg["pick_distance_cm"])) is None
            if not straight:
                self.route, self.route_fail = self.desk.route_home(pose, vials, v[0]), 0
                return
        # (seen again from the front: its place on the map may have been corrected on the way)
        near = [m for m in vials if math.hypot(m[0] - v[0], m[1] - v[1]) < 6.0]
        if near:
            v = min(near, key=lambda m: math.hypot(m[0] - v[0], m[1] - v[1]))
        if not self.targeting.select_vial_near(v, obs):
            self.dwell += 1
            if self.dwell > 15:
                self.dwell, self.auto_vial = 0, None
                if self.targets is not None:
                    return self._select_failed(v, pose)
                self.ctrl.say("The chosen bottle is not in view - trying another one", "warn")
            return
        self.dwell, self.click_mode, self.lost = 0, True, 0
        self.click_tries, self.blind, self.click_steps = 0, 0, 0
        if self.targets is not None:
            self.target = self.targeting.pick["number"] = self.labels.number(v)
            if self.target is None or not self._wanted(self.target):     # (never on a guess)
                self.click_mode, self.auto_vial, self.target = False, None, None
                return self.targeting.clear("pick")
        self.target = self.targeting.pick.get("number")
        self.ctrl.say(f"Bottle {self.target or ''} chosen: going to pick it".replace("  ", " "))
        self.ctrl.emit("object_found")
        self._set("TRACK", "going to the chosen bottle")

    def wants_labels(self):
        """The app reads labels into `labels` only while a run looks for certain numbers."""
        return self.auto_run and self.targets is not None and self.state == "SEARCH"

    def _number_search(self, vials, pose):
        """Start with bottle numbers (D47): stand in front of one reachable vial after the other, near enough to read
        its label, until a wanted number is confirmed. -> its place, or None (driving, reading or finished).
        Only vials that can be fetched from the front are looked at; what stands behind them stays unread."""
        left = [n for n in self.targets if self._wanted(n)]
        if not left:
            self._numbers_done()
            return None
        places = self.desk.on_desk(vials)
        read = {v: self.labels.number(v) for v in places}
        v = self.desk.next_vial(vials, pose[0], [p for p, n in read.items() if n not in left])
        if v is not None:
            if self._in_front(pose, v, 34.0, 80.0):
                self.dwell, self.auto_vial = 0, v
                return v
            return self._go_look(pose, vials, v, LOOK_CM[0])
        v = self.desk.next_vial(vials, pose[0],
                                [p for p, n in read.items() if n is not None or self._looks(p) >= len(LOOK_CM)],
                                behind=LOOK_BEHIND_CM)
        if v is not None and v[1] > min(p[1] for p in places) + ROW_DEEP_CM and self._look_along(left, pose, vials):
            return None                              # a vial of the next row: is one in front of it only not seen from here?
        if v is None:
            self.dwell += 1
            if self.dwell < 12:                      # the map needs a few frames
                return None
            self.dwell = 0
            if not places and self.sweeps < 1:
                self._search_turn()
                self._set("SEARCH", "looking round for bottles")
                return None
            if places and self._look_along(left, pose, vials):
                return None
            self._numbers_done()
            return None
        near = LOOK_CM[self._looks(v)]               # each look from a little nearer
        if not self._in_front(pose, v, near - 2.0, near + 3.0):
            tries = self._looks(v, "drive", 1)
            if tries > 8:                            # it cannot get into place: do not go on for ever
                self.looks[self._look_key(v)] = len(LOOK_CM)
                self.ctrl.say("Could not get into place to read the label of a bottle - leaving it", "warn")
                return None
            return self._go_look(pose, vials, v, near)
        self.dwell += 1
        self._set("SEARCH", "reading the label of the bottle in front")
        if self.labels.looked(v, pose) or self.dwell > 40:
            self.dwell = 0
            if self._looks(v, add=1) >= len(LOOK_CM) and self.labels.number(v) is None:
                self.ctrl.say("Could not read the label of the bottle in front for sure - leaving it", "warn")
        return None

    def _look_along(self, left, pose, vials):
        """Drive to the next place to look for more vials from. False = all of them have been visited."""
        x = self._survey_x(left, pose)
        if x is None:
            return False
        self.surveyed.append(x)
        for p in self.labels.unfinished(left):       # it goes back there to look again, so that must be allowed
            if abs(p[0] - x) < 6.0 and self.labels.number(p) is None:
                for what in ("look", "drive"):
                    self.looks.pop(self._look_key(p, what), None)
        self.dwell = 0
        self.ctrl.say("The bottle asked for is not found yet - looking along the row")
        self.route, self.route_fail = self.desk.route_home(pose, vials, x), 0
        return True

    def _survey_x(self, left, pose):
        """Where to stand next before giving up on a number, or None. From one end of the row the vials at the other end
        are placed several cm wrong or not seen at all: 3 of 45 missions ended without ever looking at the vial asked
        for, and one left a label it had read once (Webots, 2026-12-31). First back to such labels, then along the row."""
        back = [p[0] for p in self.labels.unfinished(left)]
        known = {self.labels.number(p) for p in self.labels.unfinished(left)}
        row = [] if all(n in known for n in left) else self.desk.survey_xs(pose[0])      # (read already: only shut in)
        for x in sorted(back, key=lambda x: abs(x - pose[0])) + row:
            if all(abs(x - s) > 6.0 for s in self.surveyed):
                return x
        return None

    def _look_key(self, v, what="look"):
        return next((k for k in self.looks if k[2] == what and math.hypot(k[0] - v[0], k[1] - v[1]) < 6.0),
                    (v[0], v[1], what))

    def _looks(self, v, what="look", add=0):
        """How often the place of vial `v` was looked at (or driven to, or could not be selected)."""
        k = self._look_key(v, what)
        if add:
            self.looks[k] = self.looks.get(k, 0) + add
        return self.looks.get(k, 0)

    def _select_failed(self, v, pose):
        """The label is read but the detector does not show this vial from here (it splits or merges boxes from some
        spots): try from a few cm away, three times at most."""
        if self._looks(v, "select", 1) > 3:
            n = self.labels.number(v)
            if n is not None:
                self.failed.add(n)
            return self.ctrl.say(f"Bottle {n} was found but cannot be selected - leaving it", "warn")
        y = v[1] - pose[1]
        self.route, self.route_fail = [("step", pose[1] + 3.5)] if y > 40.0 else [("back", v[1] - LOOK_CM[0])], 0

    @staticmethod
    def _in_front(pose, v, near, far):
        """Straight in front of the vial, facing it, between `near` and `far` cm away (chassis centre)."""
        return near <= v[1] - pose[1] <= far and facing(pose, v)

    def _go_look(self, pose, vials, v, cm):
        """Plan the drive to `cm` in front of vial `v`: back out, along the front, then straight toward it."""
        self.dwell, self.route_fail = 0, 0
        ahead = [("go", (v[0], v[1] - cm)), ("face", 0.0)]
        off = abs((pose[2] + 180.0) % 360.0 - 180.0)
        lined_up = abs(v[0] - pose[0]) < 4.5 and off < 9.0
        if lined_up and v[1] - pose[1] < cm - 2.0:   # a little too near: straight back (the limit of _number_search: with
            # 3 cm the robot stood 44.3-44.9 cm from a label, neither read it nor moved, and left it: trials 19, 95)
            self.route = [("back", v[1] - cm)] + ahead[1:]
        elif lined_up and v[1] - pose[1] < cm + 12.0:
            self.route = [("step", v[1] - cm)]
        else:
            self.route = ahead if lined_up else self.desk.route_home(pose, vials, v[0]) + ahead
        return None

    def _numbers_done(self):
        """Nothing more to fetch in a run for certain numbers: say what was placed and what was not, and why."""
        placed, missing = sorted(self.done), [n for n in self.targets if n not in self.done]
        if not missing:
            return self._finish(f"bottle{'s' if len(placed) > 1 else ''} {', '.join(map(str, placed))} "
                                f"{'are' if len(placed) > 1 else 'is'} on the plate's front row")
        lost = [n for n in missing if n in self.failed]
        seen = sorted({n for n in (self.labels.number(v) for v in self.desk.on_desk(self._desk_vials())) if n is not None})
        unread = sum(self._looks(v) >= len(LOOK_CM) and self.labels.number(v) is None
                     for v in self.desk.on_desk(self._desk_vials()))
        shut = [n for n in missing if n not in self.failed and n in seen]
        gone = [n for n in missing if n not in self.failed and n not in seen]
        why = ([f"could not pick bottle {', '.join(map(str, lost))}"] if lost else []) + ([
            f"bottle {', '.join(map(str, shut))} was found but other bottles stand in the way"] if shut else []) + ([
            f"bottle {', '.join(map(str, gone))} is not among those the robot can get to and read"
            + (f" (it read {', '.join(map(str, seen))}; bottles behind others cannot be reached)" if seen else "")
            + (f"; {unread} label{'s' if unread > 1 else ''} could not be read for sure" if unread else "")] if gone else [])
        if placed:
            why.append(f"placed: {', '.join(map(str, placed))}")
        return self._finish("; ".join(why), ok=False)

    @staticmethod
    def _without(vials, v):
        return vials if v is None else [o for o in vials if math.hypot(o[0] - v[0], o[1] - v[1]) > 6.0]

    def _auto_end(self, why, ok):
        """The pick-and-place part of an automatic mission is over. Failed: with nothing in the gripper another vial is
        tried; a held vial is kept and the mission pauses for the operator."""
        n = self.target or ((self.targeting.pick or {}).get("number"))
        if ok:
            if n is not None:
                self.done.add(n)
            self.targeting.clear()
            self.click_mode = False
            if self.targets is not None:             # the next number, or the end
                self.auto_vial = self.target = self.row_node = self.row_target = self.route = None
                self.lost = self.dwell = 0
                return self._set("SEARCH", "looking for the next bottle")
            return self._finish(f"{f'bottle {n}' if n is not None else 'one bottle (number not read)'} is on the plate's "
                                "front row")
        self.route = self.row_target = None
        if self.ctrl.holding is not None:
            self.ctrl.say(f"{why}. Mission paused.", "error")
            self._set("TRANSPORT", "holding the bottle")
            self.pause(why)
            return
        self.targeting.clear("pick")
        if self.targets is not None and n is not None:
            self.number_tries[n] += 1
            if self.number_tries[n] >= 2:
                self.failed.add(n)
            if self.auto_vial is not None:           # read it again before another try
                self.labels.forget(self.auto_vial)
                self.looks.pop(self._look_key(self.auto_vial), None)
        self.click_mode, self.auto_vial, self.target, self.lost, self.dwell = False, None, None, 0, 0
        if self.targets is not None:
            self.ctrl.say(f"Could not pick bottle {n} ({why})", "warn")
            return self._set("SEARCH", "looking for the bottle again")
        if len(self.vials_tried) >= 4:
            return self._finish(f"no bottle picked: {why}", ok=False)
        self.ctrl.say(f"Could not pick this bottle ({why}) - trying another one", "warn")
        self._set("SEARCH", "choosing another bottle")

    def _s_search(self, obs):
        if self.auto_run:
            return self._auto_search(obs)
        if self.route:
            return self._route_step("to the front of the desk")
        for b in obs["bottles"]:
            if b.get("stable_number") is not None:
                self.seen.add(b["stable_number"])
        if self.targets is not None and all(n in self.done or n in self.failed for n in self.targets):
            return self._finish(f"all {len(self.targets)} target bottles processed")
        cands = [b for b in obs["bottles"] if b.get("stable_number") is not None and self._wanted(b["stable_number"])
                 and b.get("range_cm_est", 999) > 0]
        if self.targets is not None and not cands:
            cands = []
        reach = []
        for b in sorted(cands, key=lambda b: b["range_cm_est"]):
            why = self._reach_blocked(b)
            at = self.deferred_at.get(b["stable_number"])
            if at is not None and self.nav is not None:
                x, y, _ = self.nav.pose()
                if math.hypot(x - at[0], y - at[1]) < 15.0:
                    continue                             # just found out of reach from here: not again
                del self.deferred_at[b["stable_number"]]
            if why is None:
                reach.append(b)
                self.blocked.pop(b["stable_number"], None)
            elif self.blocked.get(b["stable_number"]) is None:
                self.blocked[b["stable_number"]] = why
                self.ctrl.say(f"Bottle {b['stable_number']} is behind other vials ({why}) - picking reachable bottles first")
        cands = reach
        if cands:
            best = cands[0]
            self.target = best["stable_number"]
            self.target_track = best.get("id")
            self.monitor.new_target(f"bottle {self.target}")
            self.swept, self.sweeps, self.lost, self.dwell, self.scan_heading = 0.0, 0, 0, 0, 0.0
            self._set("TRACK", f"locked on bottle {self.target} (track #{self.target_track})")
            self.ctrl.say(f"Bottle found: bottle {self.target} (~{best['range_cm_est']:.0f} cm, bearing {best['bearing_deg']:+.0f} deg) - going to pick it")
            self.ctrl.emit("object_found")
            if self.registry is not None:
                self.registry.set_status("bottle", self.target, "target")
            return
        if self.cfg.get("allow_unlabeled_approach", True) and self.unl_tries < 6:
            unl = [b for b in obs["bottles"] if b.get("stable_number") is None and b.get("hits", 0) >= 3
                   and b.get("id") not in self.ignored and b.get("range_cm_est", 999) < 130 and not self._off_desk(b)]
            if unl:
                best = min(unl, key=lambda b: b["range_cm_est"])
                self.target, self.target_track = None, best["id"]
                self.track_ref = (best["bearing_deg"], best["range_cm_est"], self._heading())
                self.unl_tries += 1
                self.swept, self.sweeps, self.lost, self.dwell, self.scan_heading = 0.0, 0, 0, 0, 0.0
                self._set("DETECT", f"bottle candidate #{best['id']}: moving closer to read its number")
                self.ctrl.say(f"Bottle found at ~{best['range_cm_est']:.0f} cm, bearing {best['bearing_deg']:+.0f} deg: moving closer to read its number")
                return
        pending = [b for b in obs["bottles"] if b.get("stable_number") is None and b.get("id") not in self.ignored
                   and ((b.get("hits", 0) >= 2 and b.get("number") is not None)
                        or (b.get("number") is None and b.get("hits", 0) < 3 and b.get("range_cm_est", 999) < 130
                            and self.cfg.get("allow_unlabeled_approach", True) and self.unl_tries < 6))]
        if pending and self.dwell < 8:
            self.dwell += 1                       # let the number vote settle before turning away
            return
        self.dwell = 0
        if self.desk is not None and self.nav is not None:
            if self._route_to_vial():
                return
            if self.sweeps >= 1 or self._desk_vials() and self.desk.on_desk(self._desk_vials()):
                self.sweeps, self.swept = 0, 0.0         # the map shows what there is: no turning in circles
                return self._finish("no bottle the robot can reach from the front of the desk", ok=bool(self.done))
        if self._search_turn(explore=True):
            left = sorted(n for n in self.blocked if n not in self.done and n not in self.failed)
            why = f" (bottle{'s' if len(left) > 1 else ''} {', '.join(map(str, left))} cannot be reached past other vials)" if left else ""
            self._finish(("no further reachable bottles found" if self.done or self.failed else "no reachable bottles found") + why
                         if left else ("no further bottles found" if self.done or self.failed else "no bottles found"), ok=bool(self.done))
        else:
            self._set("SEARCH", f"sweep {self.sweeps + 1}/{self.cfg['max_search_turns']} ({self.swept:.0f} deg)")

    def _remember_target(self, b):
        """Floor position (odometry) of the target from this frame, for the blind final approach."""
        ko = getattr(self.ctrl, "keepout", None)
        p2w = getattr(self.targeting, "p2w", None) or getattr(self.ctrl, "p2w", None)
        if ko is None or self.nav is None or p2w is None:
            return
        xy = ko.locate(b.get("box"), self.nav.pose(), p2w)
        if xy is not None:
            self.target_odom = (self.target, xy, time.time())

    def pick_axis_cm(self):
        """Distance (cm) from the chassis centre to the vial axis where the arm's default grasp reaches."""
        try:
            return float(self.ctrl._pose_point("pick_reach")[1]) + float(self.ctrl.keepout.c["base_axis_ahead_cm"])
        except Exception:
            return 19.6

    def _map_final_approach(self, pick_d, last):
        """The bottle has dropped below the front camera's view (Webots: below ~18 cm camera range, while the
        arm grasps at ~14 cm). The HC-SR04 does not see it either: a 2.8 cm cylinder only echoes when the sonar
        axis is within a few mm of its centre (0.9 cm off it read nothing, or the vial behind it). Finish on the
        floor position the camera measured last, by odometry. Every pulse still goes through the vial keep-out,
        and the wrist-camera grasp check confirms the vial before the gripper closes.
        Returns True if it handled this tick."""
        ref = getattr(self, "target_odom", None)
        ko = getattr(self.ctrl, "keepout", None)
        if ref is None or ko is None or self.nav is None or ref[0] != self.target:
            return False
        if last is None or last > float(self.cfg.get("blind_range_cm", 28.0)) or time.time() - ref[2] > 20.0:
            return False
        xc, yc = ko._to_chassis(self.nav.pose(), *ref[1])
        reach_y = self.pick_axis_cm()
        if abs(xc) > float(self.cfg.get("blind_lateral_cm", 2.0)) or yc < reach_y - 2.0 or yc > reach_y + 15.0:
            return False                               # not lined up, already past it, or too far to go blind
        if yc <= reach_y + 1.0:
            # its number was confirmed while it was in view; the grasp check looks at it again from above
            self._set("PICK", f"picking bottle {self.target} (final approach on its mapped position)")
            return True
        if self.state != "ALIGN":
            self._set("ALIGN", f"bottle {self.target} below the camera view - last {yc - reach_y:.1f} cm on its mapped position")
        ms = max(80.0, (yc - reach_y) / self.drive_cfg["forward_cm_per_s"] * 1000.0)
        r = self._drive_with_limit("forward", ms, max(self.full_cfg["safety"]["approach_min_cm"] + 0.5, pick_d - 3.0))
        if r.get("reason") == "obstacle" or not r.get("ok"):
            # the keep-out (or the sonar) stopped it short of the grasp point: never keep pushing toward a vial
            self.ctrl.say(f"Final approach to bottle {self.target} stopped {yc - reach_y:.1f} cm short ({r.get('reason')})", "warn")
            self.attempts[self.target] += 1
            self.target_odom = None
            if self.attempts[self.target] >= int(self.cfg["max_attempts_per_bottle"]):
                self._bottle_failed(self.target, "final approach blocked")
            else:
                self._pulse("back", 6.0 / self.drive_cfg["forward_cm_per_s"] * 1000.0)
                self._set("TRACK", f"retrying bottle {self.target}")
        return True

    def _blind_approach(self, pick_d, last):
        """The bottle is too close for the camera (cap/label out of frame): finish on its mapped floor position,
        else with the ultrasonic."""
        if self._map_final_approach(pick_d, last):
            return True
        us = self.ctrl.sensors.get("dist_cm")
        if us is None or last is None or last > float(self.cfg.get("blind_range_cm", 28.0)) or us > last + 12:
            return False
        if us <= pick_d + 1.2:
            self._set("PICK", f"picking bottle {self.target} (blind final approach)")
            return True
        self._set("ALIGN", f"bottle {self.target} below the camera view - ultrasonic final approach")
        ms = max(120.0, min(self.drive_cfg["pulse_ms"], (us - pick_d) / self.drive_cfg["forward_cm_per_s"] * 1000.0 * 0.7))
        r = self._drive_with_limit("forward", ms, max(self.full_cfg["safety"]["approach_min_cm"] + 0.5, pick_d - 3.0))
        if r.get("reason") == "obstacle" and (self.ctrl.sensors.get("dist_cm") or 99) <= pick_d + 2.5:
            self._set("PICK", f"picking bottle {self.target} (blind final approach)")
        return True

    def _approach_unknown(self, obs):
        """Move toward a bottle candidate until its label can be read."""
        cand = [b for b in obs["bottles"] if b.get("id") == self.target_track]
        if not cand and self.track_ref:                  # track id changed: fall back to the nearest bearing
            want = self._predicted_bearing(self.track_ref)
            cand = sorted((b for b in obs["bottles"] if abs(b["bearing_deg"] - want) < 8),
                          key=lambda b: abs(b["bearing_deg"] - want))[:1]
        if not cand:
            self.lost += 1
            if self.lost > 10:
                self.ctrl.say("Lost the bottle candidate", "warn")
                self.target_track, self.lost = None, 0
                self._set("SEARCH", "candidate lost")
            return
        self.lost = 0
        b = cand[0]
        self.target_track = b["id"]
        self.track_ref = (b["bearing_deg"], b["range_cm_est"], self._heading())
        if b.get("stable_number") is not None:
            n = b["stable_number"]
            if self._wanted(n):
                self.target = n
                self.ctrl.say(f"Read the number: bottle {n}")
                self.ctrl.emit("object_found")
                if self.registry is not None:
                    self.registry.set_status("bottle", n, "target")
                self._set("TRACK", f"locked on bottle {n} (track #{b['id']})")
            else:
                self.ignored.add(b["id"])
                self.target_track = None
                self._set("SEARCH", f"bottle {n} already handled")
            return
        if not self._turn_to(b["bearing_deg"]):
            if self.turn_refused:                    # a vial beside the robot: cannot face this candidate from here
                self.ctrl.say("Cannot turn toward this candidate without coming too close to a vial - ignoring it", "warn")
                self.ignored.add(b["id"])
                self.target_track, self.dwell = None, 0
                self._set("SEARCH", "candidate needs a turn the vial keep-out refuses")
            return
        rng = self._distance(b)
        read_d = float(self.cfg.get("read_range_cm", 25.0))
        # close enough once the label is big enough to read (the vial detector says so), or at read_range_cm.
        # In Webots the front camera loses the label under the frame edge below ~30 cm, so driving on to
        # 25 cm to read lost the candidate instead.
        if rng <= read_d or b.get("readable"):
            self.dwell += 1                                  # close enough: give the number vote time to settle
            if self.dwell > 12:
                self.ctrl.say("Could not read the number on this candidate - ignoring it", "warn")
                self.ignored.add(b["id"])
                self.target_track, self.dwell = None, 0
                self._set("SEARCH", "unreadable candidate ignored")
            return
        ms = max(150.0, min(self.drive_cfg["pulse_ms"], (rng - read_d) / self.drive_cfg["forward_cm_per_s"] * 1000.0 * 0.7))
        r = self._pulse("forward", ms)
        if not r.get("ok") and "obstacle" in str(r.get("reason")):
            self.ignored.add(b["id"])
            self.target_track = None
            self._set("SEARCH", "candidate blocked")

    def _s_detect(self, obs):
        return self._approach_unknown(obs)

    def _s_track(self, obs):
        """Lock on: keep the same track ID if possible and turn to face the target before driving."""
        if self.target is None:
            return self._set("SEARCH", "no target")
        b = self._find(obs, "bottles", self.target)
        if b is None:
            self.lost += 1
            if self.lost > 10 and not self._target_lost(f"bottle {self.target}"):
                self.target, self.lost = None, 0
                self._set("SEARCH", "target lost")
            return
        self.lost = 0
        self.monitor.seen(f"bottle {self.target}", b, heading=self._heading())
        if b.get("id") != self.target_track:
            self.target_track = b.get("id")              # same number, new track (it left the view during a turn)
        why = self._reach_blocked(b)
        if why is not None:
            return self._defer(self.target, why)
        if self._turn_to(b["bearing_deg"] - float(self.cfg.get("pick_offset_deg", 0.0))):
            self._set("APPROACH", f"driving to bottle {self.target} (~{self._distance(b):.0f} cm)")
        elif self.turn_refused:
            self._defer(self.target, "turning to face it would come too close to another vial")

    def _s_align(self, obs):
        return self._s_approach(obs, align=True)

    def _s_approach(self, obs, align=False):
        if self.detour:
            return self._follow_detour()
        b = self._find(obs, "bottles", self.target)
        pick_d = float(self.cfg["pick_distance_cm"])
        if b is None:
            if self._blind_approach(pick_d, getattr(self, "last_range", None)):
                return
            self.lost += 1
            if self.lost > 10 and not self._target_lost(f"bottle {self.target}"):
                self.target, self.lost = None, 0
                self._set("SEARCH", "target lost")
            return
        self.lost = 0
        self.monitor.seen(f"bottle {self.target}", b, heading=self._heading())
        self._remember_target(b)
        why = self._reach_blocked(b)                    # the map fills in as the robot gets closer
        if why is not None:
            return self._defer(self.target, why)
        self.last_range = self._distance(b)
        self.pick_ref = (b["bearing_deg"], b["range_cm_est"])
        # never narrower than what the shortest turn pulse can hit (120 ms), or it swings left-right forever
        tol = max(float(self.cfg["center_tolerance_deg"]), 0.8 * self._min_turn_deg())
        err = b["bearing_deg"] - float(self.cfg.get("pick_offset_deg", 0.0))
        if abs(err) > tol:
            side = "right" if err > 0 else "left"
            r = self._pulse(side, self._turn_ms(err))
            if not (r.get("reason") == "obstacle" and self._keepout_refused(side)):
                return
            # close to the vial the chassis corners swing toward it, so the keep-out refuses even a small line-up
            # turn. A small sideways offset is left to the grasp check (the wrist camera centres on the cap).
            off = abs(self.last_range * math.sin(math.radians(err)))
            if off > float(self.cfg.get("blind_lateral_cm", 2.0)):
                return self._defer(self.target, f"lining up with it would come too close to another vial ({off:.1f} cm off)")
        d = self.last_range
        if d <= pick_d + 1.2:
            if self._number_conflict(obs, "bottle"):
                return
            self._set("PICK", f"picking bottle {self.target}")
            return
        if not align and d <= pick_d + float(self.cfg.get("align_band_cm", 8.0)):
            self._set("ALIGN", f"aligning with bottle {self.target} ({d:.0f} cm)")
            return
        ms = self._approach_ms(d - pick_d)
        if align:
            ms = min(ms, 160.0)
        limit = max(self.full_cfg["safety"]["approach_min_cm"] + 0.5, pick_d - 3.0)
        r = self._drive_with_limit("forward", ms, limit)
        if r.get("reason") == "obstacle":
            us = self.ctrl.sensors.get("dist_cm")
            if us is not None and us <= pick_d + 2.5:
                if not self._number_conflict(obs, "bottle"):
                    self._set("PICK", f"picking bottle {self.target}")
            elif self._keepout_refused("forward"):
                # the vial keep-out stopped it, not the ultrasonic: another vial is in the way. The A* grid only
                # holds ultrasonic echoes (the HC-SR04 does not see vials), so a detour would be refused as well
                self._defer(self.target, "the vial keep-out refused the drive")
            else:
                self.attempts[self.target] += 1
                self.ctrl.say(f"Obstacle in the way to bottle {self.target} ({us} cm)", "warn")
                self._pulse("back", 500)
                if self.attempts[self.target] >= int(self.cfg["max_attempts_per_bottle"]):
                    self._bottle_failed(self.target, "path blocked")
                else:
                    self._plan_detour(b, us)
        elif not r.get("ok"):
            self.ctrl.say(f"Drive refused: {r.get('reason')}", "warn")
            time.sleep(0.2)

    def _s_pick(self, obs):
        n = self.target
        req = {"type": "pick", "number": n}
        if not self.ctrl.link.simulated and self.targeting is not None and self.targeting.p2w is not None:
            b = self._find(obs, "bottles", n)
            if b is not None:
                bx1, _, bx2, by2 = b["box"]
                tx, ty = self.targeting.p2w.map((bx1 + bx2) / 2.0, float(by2))
                if ty > 0:
                    # the box's bottom edge is the vial's nearest point on the floor: the grasp axis is one radius
                    # farther along the same line (aiming at the front edge pushes or tips the vial)
                    r = float(self.cfg.get("vial_radius_cm", 1.4))
                    dist = math.hypot(tx, ty)
                    tx, ty = tx * (dist + r) / dist, ty * (dist + r) / dist
                    req["target_xy"] = [round(tx, 1), round(ty, 1)]
        res = self.ctrl.request(req, "auto")
        self.attempts[n] += 1
        if res["ok"] and self.cfg.get("verify_pick_by_vision"):
            res = self._verify_pick(n, res)
        if res["ok"]:
            self.mem.set_bottle(n, "carried", self.attempts[n])
            if self.registry is not None:
                self.registry.set_status("bottle", n, "picked")
            self.swept, self.sweeps, self.dwell = 0.0, 0, 0
            self.backoffs = 0
            self.phase = "find"
            self._set("TRANSPORT", f"carrying bottle {n}: backing away from the vials")
            self._retreat_after_pick()
            self._set("TRANSPORT", f"carrying bottle {n}: looking for "
                      + ("a free spot on the plate's front row" if self._row_mode() else f"slot {n}"))
        else:
            self.ctrl.arm.resume()
            self.ctrl.request({"type": "arm_pose", "pose": "home"}, "auto")
            if self.attempts[n] >= int(self.cfg["max_attempts_per_bottle"]):
                self._bottle_failed(n, f"pick failed: {res['reason']}")
            else:
                self._set("TRACK", f"retrying bottle {n}")

    def _retreat_after_pick(self):
        """Back away from the vial rows along the path the robot came in on (driven just now, so clear) before
        turning to look for the slot. Searching right at the row boxed the robot in (Webots, 2026-12-20): vials
        behind the camera are not seen again, so their keep-out uncertainty grows with every scan turn."""
        back = float(self.cfg.get("post_pick_back_cm", 25.0))
        if back <= 0:
            return
        r = self._track_nav(self.ctrl.request({"type": "drive", "direction": "back", "distance_cm": back}, "auto"))
        if not r.get("ok") and r.get("reason") != "obstacle":
            self.ctrl.say(f"Could not back away from the vials after the pick ({r.get('reason')})", "warn")

    def _verify_pick(self, n, res):
        """After lifting, the bottle must no longer be standing where it was (needs a view of the old spot)."""
        time.sleep(self.settle_s)
        obs = self.feed.wait_newer(time.time(), timeout=2.0)
        ref = getattr(self, "pick_ref", None)
        if obs is not None and ref is not None:
            same = [b for b in obs["bottles"] if b.get("stable_number") == n and abs(b["bearing_deg"] - ref[0]) < 6
                    and b["range_cm_est"] > 0.7 * ref[1]]
            if same:
                self.ctrl.say(f"Bottle {n} is still on the table - the grasp missed", "warn")
                self.monitor.missed_grasp(n, "bottle still standing at its spot after lifting")
                self.ctrl.holding = None
                self.ctrl.arm.open_gripper()
                return {"ok": False, "reason": "bottle still on the table after lifting"}
        return res

    def _slot_bearing_estimate(self, obs, n):
        """Bearing (deg) of slot `n` inferred from the slots that ARE visible and their spacing."""
        vis = sorted((m for m in obs["markers"] if m.get("stable_number") is not None),
                     key=lambda m: -(m["box"][2] - m["box"][0]))
        if not vis:
            return None
        # reference = the visible slot numerically closest to the wanted one (nearest neighbours are the
        # least affected by a misread digit and by the error in the per-slot angle)
        vis.sort(key=lambda m: (abs(m["stable_number"] - n), -(m["box"][2] - m["box"][0])))
        ref = vis[0]
        width_px = ref["box"][2] - ref["box"][0]
        pitch_px = width_px * float(self.cfg.get("slot_pitch_cm", 10.0)) / float(self.full_cfg["vision"]["marker_width_cm"])
        f_px = (obs["frame_w"] / 2) / math.tan(math.radians(self.full_cfg["camera"]["hfov_deg"]) / 2)
        expected = math.degrees(math.atan2(pitch_px, f_px))
        if self.cfg.get("marker_order") != "ascending_left_to_right":
            expected = -expected
        per_slot = expected
        others = [m for m in vis[1:] if m["stable_number"] != ref["stable_number"]]
        if others:                                           # measured from two visible slots
            o = others[0]
            measured = (o["bearing_deg"] - ref["bearing_deg"]) / (o["stable_number"] - ref["stable_number"])
            if 0.6 * abs(expected) <= abs(measured) <= 1.6 * abs(expected) and measured * expected > 0:
                per_slot = measured                          # plausible; otherwise one of them was misread
        return ref["bearing_deg"] + (n - ref["stable_number"]) * per_slot, ref

    def _s_transport(self, obs):
        if self._object_lost(obs):
            return
        if self._row_mode():
            return self._row_transport(obs)
        if self.phase == "go":
            return self._transport_go(obs)
        return self._transport_find(obs)

    def _object_lost(self, obs):
        """Safety rule 'object lost in transport': the bottle we are carrying is seen standing on the floor."""
        n = self.target
        if not self.cfg.get("lost_check", True) or self.ctrl.holding != n:
            return False
        for b in obs["bottles"]:
            if b.get("stable_number") == n and b.get("hits", 0) >= 5 and b.get("range_cm_est", 0) > float(
                    self.cfg.get("lost_min_range_cm", 25.0)):
                self.ctrl.stop()
                self.ctrl.holding = None
                self.ctrl.say(f"Object lost in transport: bottle {n} is on the floor - stopped, picking it again", "error")
                self.ctrl.memory.event("safety", {"rule": "object_lost", "number": n}, "error")
                if self.registry is not None:
                    self.registry.set_status("bottle", n, "target")
                self.ctrl.request({"type": "arm_pose", "pose": "home"}, "auto")
                self.target_track = b.get("id")
                self._set("TRACK", f"re-acquiring dropped bottle {n}")
                return True
        return False

    def _transport_find(self, obs):
        n = self.target
        m = self._find(obs, "markers", n)
        if m is not None:
            self.swept, self.sweeps, self.lost, self.dwell, self.scan_heading = 0.0, 0, 0, 0, 0.0
            self.phase = "go"
            self._set("TRANSPORT", f"carrying bottle {n}: driving to slot {n}")
            self.ctrl.say(f"Found platform slot {n} (~{m['range_cm_est']:.0f} cm)")
            return
        est = self._slot_bearing_estimate(obs, n) if self.cfg.get("marker_order") else None
        if est is not None:
            bearing, ref = est
            visible = sorted({d["stable_number"] for d in obs["markers"] if d.get("stable_number") is not None})
            if ref["range_cm_est"] > float(self.cfg.get("platform_read_range_cm", 55.0)) and abs(bearing) < 50:
                # still far: head for the platform so that the slot numbers become readable
                if abs(ref["bearing_deg"]) > 12:
                    self._pulse("right" if ref["bearing_deg"] > 0 else "left", self._turn_ms(ref["bearing_deg"]))
                else:
                    ms = max(150.0, min(900.0, (ref["range_cm_est"] - 45.0) / self.drive_cfg["forward_cm_per_s"] * 1000.0 * 0.6))
                    self._drive_with_limit("forward", ms, self.full_cfg["safety"]["obstacle_stop_cm"])
                self._set("TRANSPORT", f"approaching the platform (slots {visible} visible)")
                return
            if ref["range_cm_est"] < 32.0 and abs(bearing) > 18 and self.backoffs < 4:
                # too close to the board: the wanted slot is outside the camera's view, so back off first
                self.backoffs += 1
                self._pulse("back", 700)
                self._set("TRANSPORT", f"backing off to see more slots (slot {n} is ~{bearing:+.0f} deg away)")
                return
            if abs(bearing) > float(self.cfg["center_tolerance_deg"]):
                step = max(-18.0, min(18.0, bearing))      # small steps: keep some slot cards in view while turning
                self._pulse("right" if step > 0 else "left", self._turn_ms(step))
                self._set("TRANSPORT", f"slot {n} is ~{bearing:+.0f} deg from here (slots {visible} visible)")
                return
            if self.dwell < 6:                       # aimed at it but not readable yet: wait for the vote
                self.dwell += 1
                return
        if self.dwell < 4 and obs["markers"]:
            self.dwell += 1
            return
        self.dwell = 0
        if self._search_turn():
            self._drop_failed(f"platform slot {n} not found")
        else:
            self._set("TRANSPORT", f"sweep {self.sweeps + 1}/{self.cfg['max_search_turns']} for slot {n}")

    def _transport_go(self, obs):
        n = self.target
        m = self._find(obs, "markers", n)
        if m is None:
            self.lost += 1
            if self.lost > 10 and not self._target_lost(f"slot {n}"):
                self.lost = 0
                self.phase = "find"
                self._set("TRANSPORT", f"lost slot {n} - searching again")
            return
        self.lost = 0
        self.monitor.seen(f"slot {n}", m, heading=self._heading())
        if not self._turn_to(m["bearing_deg"] - float(self.cfg.get("place_offset_deg", 0.0))):
            return
        d = self._distance(m)
        place_d = float(self.cfg["place_distance_cm"])
        if d <= place_d + 1.2:
            if not self._number_conflict(obs, "slot"):
                self._set("DROP", f"placing bottle {n} on slot {n}")
            return
        ms = self._approach_ms(d - place_d)
        limit = max(self.full_cfg["safety"]["approach_min_cm"] + 0.5, place_d - 3.0)
        r = self._drive_with_limit("forward", ms, limit)
        us = self.ctrl.sensors.get("dist_cm")
        if not self.monitor.platform_check(us, self.state).ok:
            self.ctrl.say(f"Too close to the platform ({us} cm) - backing off", "warn")
            self._pulse("back", 300)
            return
        if r.get("reason") == "obstacle":
            if us is not None and us <= place_d + 2.5 and not self._number_conflict(obs, "slot"):
                self._set("DROP", f"placing bottle {n} on slot {n}")

    def _s_drop(self, obs):
        if self._row_mode():
            return self._row_drop(obs)
        n = self.target
        us = self.ctrl.sensors.get("dist_cm")
        if not self.monitor.platform_check(us, self.state).ok:
            self.ctrl.say(f"Too close to the platform to place ({us} cm) - backing off first", "warn")
            self._pulse("back", 300)
        m = self._find(obs, "markers", n)
        self.verify_ref = (m["bearing_deg"], m["range_cm_est"]) if m else None
        req = {"type": "drop", "platform": n}
        if not self.ctrl.link.simulated and self.targeting is not None and self.targeting.p2w is not None:
            raw = getattr(self.feed, "frame", None)
            if self.workbench is not None and raw is not None:
                self.workbench.refine(raw)
            if self.workbench is not None and self.workbench.locked:
                pt = self.workbench.project_spot(n)
                if pt is not None:
                    tx, ty = self.targeting.p2w.map(pt[0], pt[1])
                    if ty > 0:
                        req["target_xy"] = [round(tx, 1), round(ty, 1)]
        res = self.ctrl.request(req, "auto")
        if not res["ok"]:
            self.ctrl.arm.resume()
            self._drop_failed(f"place failed: {res['reason']}")
            return
        self.done.add(n)
        self.mem.set_bottle(n, "placed", self.attempts[n])
        if self.registry is not None:
            x, y, h = self.nav.pose() if self.nav else (0, 0, 0)
            ahead = float(self.cfg["place_distance_cm"]) + 6.0
            import math as _m
            self.registry.set_status("bottle", n, "delivered",
                                     (x + ahead * _m.sin(_m.radians(h)), y + ahead * _m.cos(_m.radians(h))))
        self.ctrl.say(f"Bottle {n} placed on slot {n} ({len(self.done)} done)")
        self.ctrl.emit("object_delivered")
        self._pulse("back", 1000)                  # clear the platform, then look at it
        self.dwell = 0
        self._set("VERIFY", f"checking that bottle {n} is on slot {n}")

    def _s_verify(self, obs):
        """The gripper is empty (controller) and, when the camera can see it, bottle n stands at slot n."""
        n = self.target
        seen = [b for b in obs["bottles"] if b.get("stable_number") == n]
        slot = self._find(obs, "markers", n)
        ok_cam = bool(seen) and (slot is None or abs(seen[0]["bearing_deg"] - slot["bearing_deg"]) < 15)
        if not ok_cam and self.dwell < int(self.cfg.get("verify_frames", 6)):
            self.dwell += 1
            return
        if self.ctrl.holding is not None:
            self.ctrl.say(f"Verify failed: the gripper still reports bottle {self.ctrl.holding}", "error")
            return self._drop_failed("bottle still in the gripper after placing")
        status = "verified" if ok_cam else "delivered"
        if self.registry is not None:
            self.registry.set_status("bottle", n, status)
        where = "the plate's front row" if self._row_mode() else f"slot {n}"
        self.ctrl.say(f"Bottle {n} {'verified on' if ok_cam else 'released on'} {where}"
                      + ("" if ok_cam else " (not visible from here - gripper released)"))
        self.target = None
        self.swept, self.sweeps, self.dwell = 0.0, 0, 0
        limit = int(self.cfg.get("bottles_per_run", 1))
        if self.desk is not None and self.targets is None and 0 < limit <= len(self.done):
            # AUTO START = one full mission: one bottle picked, carried round the others and placed (D46)
            return self._finish(f"bottle {n} is on {where}" if limit == 1 else f"{len(self.done)} bottles are on {where}")
        self._set("SEARCH", "looking for the next bottle")
        self._route_front()

    # ================================================================== front-row placing (short arm, D44)
    # The short arm reaches only the raised plate's front row (row 7, 10.8 cm in from its edge). Vials go there side
    # by side: the nearest free spot. A spot is chosen once, kept as an odometry point and driven to by dead
    # reckoning; the camera only refines it when it sees a front-row dot near it (plate_row.py).
    def _row_mode(self):
        return (self.cfg.get("place_on", "first_row") == "first_row" and self.nav is not None
                and self.targeting is not None and self.targeting.p2w is not None)

    def _plate(self):
        if getattr(self, "_plate_row", None) is None:
            self._plate_row = PlateRow(self.full_cfg, self.targeting.p2w)
        self._plate_row.p2w = self.targeting.p2w
        return self._plate_row

    def _base_ahead(self):
        return float((self.full_cfg["safety"].get("vial_keepout") or {}).get("base_axis_ahead_cm", 6.2))

    def _row_spots(self, obs):
        return self._plate().first_row(getattr(self.feed, "frame", None),
                                       list(obs.get("bottles", [])) + list(obs.get("ood", [])))

    def _row_choose(self, obs, spots=None):
        """Odometry point of the nearest free front-row spot in view (not one this run already filled)."""
        pitch = float(plate_row_config(self.full_cfg)["pitch_cm"])
        for sp in (self._row_spots(obs) if spots is None else spots):
            w = arm_to_odom(self.nav.pose(), sp["xy"], self._base_ahead())
            if sp["free"] and all(math.hypot(w[0] - u[0], w[1] - u[1]) > pitch / 2 for u in self.row_used):
                return w
        return None

    def _row_edge(self):
        """The plate's front edge in this frame (arm frame), from its dark outline. Guides the drive only: it is NOT
        handed to the vial keep-out (see _row_plate_zone)."""
        e = plate_edge(self._plate(), getattr(self.feed, "frame", None))
        if e is not None:
            # the plate edge coming closer is proof of motion: across a plain desk toward a far plate the picture
            # changes too little for the stuck check, which paused the mission (Webots, 2026-12-21)
            last = getattr(self, "_edge_d", None)
            if last is not None and last - e["dist"] >= 1.0:
                self.monitor.strikes = 0
            self._edge_d = e["dist"]
        return e

    def _row_estimate(self):
        """Odometry point of the front row straight ahead, from the plate's edge (the dots are too far to see)."""
        pc = plate_row_config(self.full_cfg)
        e = self._row_edge()
        if e is None:
            return None
        return arm_to_odom(self.nav.pose(), edge_row_point(e, (0.0, 0.0), float(pc["row_in_cm"])), self._base_ahead())

    def _row_plate_zone(self, spots):
        """Hand the plate's front edge to the vial keep-out, which then ignores mapped vials behind it (vials on the
        plate, its support rods). Only from at least two green front-row dots in view: the dark-outline edge
        (plate_edge) was once fooled by black vial caps and by a dark desk into an edge 30 cm ahead (true: 85 cm),
        the keep-out ignored the vials beyond it, and the robot pushed one 17 cm (Webots, 2026-12-21). Dots can't be
        faked by caps or shading, and they are in view (< ~50 cm) before the rods are close enough to matter."""
        ko = getattr(self.ctrl, "keepout", None)
        if ko is None or self.ctrl.moving or len(spots) < 2:
            return
        sp = spots[0]
        off = self._plate().place_offset_cm()
        nx, ny = sp["xy"][0] - sp["place"][0], sp["xy"][1] - sp["place"][1]
        ln = math.hypot(nx, ny)
        if ln < 1e-6 or off <= 0:
            return
        nx, ny = nx / ln, ny / ln                                   # into the plate
        row_in = float(plate_row_config(self.full_cfg)["row_in_cm"])
        ko.set_plate(self.nav.pose(), {"p": (sp["xy"][0] - row_in * nx, sp["xy"][1] - row_in * ny), "n": (nx, ny)})

    def _row_go(self, obs, world, rechoose=False):
        """_row_drive, but having come all the way without once seeing the plate bare where the vial goes (from close by
        that place is below the picture) or reading the spot's number, back up a little and look."""
        world, arrived, why = self._row_drive(obs, world, rechoose)
        if arrived and not (self._row_seen_bare(world) and self._row_number_read(world)) and self.row_looks < 2:
            self.row_looks += 1
            self._pulse("back", 5.0 / self.drive_cfg["forward_cm_per_s"] * 1000.0)
            return world, False, None
        return world, arrived, why

    def _row_seen_bare(self, world):
        return (self.row_bare is not None and world is not None
                and math.hypot(self.row_bare[0] - world[0], self.row_bare[1] - world[1]) <= 3.5)

    def _row_number_read(self, world):
        """Was the number printed at `world` read as that of the chosen spot? (True where numbers cannot be checked.)"""
        if self.desk is None or self.row_node is None or not self._plate().reads_numbers():
            return True
        return (self.row_read is not None and world is not None
                and math.hypot(self.row_read[0] - world[0], self.row_read[1] - world[1]) <= 3.5)

    def off_course(self, cm):
        """The numbers on the plate showed that the robot stands `cm` to the side of where it thought: a spot or so."""
        if self.desk is not None and self.lane_x is not None and self.state == "TRANSPORT":
            self.row_replan = True
            self.ctrl.say(f"The spot numbers show the robot {abs(cm):.0f} cm further to the {'right' if cm > 0 else 'left'} than "
                          "it thought - position corrected, planning the way again", "warn")

    def _row_drive(self, obs, world, rechoose=False):
        """One step toward placing at odometry point `world`. A FREE front-row dot seen within click_refine_cm of it
        moves the point onto that dot and confirms it (self.row_confirmed_t); `rechoose` (an estimate from the plate
        edge) takes the nearest free dot instead. Returns (world, arrived, why_not) - why_not is set when the spot
        cannot be used (a vial stands or lies on it)."""
        refine = float(self.cfg.get("click_refine_cm", 6.0))
        if self.lane_x is not None and self.row_node is not None:
            # a known spot: start from its map position every time (a correction made before the pose was put right
            # would stick) and accept only a dot clearly nearer to it than to its neighbours, 10 cm away
            world, refine = self.desk.spots[self.row_node], 3.5
        self._row_edge()
        spots = self._row_spots(obs)
        self._row_plate_zone(spots)
        if rechoose and spots:
            w = self._row_choose(obs, spots)
            if w is not None:
                world = w
        near, nodes = [], []
        if self.desk is not None and self.row_node is not None:
            nodes = self._plate().identify(getattr(self.feed, "frame", None), spots, self.nav.pose()[2])
        for sp, node in zip(spots, nodes or [None] * len(spots)):
            sp["node"] = node
            w = arm_to_odom(self.nav.pose(), sp["xy"], self._base_ahead())
            near.append((math.hypot(w[0] - world[0], w[1] - world[1]), w, sp))
        for e, w, sp in sorted(near, key=lambda t: t[0])[:1]:   # the dot nearest the target point
            if e <= refine:
                if sp["node"] not in (None, self.row_node):   # one spot (or more) out: the position fix follows (app.py)
                    self.row_read, self.row_other = None, self.row_other + 1
                    return world, False, (None if self.row_other < 8 else
                                          f"the number printed there is {sp['node']}, so the robot is not where it thinks")
                self.row_other = 0
                if not sp["free"]:
                    self.row_bare = None
                    return world, False, "a vial is already standing or lying on that front-row spot"
                world = w
                if sp["node"] is not None:
                    self.row_read = w
                if sp.get("bare"):
                    self.row_bare = w
                self.row_confirmed_t = time.time()
        # set the vial down in front of the dot, at the arm's upright reach (place_in_cm in plate_row.py)
        tx, ty = odom_to_arm(self.nav.pose(), self._row_place_point(world), self._base_ahead())
        dist, r_up = math.hypot(tx, ty), self._upright_reach()
        if self.lane_x is not None:
            return self._row_lane(world, tx, ty, r_up)
        if abs(dist - r_up) <= 1.0:
            return world, True, None
        bearing = math.degrees(math.atan2(tx, ty))
        if not self._turn_to(bearing):
            return world, False, None
        if dist > r_up:
            r = self._drive_with_limit("forward", self._approach_ms(min(dist - r_up, 30.0)),
                                       self.full_cfg["safety"]["approach_min_cm"] + 0.5)
            if r.get("reason") == "obstacle":
                self.row_blocked = getattr(self, "row_blocked", 0) + 1
                if self.row_blocked >= 3:
                    return world, False, "something in front of the robot stops it short of the plate"
            else:
                self.row_blocked = 0
        else:                                        # a little too close: back off (never push toward the plate)
            self._pulse("back", max(120.0, (r_up - dist) / self.drive_cfg["forward_cm_per_s"] * 1000.0))
        return world, False, None

    def _row_lane(self, world, tx, ty, r_up):
        """Up the lane beside (or straight in front of) the spot until the arm reaches it: the arm's base turns to the
        spot, so the robot keeps to its lane and corrects its heading only while it is still well away. Returns as
        _row_go."""
        ahead = max(0.0, ty)
        if abs(math.hypot(tx, ty) - r_up) <= 1.0 and abs(math.degrees(math.atan2(tx, ty))) <= 28.0:
            return world, True, None
        lx, ly = odom_to_arm(self.nav.pose(), (self.lane_x, world[1]), self._base_ahead())
        self.turn_refused = False
        if ahead > r_up + 12.0:
            if not self._turn_to(math.degrees(math.atan2(lx, max(ly, 1.0)))):
                return world, False, None
        elif abs(tx) > r_up * math.sin(math.radians(28.0)):
            return world, False, "it came in too far beside the spot for the arm"
        want = ty - math.sqrt(max(0.0, r_up * r_up - tx * tx))
        if want > 0:
            r = self._drive_with_limit("forward", self._approach_ms(want) if want > 6.0 else max(
                80.0, want / self.drive_cfg["forward_cm_per_s"] * 1000.0), self.full_cfg["safety"]["approach_min_cm"] + 0.5)
            self.row_blocked = self.row_blocked + 1 if r.get("reason") == "obstacle" else 0
            if self.row_blocked >= 3:
                self.row_blocked = 0
                return world, False, "something in front of the robot stops it short of the plate"
        else:
            self._pulse("back", max(80.0, -want / self.drive_cfg["forward_cm_per_s"] * 1000.0))
        return world, False, None

    def _upright_reach(self):
        """Distance ahead of the base axis at which the wristless arm releases a vial upright on the plate."""
        pc = plate_row_config(self.full_cfg)
        ik = self.ctrl.ik
        z = float(ik.k["grasp_z_cm"]) + float(pc["plate_z_cm"]) + 0.5
        return float(ik.vertical_reach(z))

    def _row_place_point(self, dot):
        """Odometry point where the vial for the front-row dot `dot` is set down: place_in_cm from the plate edge,
        i.e. (row_in - place_in) cm from the dot toward the robot along the plate's normal (from the edge the
        keep-out holds, else the robot's heading)."""
        back = self._plate().place_offset_cm()
        ko = getattr(self.ctrl, "keepout", None)
        n = ko.plate[1] if ko is not None and getattr(ko, "plate", None) is not None else None
        if n is None:
            h = math.radians(self.nav.pose()[2])
            n = (math.sin(h), math.cos(h))
        nn = math.hypot(*n) or 1.0
        return dot[0] - back * n[0] / nn, dot[1] - back * n[1] / nn

    def _row_ready(self):
        """Place only on a spot confirmed by a free dot seen in the last 1.5 s (an estimate could be off the dots, or even
        off the plate), only where the plate was seen bare on the way in, and only where the right number is printed."""
        return (time.time() - self.row_confirmed_t < 1.5 and self._row_seen_bare(self.row_target)
                and self._row_number_read(self.row_target))

    def _row_place_xy(self):
        """Arm-frame place point: toward the spot's place point, at exactly the upright reach (the drive leaves it
        within 1 cm; the release pose must hold the vial upright - see Controller._vial_tilt)."""
        tx, ty = odom_to_arm(self.nav.pose(), self._row_place_point(self.row_target), self._base_ahead())
        b, r = math.atan2(tx, ty), self._upright_reach()
        return [round(r * math.sin(b), 1), round(r * math.cos(b), 1)]

    # ---- the way round the vials (desk_route.py, D46)
    def _desk_vials(self):
        ko = getattr(self.ctrl, "keepout", None)
        # for planning only those seen several times (a false detection or two closed whole lanes); the keep-out
        # itself guards every vial, also one seen just twice
        return ko.confirmed(5) if ko is not None else []

    def _route_front(self):
        """Standing beside or behind the vials (after a placement): drive back to the front of the desk first.
        Turning on the spot to look for bottles there would swing the robot's corners toward the vials."""
        self.route = None
        if self.desk is None or self.nav is None or (self.auto_run and self.targets is not None):
            return                                   # (for certain numbers _number_search plans every drive)
        if self.nav.pose()[1] > max(15.0, self.desk.front_y(self._desk_vials()) + 10.0):
            vials = self._desk_vials()
            v = self.desk.next_vial(vials, self.nav.pose()[0])     # straight in front of the next vial
            self.route = self.desk.route_home(self.nav.pose(), vials, v[0] if v else 0.0)
            self.vials_tried = [v] if v else []
            self.auto_vial = v if self.auto_run else None

    def _route_to_vial(self):
        """Nothing to pick from here: go and stand straight in front of the next vial on the map. False = none left."""
        vials, pose = self._desk_vials(), self.nav.pose()
        v = self.desk.next_vial(vials, pose[0], self.vials_tried)
        if v is None:
            return False
        self.vials_tried.append(v)
        self.route, self.route_fail = self.desk.route_home(pose, vials, v[0]), 0
        self.unl_tries, self.dwell = 0, 0
        self.ignored.clear()
        self.ctrl.say("Going to stand in front of the next bottle")
        return True

    def _route_to_spot(self, asked_x=None):
        """Choose the front-row spot (the operator's, else the easiest to reach) and plan the way to it. -> an error
        text, or None. Called again at the foot of the lane, where the camera has seen more of the vials."""
        vials, pose = self._desk_vials(), self.nav.pose()
        if self.row_node is None or self.desk.why_not(self.row_node, vials) is not None:
            old, x = self.row_node, pose[0] if asked_x is None else asked_x
            ok = self.desk.free(vials, x if old is None else self.desk.spots[old][0], nearest=old is not None)
            if old is not None and self.spot_asked:      # a vial on another spot gets another dose: the operator decides
                return self._spot_question(self.desk.why_not(old, vials), ok)
            if not ok:
                return "no front-row spot has a way free of vials in front of it"
            self.row_node, self.spot_asked = ok[0], False
            if old is not None:
                self.ctrl.say(f"Front-row spot {old} cannot be used - going to spot {self.row_node}", "warn")
            self.row_target = None
        if self.row_target is None:
            self.row_target, self.row_confirmed_t = self.desk.spots[self.row_node], 0.0
        self.lane_x = self.desk.lane_x(self.row_node, vials)[0]
        self.route, self.route_fail = self.desk.route(pose, self.lane_x, vials), 0
        return None

    def _spot_question(self, why, free):
        """What to tell the operator when the spot they asked for cannot be used."""
        return f"front-row spot {self.row_node} cannot be used ({why}); " + (
            f"the nearest free one is {free[0]}" if free else "no other one is free")

    def _other_spots(self):
        """The spots that could be used instead of row_node, nearest to it first."""
        return [n for n in self.desk.free(self._desk_vials(), self.desk.spots[self.row_node][0], nearest=True)
                if n != self.row_node]

    def _route_blocked(self, why):
        """A leg was refused. Back off a little and plan again; after a few times stop for the operator."""
        self.route_fail += 1
        if self.after_return is None and self.retreats < 2:
            legs = self.desk.retreat(self.nav.pose(), self._desk_vials())
            if legs:                                     # each 5 cm back only made the unseen vials less certain (5 missions)
                self.retreats += 1
                self.route, self.route_fail = legs, 0
                self.ctrl.say(f"{why} - driving back out to look at the vials again", "warn")
                return
        if self.route_fail >= 4 and self.after_return is not None:
            return self._returned(why)                   # the vial is delivered: end there, do not wait for the operator
        if self.route_fail >= 4:
            hold = f" - holding bottle {self.target}" if self.ctrl.holding is not None else ""
            self.ctrl.say(f"Cannot get round the vials: {why}{hold}. Mission paused: move the robot to open space, "
                          "then resume.", "error")
            self.route_fail = 0
            self.pause(f"cannot get round the vials{hold}")
            return
        if self.route and self.route[0][0] == "back":
            time.sleep(0.5)                              # look again: the camera may still correct the map
        else:
            self._pulse("back", 5.0 / self.drive_cfg["forward_cm_per_s"] * 1000.0)

    def _route_step(self, what):
        """Drive one step of the current leg. Every pulse goes through the vial keep-out."""
        kind, goal = self.route[0]
        x, y, h = self.nav.pose()
        off = (h + 180.0) % 360.0 - 180.0
        self._set(self.state, f"going round the vials: {what}")
        if kind == "back":
            left = y - goal
            if left <= 2.0:
                self.route.pop(0)
                return
            if abs(off) > 45.0:                          # not facing the plate: reversing would go sideways
                return self._route_turn(-off, "turning to back out")
            vials = self._desk_vials()
            if abs(off) < 12.0 and left > 8.0 and y > min((v[1] for v in self.desk.on_desk(vials)), default=1e9) - 5.0:
                near = self.ctrl.keepout.confirmed()     # all that would stop it, also what was seen only twice
                # beside the vials: 3 deg off over the 80 cm back is 4 cm nearer to them, and the keep-out stops it
                want = max(-5.0, min(5.0, math.degrees(math.atan2(x - self.desk.back_x(x, near), left))))
                if abs(want - off) > 2.0 and not self.back_turned:
                    self.back_turned = True              # one correction per drive; refused = drive on as it is
                    self._track_nav(self.ctrl.request({"type": "drive", "direction": "right" if want > off else "left",
                                                       "angle_deg": abs(want - off)}, "auto"))
                    return
            self.back_turned = False
            r = self._track_nav(self.ctrl.request({"type": "drive", "direction": "back", "distance_cm": min(
                20.0, max(2.0, left / math.cos(math.radians(off))))}, "auto"))
        elif kind == "face":
            err = (goal - h + 180.0) % 360.0 - 180.0
            if abs(err) <= 5.0:
                self.route.pop(0)                        # (this frame has already corrected the pose from the vials)
                return
            return self._route_turn(err, "turning to face the plate")
        elif kind == "rev":                              # straight back along the heading, until odometry x
            left = (x - goal) * math.sin(math.radians(h))
            if left <= 3.0:
                self.route.pop(0)
                return
            r = self._track_nav(self.ctrl.request({"type": "drive", "direction": "back",
                                                   "distance_cm": min(20.0, left)}, "auto"))
        elif kind == "step":                             # a few cm straight on ("go" ends within 4 cm)
            if goal - y <= 1.2:
                self.route.pop(0)
                return
            r = self._track_nav(self.ctrl.request({"type": "drive", "direction": "forward",
                                                   "distance_cm": min(20.0, max(2.0, goal - y))}, "auto"))
        else:
            turn, dist = self.nav.steer((x, y, h), *goal)
            if dist < 4.0:
                self.route.pop(0)
                return
            if abs(turn) > (6.0 if dist > 15.0 else 20.0):
                return self._route_turn(turn, "turning along the desk")
            r = self._track_nav(self.ctrl.request({"type": "drive", "direction": "forward",
                                                   "distance_cm": min(dist, 25.0)}, "auto"))
        if r.get("reason") == "obstacle" or not r.get("ok"):
            self._route_blocked(f"the drive {'back' if kind in ('back', 'rev') else 'forward'} was stopped ({r.get('reason')})")

    def _route_turn(self, deg, what):
        side = "right" if deg > 0 else "left"
        r = self._track_nav(self.ctrl.request({"type": "drive", "direction": side, "angle_deg": max(4.0, min(
            90.0, abs(deg)))}, "auto"))
        if r.get("reason") == "obstacle" or not r.get("ok"):
            self._route_blocked(f"{what} was refused")

    def _desk_transport(self, obs, what):
        """Carry the vial round the others to its front-row spot. -> (arrived, error)."""
        if self.route is None or self.row_target is None:
            err = self._route_to_spot()
            if err:
                return False, err
            self.ctrl.say(f"Carrying {what} round the vials to front-row spot {self.row_node}")
        if self.route:
            self.row_replan = False                      # its legs are places on the map: they hold for the corrected pose
            self._route_step(f"carrying {what} to front-row spot {self.row_node}")
            if self.route == []:
                err = self._route_to_spot()              # seen from the lane: still free? on course?
                self.dwell = 0
                return False, err
            return False, None
        if self.row_replan:                              # it was heading for a neighbouring spot
            self.row_replan = False
            self.row_bare, self.row_looks, self.row_read, self.row_target = None, 0, None, None
            return False, self._route_to_spot()
        self.row_target, arrived, why = self._row_go(obs, self.row_target)
        if self.turn_refused:
            self.route_fail += 1
            if self.route_fail >= 3:                     # drifted too close to the vials to correct: back down, retry
                self.route = [("back", self.desk.front_y(self._desk_vials())), ("face", 0.0)]
                self.route_fail = 0
                self.lane_tries += 1
                if self.lane_tries > 3:
                    self.lane_tries = 0
                    return False, "the way beside the vials is too narrow to line up in"
            return False, None
        if why and "number printed" in why:
            self.row_other = 0
            return False, self._spot_question(why, self._other_spots()) if self.spot_asked else why
        self.taken_seen = self.taken_seen + 1 if why and "standing" in why else 0
        if 0 < self.taken_seen < 4:                      # one frame can mistake the held vial or a rod for a vial there
            return False, None
        if self.taken_seen:                              # taken: remember it, choose another
            self.taken_seen = 0
            if self.spot_asked:
                return False, self._spot_question("a vial or something else is on it", self._other_spots())
            self.desk.filled.add(self.row_node)
            self.route = None
            self.row_target = None
            return False, None
        if why and why.startswith("something in front") and self.lane_tries < 2:
            # stopped in the lane, often by something that is not there (a floor tile past the desk's edge, a rod of the
            # plate): back down and look again from the front. A real vial is still there then, and still stops it.
            self.lane_tries += 1
            self.ctrl.say(f"{why} - backing out to look again", "warn")
            self.route = [("back", self.desk.front_y(self._desk_vials())), ("face", 0.0)]
            self.route_fail = self.row_blocked = 0
            return False, None
        return arrived, why

    def _row_transport(self, obs):
        n = self.target
        if self.desk is not None:
            arrived, why = self._desk_transport(obs, f"bottle {n}")
            if why:
                self.ctrl.say(f"Cannot reach the plate's front row: {why} - holding bottle {n}. Mission paused.", "error")
                self.route = self.row_target = None
                return self.pause(f"holding bottle {n}: {why}")
            if arrived:
                if not self._row_ready():
                    return self._row_unconfirmed(f"bottle {n}")
                self.dwell = 0
                self._set("DROP", f"placing bottle {n} on front-row spot {self.row_node}")
            return
        if self.row_target is None:
            w = self._row_choose(obs)
            self.row_estimated = w is None
            if w is None:
                w = self._row_estimate()             # the plate is in view but too far to make out the dots
            if w is not None:
                self.row_target = w
                self.swept, self.sweeps, self.dwell = 0.0, 0, 0
                self.ctrl.say(f"Placing bottle {n} on the plate's front row")
                self._set("TRANSPORT", f"carrying bottle {n}: driving to a free front-row spot")
                return
            if self.dwell < 3:                       # give the camera a few frames after the last move
                self.dwell += 1
                return
            self.dwell = 0
            if self._search_turn():
                self._drop_failed("no free spot on the plate's front row found")
            else:
                self._set("TRANSPORT", f"sweep {self.sweeps + 1}/{self.cfg['max_search_turns']} for the plate's front row")
            return
        self.row_target, arrived, why = self._row_go(obs, self.row_target, rechoose=getattr(self, "row_estimated", False))
        if self._row_ready():
            self.row_estimated = False
        if why and "standing" in why:                # taken after all: pick another spot
            self.row_used.append(self.row_target)
            self.row_target = None
            return
        if why:
            self.ctrl.say(f"Cannot reach the plate's front row: {why} - holding bottle {n}. Mission paused.", "error")
            self.row_target = None
            self.pause(f"holding bottle {n}: {why}")
            return
        if arrived:
            if not self._row_ready():
                return self._row_unconfirmed(f"bottle {n}")
            self.dwell = 0
            self._set("DROP", f"placing bottle {n} on the plate's front row")

    def _row_unconfirmed(self, what):
        """At the plate but no free dot seen at the spot: wait a few frames, then stop holding the vial (never place
        on an unconfirmed spot, never set it down this close to the plate)."""
        if self.dwell < 8:
            self.dwell += 1
            return
        self.dwell = 0
        self.ctrl.say(f"Cannot see a free front-row spot where {what} should go - holding it. Mission paused: check "
                      "the plate, then resume (or take the vial from the gripper).", "error")
        self.row_target = self.route = None
        self.pause(f"holding {what}: front-row spot not confirmed")

    def _row_drop(self, obs):
        n = self.target
        res = self.ctrl.request({"type": "drop", "platform": None, "target_xy": self._row_place_xy(),
                                 "surface_z_cm": float(plate_row_config(self.full_cfg)["plate_z_cm"])}, "auto")
        if not res["ok"]:
            self.ctrl.arm.resume()
            self._drop_failed(f"place failed: {res['reason']}")
            return
        self.row_used.append(self.row_target)
        self._spot_filled()
        self.done.add(n)
        self.mem.set_bottle(n, "placed", self.attempts[n])
        if self.registry is not None:
            self.registry.set_status("bottle", n, "delivered", tuple(round(v, 1) for v in self.row_target))
        self.ctrl.say(f"Bottle {n} placed on the plate's front row ({len(self.done)} done)")
        self.ctrl.emit("object_delivered")
        self.row_target = None
        self._pulse("back", 1000)
        self.dwell = 0
        self._set("VERIFY", f"checking that bottle {n} was released")

    def _spot_filled(self):
        if self.desk is not None and self.row_node is not None:
            self.desk.filled.add(self.row_node)
        self.row_node = self.route = self.lane_x = None
        self.lane_tries = self.retreats = 0
        self.row_bare, self.row_looks = None, 0
        self.row_read, self.row_other, self.row_replan = None, 0, False

    # ---- A* navigation
    def _map_obstacle(self):
        """The ultrasonic only sees straight ahead: sweep +-45 deg so the obstacle's WIDTH is in the grid before
        A* plans around it (each sample is added to the occupancy grid by the controller)."""
        self.ctrl.scan(span_deg=int(self.cfg.get("obstacle_scan_deg", 45)), step_deg=15)

    def _plan_detour(self, b, us):
        """Mark the obstacle in the occupancy grid and plan around it to the bottle's floor position."""
        if self.nav is None:
            return
        import math as _m
        x, y, h = self.nav.pose()
        if us is not None:
            self.nav.add_range(us)
        self._map_obstacle()
        rng = b.get("range_cm_est") or 50.0
        a = _m.radians(h + b["bearing_deg"])
        gx, gy = x + rng * _m.sin(a), y + rng * _m.cos(a)
        path = self.nav.plan(gx, gy, clear_goal_cm=12.0)
        if path and len(path) > 1:
            self.detour = path[:-1]                       # last leg is done by the vision approach
            self.ctrl.say(f"A* detour around the obstacle: {len(self.detour)} waypoint(s)")
        else:
            self.ctrl.say("No free path found around the obstacle - retrying the direct approach", "warn")

    def _follow_detour(self):
        wx, wy = self.detour[0]
        turn, dist = self.nav.steer(self.nav.pose(), wx, wy)
        if abs(turn) > 6:
            side = "right" if turn > 0 else "left"
            r = self._track_nav(self.ctrl.request({"type": "drive", "direction": side, "angle_deg": abs(turn)}, "auto"))
            if not r.get("ok"):
                # refused (vial keep-out) or failed: retrying the same turn every tick only repeated the refusal
                # until the approach timed out (Webots run, 2026-12-20). Drop the detour and count an attempt.
                self.detour = []
                if self._keepout_refused(side):
                    return self._defer(self.target, f"the detour needs a {side} turn the vial keep-out refuses")
                self.attempts[self.target] += 1
                if self.attempts[self.target] >= int(self.cfg["max_attempts_per_bottle"]):
                    return self._bottle_failed(self.target, "detour blocked")
                self._set("TRACK", "detour turn failed - re-planning")
            return
        if dist < 6:
            self.detour.pop(0)
            if not self.detour:
                self._set("TRACK", f"detour done - re-acquiring bottle {self.target}")
            return
        r = self._track_nav(self.ctrl.request({"type": "drive", "direction": "forward", "distance_cm": min(dist, 30.0)}, "auto"))
        if r.get("reason") == "obstacle" and self._keepout_refused("forward"):
            return self._defer(self.target, "the detour passes too close to another vial")
        if r.get("reason") == "obstacle":
            self.nav.add_range(self.ctrl.sensors.get("dist_cm"))
            self._map_obstacle()
            self.detour = []
            self._set("TRACK", "detour blocked - re-planning")

    def _s_return_home(self, obs):
        if self.ctrl.mode != "auto":
            return
        if self.after_return is not None and self.desk is not None:
            return self._desk_return()
        hx, hy, hh = self.start_pose if self.after_return is not None else (0.0, 0.0, 0.0)
        x, y, h = self.nav.pose()
        if math.hypot(x - hx, y - hy) < float(self.cfg.get("home_tolerance_cm", 10.0)):
            turn = (h - hh + 180) % 360 - 180
            if abs(turn) > 10:
                self.ctrl.request({"type": "drive", "direction": "left" if turn > 0 else "right",
                                   "angle_deg": abs(turn)}, "auto")
            if self.after_return is not None:
                return self._returned()
            self.ctrl.say("Home position reached")
            self.ctrl.emit("home")
            self._set("IDLE", "at home")
            self._quit.set()
            return
        if not self.detour:
            self.home_tries = getattr(self, "home_tries", 0) + 1
            path = self.nav.plan(hx, hy, clear_goal_cm=15.0)
            if (not path or self.home_tries > 8) and self.after_return is not None:
                return self._returned("no free way found")
            if not path or self.home_tries > 8:
                self.ctrl.say("No path home found", "error")
                self._set("FAILED", "no path home")
                self._quit.set()
                return
            self.detour = path
        wx, wy = self.detour[0]
        turn, dist = self.nav.steer((x, y, h), wx, wy)
        if abs(turn) > 6:
            side = "right" if turn > 0 else "left"
            r = self.ctrl.request({"type": "drive", "direction": side, "angle_deg": abs(turn)}, "auto")
            if self._keepout_refused(side):
                self.detour = []                               # re-plan (counts toward home_tries) instead of looping
            return
        if dist < 6:
            self.detour.pop(0)
            return
        r = self._track_nav(self.ctrl.request({"type": "drive", "direction": "forward", "distance_cm": min(dist, 40.0)}, "auto"))
        if r.get("reason") == "obstacle":
            self.ctrl.say(f"Obstacle on the way home ({self.ctrl.sensors.get('dist_cm')} cm) - mapping it, re-planning with A*", "warn")
            self.nav.add_range(self.ctrl.sensors.get("dist_cm"))
            self._map_obstacle()
            self.detour = []                                   # re-plan with the new obstacle

    def _s_paused(self, obs):
        time.sleep(0.1)

    def _s_complete(self, obs):
        time.sleep(0.2)

    def _s_failed(self, obs):
        time.sleep(0.2)

    # ---- failure handling
    def _bottle_failed(self, n, why):
        self.ctrl.say(f"Giving up on bottle {n}: {why}", "warn")
        if self.attempts[n] >= int(self.cfg["max_attempts_per_bottle"]) or why.startswith("timeout"):
            self.failed.add(n)
            self.mem.set_bottle(n, "failed", self.attempts[n])
        if self.registry is not None and n is not None and n in self.failed:
            self.registry.set_status("bottle", n, "failed")
        self.target = None
        self.target_track = None
        self.detour = []
        self.swept, self.sweeps = 0.0, 0
        self._set("SEARCH", f"skipped bottle {n}")

    def _drop_failed(self, why):
        n = self.target
        # Set it down on the desk where the arm picks (the spot just driven over to reach the vial), released
        # 0.5 cm above the desk. The bare "drop" used the place poses calibrated for the raised slot platform:
        # in Webots the vial fell 1.8 cm onto the desk (2026-12-20).
        spot = self.ctrl._pose_point("pick_reach")
        ko = getattr(self.ctrl, "keepout", None)
        if ko is not None and self.nav is not None and ko.occupied(self.nav.pose(), spot, 2 * ko.r + ko.c["clearance_cm"] + 4.0):
            self.ctrl.say(f"Cannot place bottle {n}: {why}, and another vial is near the set-down spot. Holding it - "
                          "mission paused: take the vial from the gripper or move the robot, then resume.", "error")
            self.pause(f"holding bottle {n}: no clear spot to set it down")
            return
        self.ctrl.say(f"Cannot place bottle {n}: {why}. Setting it down on the desk in front of the robot.", "warn")
        self.ctrl.request({"type": "drop", "platform": None, "target_xy": [round(spot[0], 1), round(spot[1], 1)],
                           "surface_z_cm": 0.0}, "auto")
        self.failed.add(n)
        self.mem.set_bottle(n, "failed", self.attempts[n])
        if self.registry is not None:
            self.registry.set_status("bottle", n, "failed")
        self.target = None
        self.phase = "find"
        self.row_target = self.route = self.row_node = None
        self.swept, self.sweeps = 0.0, 0
        self._set("SEARCH", f"bottle {n} set down; continuing")

    def _registry_status(self, obs):
        pass                                                    # registry is fed by the app's vision hook

    # ------------------------------------------------------------------ status for UI
    def snapshot(self):
        total = len(self.targets) if self.targets else None
        return {
            "state": self.state, "detail": self.detail, "target": self.target,
            "done": sorted(self.done), "failed": sorted(self.failed), "seen": sorted(self.seen),
            "targets": self.targets, "total": total, "steps": self.steps,
            "progress_pct": round(100.0 * (len(self.done) + len(self.failed)) / total, 0) if total else None,
            "elapsed_s": round(time.time() - self.started_at, 0) if self.started_at else 0,
            "finished_reason": self.finished_reason, "phase": self.phase if self.state == "TRANSPORT" else None,
            "target_track": self.target_track, "detour": len(self.detour), "states": STATES,
            "anomalies": self.monitor.stats(),
            "running": bool(self._thread and self._thread.is_alive() and not self._quit.is_set()),
        }


    # ================================================================== click-to-target task
    # The operator chose an object (and optionally a destination) by clicking the camera view; see targeting.py.
    def start_click(self):
        t = self.targeting
        held = self.ctrl.holding if t is not None else None     # still in the gripper after a stopped task
        if t is None or (t.pick is None and held is None):
            return {"ok": False, "reason": "click an object in the camera view first (SELECT OBJECT)"}
        if self._thread and self._thread.is_alive():
            self._quit.set()
            self._thread.join(timeout=3)
        self._quit.clear()
        self._paused.clear()
        resumed = self._carries_on()
        self._close_return("a new click task was started")
        self._reset_progress()
        self._remember_start(resumed)
        if self.desk is not None and self.targeting.place is not None and self.nav is not None:
            self.row_node = self.targeting.place.get("node")
            self.spot_asked = self.row_node is not None
        self.click_mode = True
        self.click_tries, self.detour, self.blind, self.click_steps = 0, [], 0, 0
        self.mem.start_run("click")
        p = t.pick or {"kind": "object"}
        self.target = p.get("number") if held is None else (held if held > 0 else None)
        self.target_track = p.get("track_id")
        dest = t.place
        dtxt = "put it down here" if dest is None else "put it on the plate's front row"
        self.ctrl.arm.resume()
        if held is not None:                         # carry on with it: never try to pick a second object
            self._set("TRANSPORT", f"already holding it -> {dtxt}")
            self.ctrl.say(f"Click task started: already holding an object - {dtxt}")
        else:
            self._set("TRACK", f"click target: {p['kind']} {p.get('number') or ''} -> {dtxt}")
            self.ctrl.say(f"Click task started: pick the selected {p['kind']}, then {dtxt}")
        self.ctrl.emit("mission_started")
        self._thread = threading.Thread(target=self._loop, daemon=True, name="mission")
        self._thread.start()
        return {"ok": True, "reason": "click task started"}

    def _click_end(self, why, ok=True):
        if self.auto_run:
            return self._auto_end(why, ok)
        fresh = self.after_return is None            # else the operator may have selected the next one meanwhile
        if ok and fresh and self.targeting is not None:
            self.targeting.clear()
        if ok and self._go_back(self._click_end, why, ok):
            return
        self.click_mode = False
        self.mem.end_run(why)
        self.ctrl.say(f"Click task {'complete' if ok else 'failed'}: {why}", "info" if ok else "error")
        self.ctrl.emit("mission_complete" if ok else "waiting")
        self._set("COMPLETE" if ok else "FAILED", why)
        self._quit.set()

    def _click_target(self, obs):
        c = obs.get("click") or {}
        p = c.get("pick")
        if p is None:
            return None, "the target was cleared"
        if p.get("world") is not None and self.nav is not None and self.targeting is not None:
            # a fixed desk point (targeting.py): steer on it from odometry, seen or not
            tx, ty = self.targeting.to_arm(p["world"])
            r = float(self.cfg.get("vial_radius_cm", 1.4))
            return dict(p, bearing=round(math.degrees(math.atan2(tx, ty)), 2),
                        range=round(max(0.0, math.hypot(tx, ty) - r), 1), target_xy=[round(tx, 1), round(ty, 1)]), ""
        if p.get("lost", 0) > 0 or "bearing" not in p:
            return None, "lost sight of the target"         # never steer on an old bearing: hold and look
        return p, ""

    def _click_distance(self, p):
        us = self.ctrl.sensors.get("dist_cm")
        est = p.get("range")
        centred = abs(p.get("bearing", 99)) <= float(self.cfg["center_tolerance_deg"]) + 2
        if est is None:                                   # generic object without floor calibration: ultrasonic
            return us if centred else None
        if us is not None and centred and abs(us - est) < max(15.0, 0.6 * est):
            return us
        return est

    def _blind_step(self, obs):
        """Target not seen in this frame (far away, flickering, or blurred after a turn): after a few frames, move
        toward where it was last seen - its remembered world bearing - so it grows and is detected again."""
        if self.lost < 3 or self.targeting is None:
            return False
        p = (obs.get("click") or {}).get("pick") or {}
        pred = self.targeting._predicted(p) if p else None
        if pred is None or self.blind > int(self.cfg.get("click_blind_steps", 8)):
            return False
        self.blind += 1
        if abs(pred) > float(self.cfg["center_tolerance_deg"]):
            self._pulse("right" if pred > 0 else "left", self._turn_ms(pred))
        else:
            self._drive_with_limit("forward", 350, self.full_cfg["safety"]["obstacle_stop_cm"])
        self.lost = 0
        return True

    def _pick_reach(self):
        """Distance ahead of the base axis where the wristless arm grips a vial standing on the desk upright."""
        ik = self.ctrl.ik
        return float(ik.vertical_reach(float(ik.k["grasp_z_cm"])))

    def _click_go(self, p):
        """One step toward picking the selected object at its fixed desk point (calibrated camera).

        No exact aiming: the arm's base swings to the object, so the robot only has to bring it to the arm's
        upright reach (13.4 cm ahead of the base, +-1 cm = jaws within 4 deg of vertical). It turns only when the
        object is well off to the side. The old ALIGN step wanted the bearing within 2.5 deg while the shortest
        turn pulse turns ~10 deg, and the vial keep-out refused turns that brought the bumper corner near the
        target: both ended click tasks with "timed out in ALIGN" (2026-12-21)."""
        self.click_steps += 1
        if self.click_steps > int(self.cfg.get("click_max_steps", 60)):
            return self._click_end("could not bring the object within the arm's reach", ok=False)
        tx, ty = p["target_xy"]
        dist, bearing, r = math.hypot(tx, ty), math.degrees(math.atan2(tx, ty)), self._pick_reach()
        side = "right" if bearing > 0 else "left"
        if abs(dist - r) <= 1.0 and abs(bearing) <= 40.0:
            return self._set("PICK", f"picking the selected {p['kind']}")
        if abs(bearing) > (12.0 if dist > r + 10.0 else 40.0) or abs(tx) >= r - 1.0:
            res = self._pulse(side, self._turn_ms(bearing))
            if res.get("reason") == "obstacle" and self._keepout_refused(side):
                self._pulse("back", 300)                 # too close to turn: back off a little, then turn
            return self._set("APPROACH", f"turning toward the selected {p['kind']} ({bearing:+.0f} deg)")
        want = ty - math.sqrt(max(0.0, r * r - tx * tx))  # drive along the heading by this much (+ forward)
        ms = abs(want) / float(self.drive_cfg["forward_cm_per_s"]) * 1000.0
        ms = max(120.0, min(900.0, ms * (0.8 if dist > r + 10.0 else 1.0)))
        if want > 0:
            self._drive_with_limit("forward", ms, self.full_cfg["safety"]["approach_min_cm"] + 0.5)
        else:
            self._pulse("back", ms)
        self._set("APPROACH", f"driving to the selected {p['kind']} ({dist - r:+.0f} cm to reach)")

    def _c_track(self, obs):
        p, why = self._click_target(obs)
        if p is not None and p.get("target_xy") is not None:
            return self._click_go(p)
        if p is None:
            self.lost += 1
            if self._blind_step(obs):
                return
            if self.lost > 25:
                self._click_end(why, ok=False)
            return
        self.blind = 0
        self.lost = 0
        if self._turn_to(p["bearing"] - float(self.cfg.get("pick_offset_deg", 0.0))):
            self._set("APPROACH", f"driving to the selected {p['kind']}")

    def _c_align(self, obs):
        return self._c_approach(obs, align=True)

    def _c_approach(self, obs, align=False):
        p, why = self._click_target(obs)
        if p is not None and p.get("target_xy") is not None:
            return self._click_go(p)
        if p is None:
            self.lost += 1
            if self.lost > 25:
                us = self.ctrl.sensors.get("dist_cm")
                pick_d = float(self.cfg["pick_distance_cm"])
                if self.state == "ALIGN" and us is not None and us <= pick_d + 4:
                    return self._set("PICK", "target below the camera view - picking by ultrasonic")
                self._click_end(why, ok=False)
            return
        self.lost = 0
        pick_d = float(self.cfg["pick_distance_cm"])
        tol = float(self.cfg["center_tolerance_deg"]) * (0.7 if align else 1.0)
        err = p["bearing"] - float(self.cfg.get("pick_offset_deg", 0.0))
        if abs(err) > tol:
            self._pulse("right" if err > 0 else "left", self._turn_ms(err))
            return
        d = self._click_distance(p)
        if d is None:                                     # no range yet: creep forward carefully
            self._drive_with_limit("forward", 150, self.full_cfg["safety"]["obstacle_stop_cm"])
            return
        if d <= pick_d + 1.2:
            return self._set("PICK", "picking the selected object")
        if not align and d <= pick_d + float(self.cfg.get("align_band_cm", 8.0)):
            return self._set("ALIGN", f"aligning ({d:.0f} cm)")
        ms = self._approach_ms(d - pick_d)
        if align:
            ms = min(ms, 160.0)
        r = self._drive_with_limit("forward", ms, max(self.full_cfg["safety"]["approach_min_cm"] + 0.5, pick_d - 3.0))
        if r.get("reason") == "obstacle":
            us = self.ctrl.sensors.get("dist_cm")
            if us is not None and us <= pick_d + 2.5:
                self._set("PICK", "picking the selected object")
            else:
                self.click_tries += 1
                self._pulse("back", 500)
                if self.click_tries >= int(self.cfg["max_attempts_per_bottle"]):
                    self._click_end("path to the target is blocked", ok=False)

    def _c_pick(self, obs):
        req = {"type": "pick", "number": self.target}
        p, _ = self._click_target(obs)
        if self.auto_run and self.targets is not None:       # last look: does its label say something else after all?
            w = (self.targeting.pick or {}).get("world")
            other = [b["stable_number"] for b in obs.get("bottles", []) if w is not None and b.get("stable_number") not in
                     (None, self.target) and self.targeting._near_world({"world": w}, [b]) is not None]
            if other:
                return self._click_end(f"the label now reads {other[0]}, not {self.target}", ok=False)
        if p is not None and p.get("target_xy") is not None and not self.ctrl.link.simulated:
            req["target_xy"] = p["target_xy"]               # the vial's axis from the fixed desk point
        res = self.ctrl.request(req, "auto")
        if res["ok"]:
            if self.ctrl.holding is None:
                self.ctrl.holding = self.target if self.target is not None else -1
            if self.registry is not None and self.target is not None:
                self.registry.set_status("bottle", self.target, "picked")
            self.phase, self.sweeps, self.swept, self.detour = "find", 0, 0.0, []
            return self._set("TRANSPORT", "carrying the object to the selected place")
        self.ctrl.arm.resume()
        self.ctrl.request({"type": "arm_pose", "pose": "home"}, "auto")
        self.click_tries += 1
        if self.click_tries >= int(self.cfg["max_attempts_per_bottle"]):
            return self._click_end(f"pick failed: {res['reason']}", ok=False)
        self._set("TRACK", "retrying the pick")

    def _c_transport(self, obs):
        t = self.targeting
        dest = t.place if t is not None else None
        if dest is None and not self.auto_run:
            return self._set("DROP", "putting the object down here")
        if self.desk is not None and (self.row_node is not None or self.auto_run):
            arrived, why = self._desk_transport(obs, "the object")
            if why:
                go = "choose another spot, or clear the way, then resume" if self.auto_run else "choose another spot"
                return self._click_end(f"{why} - holding the object; {go}", ok=False)
            if arrived:
                if not self._row_ready():
                    if self.dwell < 8:
                        self.dwell += 1
                        return
                    self.dwell = 0
                    why = self._spot_question(
                        "it cannot be seen free: something may hide its mark or lie there" if self._row_number_read(self.row_target)
                        else "its printed number cannot be read", self._other_spots())
                    return self._click_end(f"{why} - holding the object; choose another spot, or clear the way"
                                           + (", then resume" if self.auto_run else ""), ok=False)
                self._set("DROP", f"placing on front-row spot {self.row_node}")
            return
        if self.row_target is None:
            self.row_target = tuple(dest["world"])
            self.row_confirmed_t = 0.0
            self.dwell = 0
        self.row_target, arrived, why = self._row_go(obs, self.row_target)   # the operator's spot: nearest dot to it
        if why:
            return self._click_end(f"{why} - holding the object; choose another spot", ok=False)
        if arrived:
            if not self._row_ready():
                if self.dwell < 8:
                    self.dwell += 1
                    return
                return self._click_end("cannot see a free front-row spot where the object should go - holding it",
                                       ok=False)
            self._set("DROP", "placing on the selected front-row spot")

    def _c_drop(self, obs):
        dest = self.targeting.place if self.targeting is not None else None
        placing = (dest is not None or self.auto_run) and self.row_target is not None
        if self.auto_run and not placing:
            return self._click_end("the front-row spot was lost before the vial was set down", ok=False)
        if placing:
            req = {"type": "drop", "platform": None, "target_xy": self._row_place_xy(),
                   "surface_z_cm": float(plate_row_config(self.full_cfg)["plate_z_cm"])}
        else:
            # no place chosen: set it back down on the desk in front of the robot, at the upright reach, released
            # 0.5 cm up. The bare drop used the plate's place poses and let the vial fall ~6 cm onto the desk.
            r = self._pick_reach()
            ko = getattr(self.ctrl, "keepout", None)
            if ko is not None and self.nav is not None and ko.occupied(self.nav.pose(), (0.0, r), 2 * ko.r + ko.c["clearance_cm"] + 4.0):
                return self._click_end("another vial is near the set-down spot in front of the robot - still holding "
                                       "the object; choose a place on the plate", ok=False)
            req = {"type": "drop", "platform": None, "target_xy": [0.0, round(r, 1)], "surface_z_cm": 0.0}
        res = self.ctrl.request(req, "auto")
        if res["ok"] and placing:
            self.placed += 1
            self._spot_filled()
        self.row_target = None
        if not res["ok"]:
            self.ctrl.arm.resume()
            return self._click_end(f"place failed: {res['reason']}", ok=False)
        if self.registry is not None and self.target is not None:
            self.registry.set_status("bottle", self.target, "delivered")
        self.ctrl.emit("object_delivered")
        self._pulse("back", 800)
        self._click_end("object placed")
