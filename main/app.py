"""Assembles the whole robot (real hardware or simulation) and routes text/voice commands."""
import copy
import math
import time

from .autonomy.commands import parse_command
from .autonomy.controller import RobotController
from .autonomy.desk_route import DeskRoute
from .autonomy.local_llm import LocalReasoner
from .autonomy.mission import Mission
from .autonomy.navigation import Navigator
from .autonomy.planner import AIPlanner, to_controller_action
from .core.memory import Memory
from .core.registry import ObjectRegistry
from .core.safety import SafetyGuard
from .core.settings import prox_mask, resolve
from .hardware.arm import ArmController
from .hardware.pca9685 import NullPCA9685, PCA9685
from .hardware.rgb_light import StatusLight
from .hardware.serial_link import ArduinoLink, LinkError
from .interface.speech import Speaker, SpeechListener
from .vision import CameraManager, VisionSystem, VisionWorker
from .vision.label_book import facing, read_votes
from .vision.plate_row import plate_edge, refine_edge
from .vision.targeting import ClickTargeting
from .vision.workbench import WorkbenchOverlay

WEBOTS_START_Y = 45.0                                        # workbench.wbt: the robot starts at (0, 45) cm, facing +y


class Robot:
    def __init__(self, cfg, simulate=False, sim_bottles=5, sim_seed=1, sim_speed=30.0, sim_numbers=None, webots=None):
        """webots = host of a running Webots simulation (run.py --webots): the real hardware code paths are used,
        talking to the simulated UNO, PCA9685 and cameras (see main/hardware/webots.py)."""
        self.cfg = cfg = copy.deepcopy(cfg)
        cfg["simulate"] = simulate or cfg.get("simulate", False)
        self.simulated = cfg["simulate"]
        self.webots = webots if not self.simulated else None
        if self.webots:
            from .hardware import webots as wb
            wb.apply_config(cfg, self.webots)
        self.world = None
        self.memory = Memory(":memory:" if (self.simulated or self.webots) else resolve(cfg, cfg["memory"]["db_path"]))
        self.guard = SafetyGuard(cfg, simulated=self.simulated)
        self.light = StatusLight(cfg)
        self.arm_ok = True

        if self.simulated:
            from .hardware.sim import SimCamera, SimLink, SimPCA, SimWorld
            cfg["mission"]["settle_s"] = 0.12
            cfg["mission"]["verify_pick_by_vision"] = True
            cfg["vision"]["valid_bottles"] = cfg["vision"]["valid_slots"] = None   # simulator uses any number
            if cfg["vision"].get("detector") == "vial":
                cfg["vision"]["detector"] = "handwritten"
            self.world = SimWorld(cfg, n_bottles=sim_bottles, seed=sim_seed, numbers=sim_numbers, time_scale=sim_speed)
            link, pca, camera = SimLink(self.world, cfg), SimPCA(self.world, cfg), SimCamera(self.world)
        else:
            s = cfg["serial"]
            link = ArduinoLink(s["port"], s["baud"], s["timeout_s"])
            try:
                link.set_motor_map(cfg["motors"]["map"])
                print(f"[drive] motor wiring map sent: {' '.join(cfg['motors']['map'])}")
            except LinkError as exc:
                print(f"[drive] WARNING: could not send the motor wiring map ({exc}). Upload the new "
                      "arduino/robot firmware (arduino/robot/robot.ino) or the drive directions may be wrong.")
            try:
                link.set_motor_trim(cfg["motors"].get("trim", [1.0, 1.0, 1.0, 1.0]))
            except LinkError as exc:
                print(f"[drive] NOTE: motor TRIM not applied ({exc}); upgrade to arduino/robot 2.0 to enable trim.")
            mask = prox_mask(cfg)
            try:
                link.set_proximity(mask)
                print(f"[safety] proximity sensors enabled: mask {mask}" if mask else
                      "[safety] proximity sensors DISABLED (config proximity.enabled = false)")
            except LinkError as exc:
                print(f"[safety] WARNING: proximity sensors not configured ({exc}). Flash arduino/robot/robot.ino "
                      "2.1 - without it the table-edge stop is inactive.")
            try:
                if self.webots:
                    pca = wb.WebotsPCA(self.webots)
                else:
                    p = cfg["pca9685"]
                    pca = PCA9685(p["i2c_bus"], p["address"], p["frequency_hz"], p["min_us"], p["max_us"])
            except Exception as exc:
                print(f"[arm] PCA9685 not available ({exc}). Arm actions are DISABLED.")
                pca, self.arm_ok = NullPCA9685(), False
            camera = CameraManager(cfg)

        self.arm = ArmController(cfg, pca)
        self.camera = camera
        self.ctrl = RobotController(cfg, link, self.arm, self.light, self.guard, self.memory)
        self.ctrl.arm_ok = self.arm_ok
        if self.world is not None:
            self.arm.time_scale = self.ctrl.time_scale = self.world.time_scale
        self.vision = VisionSystem(cfg)
        # a label whose cap is out of view is ambiguous: while carrying a bottle the robot is looking for
        # slots, otherwise it is looking for bottles
        self.vision.expect_fn = self._vision_expectation
        if self.world is not None:
            self.vision.slot_memory_s /= self.world.time_scale     # simulated time runs faster
        self.feed = VisionWorker(cfg, camera, self.vision)
        self.nav = Navigator(cfg)
        self.ctrl.nav = self.nav
        self.registry = ObjectRegistry(self.memory, include_slots=self.simulated, snap_to_workbench=self.simulated)
        self.feed.on_obs.append(lambda obs: self.registry.observe(obs, self.nav.pose()))
        hfov = math.radians(cfg["camera"]["hfov_deg"])
        self.targeting = ClickTargeting(cfg, self.nav, lambda W: (W / 2) / math.tan(hfov / 2))
        if self.world is not None and self.targeting.p2w is None:
            self._sim_floor_calibration()
        if self.webots:                                      # never the real camera's calibration file
            self.targeting.p2w = wb.front_camera_p2w(cfg)
            self.targeting.calibration = "simulated camera (Webots)"
        self.ctrl.p2w = self.targeting.p2w
        if self.vision.vial is not None:
            self.vision.vial.p2w = self.targeting.p2w
        self.workbench = None
        wb_cfg = cfg.get("workbench") or {}
        self.workbench_overlay_on = bool(wb_cfg.get("overlay", True))
        self.workbench_target = None
        if wb_cfg.get("enabled", True):
            mp = resolve(cfg, wb_cfg.get("map_path", "data/workbench_map.json"))
            if mp.exists():
                self.workbench = WorkbenchOverlay(mp, max_reproj_px=float(wb_cfg.get("max_reproj_px", 4.0)))
        if self.workbench is not None:
            self.feed.post_annotate = self._annotate_workbench
            if not self.simulated:
                self.vision.workbench = self.workbench      # vial mode: slots come from the map registration
        self.desk = None
        if not self.simulated and (cfg["mission"].get("desk") or {}).get("enabled", True):
            self.desk = DeskRoute(cfg)                       # start pose + workbench map -> odometry (D46)
            self.ctrl.keepout.off_desk, self.ctrl.keepout.is_rod = self.desk.off_desk, self.desk.is_rod
        self.targeting.desk, self.targeting.keepout = self.desk, self.ctrl.keepout
        self.feed.on_obs.append(self._relocalize)            # first: the others use the corrected pose
        self.feed.on_obs.append(lambda obs: self.targeting.update(obs, self.feed.frame, self._frame_settled(obs)))
        self.feed.on_obs.append(self._keepout_observe)
        self.feed.on_obs.append(self._read_labels)
        if "wrist" in (getattr(camera, "sources", None) or {}):
            self.ctrl.grab_wrist = self._grab_wrist
        self.mission = Mission(cfg, self.ctrl, self.feed, self.memory, self.registry, self.nav)
        self.mission.targeting = self.targeting
        self.mission.workbench = self.workbench
        self.mission.can_read_labels = self.vision.vial is not None
        self.mission.desk, self.mission.before_start = self.desk, self.sync_start_pose
        self.sync_start_pose(always=True)
        self.mission.camera = self.camera
        self.ctrl.mission = self.mission
        self.llm = LocalReasoner(cfg)
        self.planner = AIPlanner(cfg)
        self.speaker = Speaker(cfg)
        self.ctrl.events.append(self.speaker.event)
        self.voice = SpeechListener(cfg, lambda text: self.handle_text(text, "voice"), self.speaker)
        self.feed.overlay = lambda: f"{self.ctrl.mode.upper()} | {self.mission.state} {self.mission.detail}"[:90]
        self.last_command = None
        if self.arm_ok:
            self._arm_start()
        self.speaker.event("waiting")

    def _vision_expectation(self):
        """What a label with its cap out of view should be taken for (see ClassicalDetector.detect)."""
        if self.ctrl.holding is not None:
            return "slot"                                    # carrying a bottle: looking for its slot
        if self.ctrl.mode == "manual":
            return "bottle"                                  # operator drives up to bottles
        m = self.mission
        if m.state in ("TRACK", "APPROACH", "ALIGN", "PICK") and m.target is not None:
            return ("bottle", m.target)                      # only the bottle already being approached
        return "slot"

    def _arm_start(self):
        self.ctrl.say("Moving the arm to its home pose")
        self.arm.start()

    # ------------------------------------------------------------------ commands
    def handle_text(self, text, source="voice"):
        """Voice / typed command -> parsed -> validated -> executed."""
        action = parse_command(text)
        if action is None:
            phrase = self.llm.interpret(text)
            action = parse_command(phrase) if phrase else None
        self.last_command = {"text": text, "source": source, "t": time.time(),
                             "understood": action["type"] if action else None}
        if action is None:
            self.ctrl.say(f'Did not understand: "{text}"', "warn")
            return {"ok": False, "reason": "command not understood"}
        if action["type"] == "pick" and self.ctrl.mode == "auto":
            # "pick object 3" in AUTO mode = a mission that sorts only that bottle
            action = {"type": "mission", "op": "start", **({"targets": [action["number"]]} if action.get("number") else {})}
        self.ctrl.say(f'Command ({source}): "{text}" -> {action["type"]}')
        if source == "voice":
            self.speaker.history.append({"t": time.time(), "dir": "cmd", "text": action["type"]})
        res = self.ctrl.request(action, source)
        if action["type"] == "status" and res.get("ok"):
            sentence = self.status_sentence()
            self.speaker.say(sentence)
            res = {"ok": True, "reason": sentence}
        return res

    def _sim_floor_calibration(self):
        """Simulator only: the floor homography from the simulated camera's own projection (as calibrate_ik.py
        would measure it on the real robot with a fixed camera)."""
        if self.world is None:
            return
        from .hardware.ik import PixelToWorld
        world = [[-15, 15], [15, 15], [20, 60], [-20, 60], [0, 30]]
        pixels = [list(self.world._project(y, x, 0.0)) for x, y in world]
        self.targeting.p2w = PixelToWorld.fit(pixels, world)
        self.targeting.calibration = "simulated camera"

    def plan(self, text):
        """AI planner console: goal text -> validated high-level steps -> executed through the SafetyGuard."""
        v = self.cfg["vision"]
        res = self.planner.plan(text, {"mode": self.ctrl.mode, "mission": self.mission.snapshot(),
                                       "holding": self.ctrl.holding, "battery_pct": self.ctrl.sensors["batt_pct"],
                                       "objects": self.registry.table()[:12]}, v.get("valid_bottles"))
        results = []
        for step in res.get("plan", []):
            a = to_controller_action(step)
            if a is None:                                     # 'wait'
                time.sleep(min(step["args"].get("seconds", 0), 5))
                results.append({"step": step, "ok": True, "reason": "waited"})
                continue
            r = self.ctrl.request(a, "ai")
            if a["type"] == "status":
                self.speaker.say(self.status_sentence())
                r = {"ok": True, "reason": "status reported"}
            results.append({"step": step, "ok": r.get("ok"), "reason": r.get("reason")})
            if not r.get("ok"):
                break
        res["results"] = results
        self.ctrl.say(f"AI planner ({res.get('source')}): {res.get('say')} -> "
                      + (", ".join(f"{x['step']['action']}:{'ok' if x['ok'] else x['reason']}" for x in results) or "no action"))
        if res.get("plan"):
            self.planner.log[-1]["results"] = results
        return res

    def status_sentence(self):
        m = self.mission.snapshot()
        b = self.ctrl.sensors.get("batt_pct")
        return (f"Mode {self.ctrl.mode}. Mission {m['state'].lower().replace('_', ' ')}. "
                f"{len(m['done'])} delivered, {len(m['failed'])} failed. "
                + (f"Battery {b:.0f} percent." if b is not None else ""))

    def _annotate_workbench(self, img, obs):
        if not self.workbench_overlay_on or self.workbench is None:
            return img
        raw = self.feed.frame
        if not self.simulated and raw is not None and self.vision.workbench is not self.workbench:
            self.workbench.refine(raw)                       # (VisionSystem.inspect already refines in vial mode)
        if not self.workbench.locked and self.workbench.H is None:
            return img
        tid = self.workbench_target or (self.ctrl.holding if self.ctrl.holding and self.ctrl.holding > 0 else None)
        return self.workbench.draw_overlay(img, target_id=tid)

    def _detector_name(self):
        if self.vision.vial is not None:
            ver = getattr(self.vision.vial.backend, "version", None) or "vial-yolo"
            emb = "+emb" if (getattr(self.vision.vial, "embedder", None) and self.vision.vial.embedder.ready) else ""
            rdr = self.vision.vial.reader
            if rdr and rdr.ready:
                ocr = getattr(rdr, "backend_name", "printed-ocr")
                return f"{ver}{emb} + {ocr} + ByteTrack"
            return f"{ver}{emb} + ByteTrack"
        h = self.vision.hand
        if h is not None:
            return ("YOLOv8n" if h.yolo is not None else "ink") + " + ByteTrack"
        return "yolo+classical" if self.vision.yolo else "classical"

    def state(self):
        snap = self.ctrl.snapshot()
        snap["mission"] = self.mission.snapshot()
        latest = self.feed.latest() or {}
        oods = latest.get("ood", [])
        snap["vision"] = {"fps": round(self.feed.fps, 1), "detector": self._detector_name(),
            "model_version": getattr(self.vision.vial.backend, "version", None) if self.vision.vial is not None else None,
            "backend_role": getattr(self.vision, "vial_backend_role", None),
            "backup_model_ready": bool(getattr(self.vision, "vial_backup_ready", False)),
            "embedder_ready": bool(self.vision.vial and getattr(self.vision.vial, "embedder", None) and self.vision.vial.embedder.ready),
            "digit_reader_ready": bool(self.vision.vial and self.vision.vial.reader and self.vision.vial.reader.ready),
            "ocr_backend": getattr(self.vision.vial.reader, "backend_name", None) if (self.vision.vial and self.vision.vial.reader) else None,
            "bottles": [{"id": b.get("id"), "number": b.get("stable_number") or b.get("number"),
                         "range_cm": b.get("range_cm_est"), "bearing": b.get("bearing_deg")}
                        for b in latest.get("bottles", []) if b.get("number") is not None or b.get("hits", 0) >= 4],
            "markers": (
                [{"number": m.get("stable_number") or m.get("number"), "range_cm": m.get("range_cm_est")}
                 for m in latest.get("markers", [])]
                if self.simulated else []
            ),
            "oods": [{"box": o.get("box"), "score": o.get("score")} for o in oods],
            "ood_count": len(oods)}
        snap["voice"] = {"status": self.voice.status, "stt": self.voice.engine, "tts": self.speaker.engine,
                         "history": list(self.speaker.history)[-20:]}
        reg_rows = self.registry.table()
        snap["registry"] = reg_rows if self.simulated else [o for o in reg_rows if o.get("kind") != "slot"]
        snap["click"] = self.targeting.snapshot()
        snap["workbench"] = {
            "enabled": self.workbench is not None,
            "overlay": self.workbench_overlay_on,
            "locked": bool(self.workbench and self.workbench.locked),
            "inliers": self.workbench.inliers if self.workbench else 0,
            "reproj_rmse": self.workbench.reproj_rmse if self.workbench else None,
            "target_id": self.workbench_target,
            "active_camera": getattr(self.camera, "active_name", "front"),
            "node_count": len(self.workbench.nodes) if self.workbench else 0,
        }
        snap["map"] = self.nav.snapshot()
        snap["planner"] = {"backend": self.planner.backend, "log": list(self.planner.log)[-8:]}
        snap["config"] = {"arm_limits": self.cfg["arm"]["limits"], "valid_bottles": self.cfg["vision"].get("valid_bottles"),
                          "valid_slots": self.cfg["vision"].get("valid_slots")}
        if self.world is not None:
            with self.world.lock:
                snap["sim_truth"] = {"robot": [round(self.world.x, 1), round(self.world.y, 1), round(self.world.psi, 1)]}
        elif self.webots and hasattr(self.arm.pca, "pose"):
            p = self.arm.pca.pose()
            if p:
                snap["sim_truth"] = {"robot": [p["x_cm"], p["y_cm"], p["heading_deg"]], "source": "webots"}
                ev = self.arm.pca.vial_safety() if hasattr(self.arm.pca, "vial_safety") else None
                if ev:
                    snap["sim_truth"]["vial_safety"] = ev
        snap["vial_keepout"] = self.ctrl.keepout.snapshot(self.nav.pose())
        snap["grasp_check"] = self.ctrl.grasp.last
        snap["last_command"] = self.last_command
        snap["arm_ok"] = self.arm_ok
        snap["history"] = self.memory.history(5)
        return snap

    def _frame_settled(self, obs):
        """Can this front-camera frame be paired with the odometry pose? Not while the wheels turn (the pose is only
        updated when a drive pulse ends) and not while the arm moves (the swinging fingers and a lifted vial look
        like vials on the desk). Used by the vial keep-out map and to refine click targets: mid-drive frames made a
        click target creep toward the robot and the pick missed (Webots, 2026-12-21)."""
        if obs.get("camera", "front") != "front" or self.ctrl.moving or time.time() - self.ctrl.last_motion_end < 0.4:
            return False
        ts = float(obs.get("timestamp", time.time()))
        if ts < self.ctrl.last_motion_end + 0.25:
            return False                            # captured before the robot had settled (stale pose)
        return ts >= getattr(self.ctrl.arm, "last_move_t", 0.0) + 1.0   # the servos settle within ~1 s

    def _relocalize(self, obs):
        if not self._frame_settled(obs):
            return
        ko = self.ctrl.keepout
        p = edge = None
        if self.desk is not None and self.feed.frame is not None and self.targeting.p2w is not None:
            plate = self.targeting.plate
            plate.p2w = self.targeting.p2w
            ahead = ko.c["base_axis_ahead_cm"]
            if ko.moved_t > ko.fix_t and abs((self.nav.pose()[2] + 180.0) % 360.0 - 180.0) < 30.0:
                found = plate_edge(plate, self.feed.frame)
                edge = self.desk.pose_from_edge(refine_edge(plate, self.feed.frame, found), ahead)
        # the dots first (they fix the position to < 1 cm), else the vials and the plate's edge
        if self.desk is not None and self.feed.frame is not None and self.targeting.p2w is not None \
                and self.nav.pose()[1] > self.desk.row_y - 70.0:
            seen = plate.first_row(self.feed.frame)
            dots = [(s["xy"][0], s["xy"][1] + ahead) for s in seen]
            known = [self.desk.spots[n] for n in plate.identify(self.feed.frame, seen, self.nav.pose()[2])]
            p = ko.relocalize_plate(dots, self.nav.pose(), list(self.desk.spots.values()),
                                    [self.desk.spots[n] for n in self.desk.filled], self.ctrl.holding is not None, known)
            if p is not None and known and abs(p[0] - self.nav.pose()[0]) > 5.0:
                off = plate.place_offset_cm()
                ko.off_by(p[0] - self.nav.pose()[0], p[1] - self.nav.pose()[1],
                          [(self.desk.spots[n][0], self.desk.spots[n][1] - off) for n in self.desk.filled])
                self.mission.off_course(p[0] - self.nav.pose()[0])
        if p is None:
            p = ko.relocalize(obs, self.nav.pose(), self.targeting.p2w, edge)
        if p is not None:
            self.nav.set_pose(*p)

    def sync_start_pose(self, always=False):
        """Webots only: the world was reset or the robot was put somewhere else (its true pose is far from the
        odometry): take the new place over, as an operator sets it on the real robot with "set home". Small
        differences are left alone, so normal odometry drift still shows in the simulation."""
        if not self.webots or self.desk is None or not hasattr(self.arm.pca, "pose"):
            return
        p = self.arm.pca.pose()
        if not p:
            return
        if self.mission.state not in ("IDLE", "COMPLETE", "FAILED"):
            return
        x, y, h = p["x_cm"] - self.desk.c["start_x_cm"], p["y_cm"] - WEBOTS_START_Y, p["heading_deg"] % 360.0
        ox, oy, oh = self.nav.pose()
        # Vials it put on the plate that are gone: the world was reset. The robot itself then hardly moved - it waits at
        # its start anyway (D48) - and went on taking those spots for full and the desk's gaps for free.
        filled, there = self.desk.filled, self.arm.pca.vials() if self.desk.filled and hasattr(self.arm.pca, "vials") else None
        if there is not None:
            at = [(vx - self.desk.c["start_x_cm"], vy - WEBOTS_START_Y) for vx, vy in there]
            filled = {n for n in filled if any(math.hypot(vx - self.desk.spots[n][0], vy - self.desk.spots[n][1]) < 7.0
                                               for vx, vy in at)}
        reset = filled != self.desk.filled
        if always or reset or math.hypot(x - ox, y - oy) > 30.0 or abs((h - oh + 180.0) % 360.0 - 180.0) > 25.0:
            self.nav.set_pose(x, y, h)
            self.ctrl.keepout.clear()
            self.desk.filled = filled if there is not None else set()
            self.targeting.clear()
            if not always:
                self.ctrl.say(f"{'Vials were taken off the plate' if reset else 'The robot was moved'} in the simulation: "
                              "position taken over, vial map cleared", "warn")

    def _read_labels(self, obs):
        """A mission for certain bottle numbers is looking for them: read the labels at the vials' known places."""
        m, det, p2w = self.mission, self.vision.vial, self.targeting.p2w
        if not m.wants_labels() or det is None or p2w is None or not self._frame_settled(obs):
            return
        ko, pose, v = self.ctrl.keepout, self.nav.pose(), self.cfg["vision"]
        far = ko.f_px * float(v.get("bottle_digit_cm", 0.9)) / float(v.get("min_digit_px", 12))
        spots = []
        for xy in ko.confirmed(5):
            q = ko.picture_of(xy, pose, p2w)
            if q is not None and q[1] <= far and facing(pose, xy) and not m.labels.looked(xy, pose):
                spots.append((q[1], xy, q[0]))
        boxes = [b["box"] for b in list(obs.get("bottles", [])) + list(obs.get("ood", [])) if b.get("box")]
        for _, xy, spot in sorted(spots)[:2]:
            m.labels.add(xy, read_votes(det.reader.read_vial, det.min_conf, self.feed.frame, spot, boxes), pose)

    def _keepout_observe(self, obs):
        """Front-camera vials -> the controller's vial keep-out map (settled frames only, see _frame_settled)."""
        if not self._frame_settled(obs):
            return
        try:
            self.ctrl.keepout.observe(obs, self.nav.pose(), self.targeting.p2w)
            self._map_error = None
        except Exception as exc:                         # AUTO pulses are refused now (no fresh map): say why
            if getattr(self, "_map_error", None) != repr(exc):
                self._map_error = repr(exc)
                self.ctrl.say(f"The vial map cannot be updated ({exc!r}) - the robot will not drive by itself", "error")
            raise

    def _grab_wrist(self, timeout=3.0):
        """A wrist-camera frame captured after this call (the second fresh one, so no buffered frame)."""
        prev = self.camera.active_name
        self.camera.set_active("wrist")
        try:
            t, got, end = time.time(), 0, time.time() + timeout
            while time.time() < end:
                obs = self.feed.wait_newer(t, timeout=max(0.05, end - time.time()))
                if obs is None:
                    continue
                t = obs["timestamp"]
                if obs.get("camera") == "wrist":
                    got += 1
                    if got >= 2:
                        return None if self.feed.frame is None else self.feed.frame.copy()
            return None
        finally:
            if prev != "wrist":
                self.camera.set_active(prev)

    def shutdown(self):
        self.mission.shutdown()
        self.ctrl.stop()
        self.feed.stop()
        self.voice.stop()
        self.ctrl.close()
        try:
            self.ctrl.link.close()
        except Exception:
            pass
        self.light.set("off")
        self.light.close()

