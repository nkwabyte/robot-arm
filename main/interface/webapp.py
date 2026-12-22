"""Web control app ("FEF-AI4SD BOT CONTROL"): open the link from a phone or PC to monitor and drive the robot.

  /            dark industrial dashboard (static/index.html); /classic = the previous simple page

  - switch AUTO <-> MANUAL, start / pause / resume / reset the sorting mission
  - live annotated camera view, mission progress, battery %, ultrasonic distance and radar
  - EMERGENCY STOP (always available) and press-and-hold manual controls (robot stops when you let go)
  - type or tap commands ("turn left", "pick bottle 5") - same parser as the voice commands

Security: every API call and the video stream need the access code (a random token printed at start-up, or
set `web.token` / ROBOT_TOKEN).  Commands still pass through the safety validator, so a stolen link cannot
bypass limits, but treat the token like a password and use HTTPS (a tunnel such as Cloudflare does this).
"""
import hmac
import json
import threading
import time
from pathlib import Path

from flask import Flask, Response, jsonify, request, send_from_directory

from ..core.settings import ROOT

STATIC = Path(__file__).resolve().parents[1] / "static"
ASSETS = STATIC / "assets"
DRIVE_DIRS = {"forward": "forward", "back": "back", "left": "left", "right": "right"}
ARM_BUTTONS = {
    "pick": {"type": "pick"}, "drop": {"type": "drop"},
    "open": {"type": "gripper", "state": "open"}, "close": {"type": "gripper", "state": "close"},
    "arm_up": {"type": "arm_pose", "pose": "carry"}, "arm_down": {"type": "arm_pose", "pose": "pick_ready"},
    "home": {"type": "arm_pose", "pose": "home"}, "scan": {"type": "scan"},
}


def create_app(robot):
    app = Flask(__name__, static_folder=None)
    token = robot.cfg["web"]["token"]
    fails = {}
    drive_lock = threading.Lock()

    @app.before_request
    def authenticate():
        if request.path in ("/", "/classic", "/healthz", "/favicon.ico") or request.path.startswith("/assets/"):
            return None
        ip = request.remote_addr or "?"
        c, t0 = fails.get(ip, (0, time.time()))
        if c >= 10 and time.time() - t0 < 60:
            return jsonify(ok=False, reason="too many wrong access codes, wait a minute"), 429
        given = request.headers.get("X-Token") or request.args.get("t") or ""
        if not hmac.compare_digest(given.encode(), token.encode()):
            if time.time() - t0 > 60:
                c, t0 = 0, time.time()
            fails[ip] = (c + 1, t0)
            return jsonify(ok=False, reason="invalid access code"), 401
        fails.pop(ip, None)
        return None

    @app.after_request
    def headers(resp):
        if not request.path.startswith("/assets/") and request.path != "/api/events":
            resp.headers["Cache-Control"] = "no-store"
        resp.headers["X-Content-Type-Options"] = "nosniff"
        resp.headers["Referrer-Policy"] = "no-referrer"
        script_src = "script-src 'self' 'unsafe-inline'" if request.path == "/classic" else "script-src 'self'"
        resp.headers["Content-Security-Policy"] = (
            f"default-src 'self'; img-src 'self' data: blob:; style-src 'self' 'unsafe-inline'; {script_src}"
        )
        return resp

    @app.get("/")
    def index():
        return Response((STATIC / "index.html").read_text(encoding="utf-8"), mimetype="text/html")

    @app.get("/assets/<path:filename>")
    def assets(filename):
        return send_from_directory(ASSETS, filename, max_age=300)

    @app.get("/healthz")
    def healthz():
        return jsonify(ok=True)

    @app.get("/api/state")
    def state():
        return jsonify(robot.state())

    @app.post("/api/mode")
    def mode():
        m = (request.get_json(silent=True) or {}).get("mode")
        if m not in ("auto", "manual"):
            return jsonify(ok=False, reason="mode must be auto or manual"), 400
        return jsonify(robot.ctrl.request({"type": "mode", "mode": m}, "web"))

    @app.post("/api/mission")
    def mission():
        body = request.get_json(silent=True) or {}
        if body.get("op") not in ("start", "pause", "resume", "reset", "stop", "return_home", "click"):
            return jsonify(ok=False, reason="unknown mission operation"), 400
        a = {"type": "mission", "op": body["op"]}
        if body.get("targets"):
            try:
                a["targets"] = sorted({int(x) for x in body["targets"]})
            except (TypeError, ValueError):
                return jsonify(ok=False, reason="targets must be a list of numbers"), 400
        return jsonify(robot.ctrl.request(a, "web"))

    @app.post("/api/estop")
    def estop():
        return jsonify(robot.ctrl.request({"type": "estop"}, "web"))

    @app.post("/api/estop/clear")
    def estop_clear():
        return jsonify(robot.ctrl.request({"type": "clear_estop"}, "web"))

    @app.post("/api/manual")
    def manual():
        body = request.get_json(silent=True) or {}
        cmd = body.get("cmd")
        if cmd == "stop":
            return jsonify(robot.ctrl.request({"type": "stop"}, "web"))
        if cmd in DRIVE_DIRS:
            if not drive_lock.acquire(blocking=False):      # one pulse at a time: holding a button never queues up
                return jsonify(ok=True, reason="busy")
            try:
                return jsonify(robot.ctrl.request({"type": "drive", "direction": DRIVE_DIRS[cmd]}, "web"))
            finally:
                drive_lock.release()
        if cmd == "joint":
            return jsonify(robot.ctrl.request({"type": "arm_joint", "joint": str(body.get("joint")),
                                               "delta": float(body.get("delta", 0))}, "web"))
        if cmd in ARM_BUTTONS:
            a = dict(ARM_BUTTONS[cmd])
            if cmd == "drop" and body.get("platform"):
                a["platform"] = int(body["platform"])
            return jsonify(robot.ctrl.request(a, "web"))
        return jsonify(ok=False, reason="unknown manual command"), 400

    @app.post("/api/vials/forget")
    def forget_vials():
        """MANUAL only: drop remembered vials the front camera cannot see now (they keep growing more uncertain and
        end up blocking every drive). Vials in view still block."""
        return jsonify(robot.ctrl.request({"type": "forget_vials"}, "web"))

    @app.post("/api/joystick")
    def joystick():
        """x, y in [-1, 1] from the on-screen joystick. One short validated pulse per call; the page repeats the call
        while the stick is held, so letting go (or losing the connection) stops the robot within one pulse."""
        body = request.get_json(silent=True) or {}
        try:
            x, y = max(-1.0, min(1.0, float(body.get("x", 0)))), max(-1.0, min(1.0, float(body.get("y", 0))))
        except (TypeError, ValueError):
            return jsonify(ok=False, reason="x and y must be numbers"), 400
        mag = max(abs(x), abs(y))
        if mag < 0.2:
            return jsonify(robot.ctrl.request({"type": "stop"}, "web"))
        d = robot.cfg["drive"]
        if abs(y) >= abs(x):
            direction, base = ("forward" if y > 0 else "back"), d["speed"]
        else:
            direction, base = ("right" if x > 0 else "left"), d["turn_speed"]
        if not drive_lock.acquire(blocking=False):
            return jsonify(ok=True, reason="busy")
        try:
            return jsonify(robot.ctrl.request({"type": "drive", "direction": direction, "ms": int(d["pulse_ms"]),
                                               "speed": int(60 + (base - 60) * mag)}, "web"))
        finally:
            drive_lock.release()

    @app.post("/api/servo")
    def servo():
        body = request.get_json(silent=True) or {}
        try:
            angle = float(body.get("angle"))
        except (TypeError, ValueError):
            return jsonify(ok=False, reason="angle must be a number"), 400
        return jsonify(robot.ctrl.request({"type": "arm_joint", "joint": str(body.get("joint")), "angle": angle}, "web"))

    @app.post("/api/pose")
    def pose():
        p = (request.get_json(silent=True) or {}).get("pose")
        if p not in robot.cfg["arm"]["poses"]:
            return jsonify(ok=False, reason="unknown pose"), 400
        return jsonify(robot.ctrl.request({"type": "arm_pose", "pose": p}, "web"))

    @app.post("/api/click")
    def click():
        """Click-to-target: {"stage": "pick"|"place", "x": px, "y": px} in camera-frame pixels, or {"clear": "all"}."""
        body = request.get_json(silent=True) or {}
        if body.get("clear"):
            return jsonify(robot.targeting.clear(str(body["clear"])))
        try:
            x, y = float(body.get("x")), float(body.get("y"))
        except (TypeError, ValueError):
            return jsonify(ok=False, reason="x and y must be numbers"), 400
        robot.sync_start_pose()
        r = robot.targeting.select(str(body.get("stage")), x, y, robot.feed.obs, robot.feed.frame)
        robot.ctrl.say(r["reason"], "info" if r["ok"] else "warn")
        return jsonify(r)

    @app.post("/api/planner")
    def planner():
        text = str((request.get_json(silent=True) or {}).get("text", ""))[:300]
        if not text.strip():
            return jsonify(ok=False, reason="empty request"), 400
        return jsonify(robot.plan(text))

    @app.post("/api/home/set")
    def set_home():
        if robot.ctrl.mode != "manual":
            return jsonify(ok=False, reason="switch to manual to set the home position")
        robot.nav.set_home()
        robot.ctrl.say("Home position set here (map cleared)")
        return jsonify(ok=True, reason="home set")

    @app.get("/api/logs")
    def logs():
        n = max(1, min(500, int(request.args.get("n", 150))))
        return jsonify(robot.memory.recent_events(n))

    @app.get("/classic")
    def classic():
        return Response((STATIC / "classic.html").read_text(encoding="utf-8"), mimetype="text/html")

    @app.post("/api/command")
    def command():
        text = str((request.get_json(silent=True) or {}).get("text", ""))[:200]
        return jsonify(robot.handle_text(text, "web"))

    @app.post("/api/workbench")
    def workbench():
        body = request.get_json(silent=True) or {}
        wb = getattr(robot, "workbench", None)
        if "overlay" in body:
            robot.workbench_overlay_on = bool(body["overlay"])
        if "target_id" in body:
            tid = body["target_id"]
            if tid is None:
                robot.workbench_target = None
                robot.targeting.clear("place")
            else:
                # a node of the map is a real destination (D46), not only a marker drawn on the picture
                try:
                    tid = int(tid)
                except (TypeError, ValueError):
                    return jsonify(ok=False, reason="target_id must be a node number"), 400
                if robot.desk is None:                       # built-in simulator: only a marker on the picture
                    r = {"ok": True, "reason": f"marker on node {tid}", "node": tid}
                else:
                    robot.sync_start_pose()
                    r = robot.targeting.select_node(tid)
                    robot.ctrl.say(r["reason"], "info" if r["ok"] else "warn")
                if not r["ok"]:
                    return jsonify(r)
                robot.workbench_target = r["node"]
                return jsonify(ok=True, reason=r["reason"], node=r["node"], workbench=robot.state()["workbench"])
        if "camera" in body:
            cam_req = str(body["camera"])
            if cam_req not in ("front", "wrist"):
                return jsonify(ok=False, reason="camera must be front or wrist"), 400
            if hasattr(robot, "camera") and hasattr(robot.camera, "set_active"):
                robot.camera.set_active(cam_req)
        if body.get("anchors"):
            if wb is None:
                return jsonify(ok=False, reason="workbench map not loaded"), 400
            try:
                pairs = [(int(a[0]), (float(a[1]), float(a[2]))) for a in body["anchors"]]
            except (TypeError, ValueError, IndexError):
                return jsonify(ok=False, reason="anchors must be [[node_id, x, y], ...]"), 400
            ok = wb.fit_from_anchors(pairs)
            if not ok:
                return jsonify(ok=False, reason="need at least 4 valid anchor points"), 400
        elif body.get("lock"):
            if wb is None:
                return jsonify(ok=False, reason="workbench map not loaded"), 400
            raw = getattr(robot.feed, "frame", None)
            if raw is None:
                return jsonify(ok=False, reason="no camera frame yet"), 400
            wb.auto_lock(raw)
        return jsonify(ok=True, workbench=robot.state()["workbench"])

    @app.get("/api/workbench/map")
    def workbench_map():
        wb = getattr(robot, "workbench", None)
        data = getattr(wb, "data", None)
        if data is None:
            mp = ROOT / "data" / "workbench_map.json"
            if mp.exists():
                data = json.loads(mp.read_text(encoding="utf-8"))
        if not data:
            return jsonify(ok=False, reason="workbench map not loaded"), 404
        sz = data.get("image_size") or {}
        return jsonify(
            ok=True,
            width=sz.get("width", 1416),
            height=sz.get("height", 696),
            grid_pitch_cm=data.get("grid_pitch_cm", 10.0),
            cylinder=data.get("cylinder"),
            grid=data.get("grid"),
            nodes=data.get("nodes", []),
            valid_ids=data.get("valid_ids", []),
        )

    @app.get("/api/snapshot.jpg")
    def snapshot():
        jpg = robot.feed.jpeg()
        if jpg is None:
            return jsonify(ok=False, reason="no camera frame yet"), 404
        resp = Response(jpg, mimetype="image/jpeg")
        if request.args.get("download") == "1":
            resp.headers["Content-Disposition"] = 'attachment; filename="fef4sd-snapshot.jpg"'
        return resp

    @app.get("/api/events")
    def events():
        once = request.args.get("once") == "1"

        def stream():
            last_ts = 0.0
            try:
                while True:
                    snap = robot.state()
                    yield f"event: state\ndata: {json.dumps(snap, separators=(',', ':'))}\n\n"
                    ev = robot.memory.recent_events(120)
                    fresh = [e for e in reversed(ev) if float(e.get("ts", 0.0)) > last_ts]
                    if fresh:
                        last_ts = float(fresh[-1]["ts"])
                        yield f"event: logs\ndata: {json.dumps(fresh, separators=(',', ':'))}\n\n"
                    if once or not robot.feed.running:
                        break
                    running = bool((snap.get("mission") or {}).get("running"))
                    time.sleep(0.30 if running else 0.60)
            except GeneratorExit:
                return

        resp = Response(stream(), mimetype="text/event-stream")
        resp.headers["Cache-Control"] = "no-cache"
        resp.headers["X-Accel-Buffering"] = "no"
        return resp

    @app.get("/video.mjpg")
    def video():
        try:
            fps = max(1.0, min(30.0, float(request.args.get("fps", 15))))
        except (TypeError, ValueError):
            fps = 15.0
        delay = 1.0 / fps

        def gen():
            last = None
            try:
                while robot.feed.running:
                    jpg = robot.feed.jpeg()
                    if jpg is not None and jpg is not last:
                        last = jpg
                        yield b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n"
                    time.sleep(delay)
            except GeneratorExit:
                return

        return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")

    return app


class WebServer:
    def __init__(self, robot):
        from werkzeug.serving import make_server
        w = robot.cfg["web"]
        self.app = create_app(robot)
        self.server = make_server(w["host"], int(w["port"]), self.app, threaded=True)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True, name="web")

    def start(self):
        self.thread.start()

    def stop(self):
        self.server.shutdown()
