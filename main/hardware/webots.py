"""Webots backend (python run.py --webots): the 3D simulation stands in for the hardware, nothing else changes.

The robot controller in Webots (sim/webots/controllers/fef_robot) pretends to be the hardware:
  - the Arduino UNO on a TCP port. The normal ArduinoLink talks to it through pyserial's socket:// URL, with the
    same protocol, stop rules (obstacle, table edge, column contact, comms timeout) and events as robot.ino;
  - the PCA9685 on a second TCP port (WebotsPCA below);
  - the two ESP32-S3-CAM UVC cameras as MJPEG streams, opened by the normal CameraManager / cv2.VideoCapture.
So the real link, arm, camera, vision, mission and safety code all run as on the robot.

Start Webots with sim/webots/worlds/workbench.wbt first (tools/sim/run_webots.sh), then run.py --webots.
"""
import json
import math
import socket
import threading

ARDUINO_PORT, SERVO_PORT, CAMERA_PORT = 5760, 5761, 8765

# Front camera in the simulation (must match tools/sim/build_webots_robot.py FRONT_CAM_MM / FRONT_CAM_TILT_DEG)
# and the arm base axis (Fusion "robot": base joint at model x = 62 mm). Model mm: x forward, z up.
FRONT_CAM_MM = (99.0, 0.0, 132.0)
FRONT_CAM_TILT_DEG = 20.0
BASE_AXIS_X_MM = 62.0


def apply_config(cfg, host="127.0.0.1"):
    """Point the hardware settings at the simulation (in place)."""
    cfg["serial"]["port"] = f"socket://{host}:{ARDUINO_PORT}"
    cams = cfg.setdefault("cameras", {})
    front = dict(cams.get("front") or {}, source=f"http://{host}:{CAMERA_PORT}/front.mjpg")
    wrist = dict(cams.get("wrist") or {}, source=f"http://{host}:{CAMERA_PORT}/wrist.mjpg", enabled=True)
    cams["front"], cams["wrist"] = front, wrist
    cfg.setdefault("camera", {})["source"] = front["source"]
    # The vial embedder is a look-alike check against photos of the real vials. The rendered Webots vials are
    # found by the detector in every frame (0.87-0.95) but the embedder rejected 49 of 60 of them as "not a vial",
    # so the mission kept losing its bottle. The simulated world has no distractor objects for it to catch.
    cfg.setdefault("vision", {})["vial_embedder_enabled"] = False
    # with a vial in the carry pose the simulated robot turns ~7 % less per pulse (2026-12-22;
    # +-3 deg with an empty gripper). The real robot has its own value: config.json
    cfg["drive"]["turn_carry_gain"] = 0.93
    # simulated pictures, 189 sightings against true positions (2026-12-22): vials came out 2-2.5 cm too far at
    # 45-105 cm; 0.05 of the box height brings the median within about 1 cm
    cfg["safety"]["vial_keepout"]["box_bottom_frac"] = 0.05
    cfg["webots"] = {"host": host}
    return cfg


class WebotsPCA:
    """PCA9685 stand-in: forwards servo angles to the simulated arm."""

    def __init__(self, host="127.0.0.1", port=SERVO_PORT, timeout=2.0):
        self.simulated = False                   # behaves like the real driver (real-time arm motion)
        self.angles = {}
        self._lock = threading.Lock()
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._rf = self._sock.makefile("rb")

    def _ask(self, line):
        with self._lock:
            self._sock.sendall((line + "\n").encode())
            return self._rf.readline().decode().strip()

    def set_angle(self, channel, angle):
        self.angles[channel] = angle
        reply = self._ask(f"SRV {int(channel)} {float(angle):.2f}")
        if reply != "ok":
            raise RuntimeError(f"simulated PCA9685 refused channel {channel}: {reply}")

    def release(self, channel):
        self.angles.pop(channel, None)           # simulated servos always hold

    def pose(self):
        """True robot pose in the workbench frame: {x_cm, y_cm, heading_deg} (simulation only)."""
        try:
            return json.loads(self._ask("POSE?"))
        except Exception:
            return None

    def vials(self):
        """True (x, y) of every vial in the world, cm in the world frame; None if the simulation does not answer."""
        out = []
        try:
            for n in range(1, 40):
                v = json.loads(self._ask(f"VIAL? {n}"))
                if not v:                        # no vial with this number
                    break
                out.append((float(v["x_cm"]), float(v["y_cm"])))
        except Exception:
            return None                          # never half a list: a missing vial means a reset world
        return out or None

    def vial_safety(self):
        """Vial safety events from the simulation's monitor: [{t_s, event, vial, detail}] (simulation only)."""
        try:
            return json.loads(self._ask("SAFETY?")).get("events", [])
        except Exception:
            return None

    def close(self):
        try:
            self._sock.close()
        except OSError:
            pass


def front_camera_p2w(cfg):
    """Floor homography for the simulated front camera, computed from its exact pose (what calibrate_ik.py would
    measure on the robot). Robot frame cm: origin on the floor below the base axis, +y ahead, +x right."""
    from .ik import PixelToWorld
    c = cfg["cameras"]["front"]
    W, H = int(c["width"]), int(c["height"])
    fpx = (W / 2) / math.tan(math.radians(c.get("hfov_deg", 60.0)) / 2)
    cy = (FRONT_CAM_MM[0] - BASE_AXIS_X_MM) / 10.0
    cz = FRONT_CAM_MM[2] / 10.0
    t = math.radians(FRONT_CAM_TILT_DEG)
    fwd, up = (0.0, math.cos(t), -math.sin(t)), (0.0, math.sin(t), math.cos(t))
    world = [[-15, 30], [15, 30], [25, 80], [-25, 80], [0, 50], [-8, 20], [8, 20]]
    pixels = []
    for x, y in world:
        rel = (x, y - cy, -cz)
        f = sum(a * b for a, b in zip(rel, fwd))
        u = sum(a * b for a, b in zip(rel, up))
        pixels.append([W / 2 + fpx * x / f, H / 2 - fpx * u / f])
    return PixelToWorld.fit(pixels, world)
