"""FEF robot controller for Webots: the simulated robot looks like the real hardware to the Pi software.

  TCP 5760  virtual Arduino UNO: the same line protocol and stop rules as arduino/robot/robot.ino 2.1
            (DRV / STOP / ESTOP / CLEAR / LIM / MAP / TRIM / MOT / PRX / STATUS? / PING, JSON replies + events).
            The app connects with its normal ArduinoLink using the port "socket://127.0.0.1:5760".
  TCP 5761  virtual PCA9685: "SRV <channel> <angle>" (servo degrees, as the app writes them) -> "ok".
            "POSE?" -> true robot pose {x_cm, y_cm, heading_deg} in the workbench frame (simulation only).
            "VIAL? <n>" -> true vial position {x_cm, y_cm, z_cm above the desk, tilt_deg} (simulation only).
            "SAFETY?" -> vial safety events since the start or the last "SAFETY RESET" (simulation only, see below).
            "VIAL PUT <n> <x_cm> <y_cm> [desk|plate]" -> stand vial n upright there (simulation only, for tests).
            "ARM?" -> {joint degrees, forearm / upper arm slide mm (0 = fully extended), jaw targets mm, jaw centres in world cm}
                      (simulation only, for checks)
            "ROBOT PUT <x_cm> <y_cm> <heading_deg>" -> place the robot there on the desk (simulation only, for tests;
            the app's odometry does not follow).

Vial safety monitor: every vial is watched for being touched by anything but the gripper jaws (robot body, arm,
another vial), pushed while standing, tipped, or dropped. Each event is logged ("VIAL SAFETY ...") and kept for
"SAFETY?"; the sim tests fail on any. The real vials hold hazardous chemicals, so these are treated as accidents.
  HTTP 8765 cameras as MJPEG streams: /front.mjpg, /wrist.mjpg (and single frames /front.jpg, /wrist.jpg).

Ports: FEF_ARDUINO_PORT, FEF_SERVO_PORT, FEF_CAMERA_PORT. Servo degrees -> joint angles use config.json
arm.ik offsets/signs and the gripper_open/closed angles, so the simulated arm moves the way the app expects.
"""
import json
import math
import os
import socket
import socketserver
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
from controller import Supervisor

ROOT = Path(__file__).resolve().parents[4]
CFG = json.loads((ROOT / "config.json").read_text())
WB = json.loads((ROOT / "data" / "sim" / "workbench_geometry.json").read_text())

ARDUINO_PORT = int(os.environ.get("FEF_ARDUINO_PORT", 5760))
SERVO_PORT = int(os.environ.get("FEF_SERVO_PORT", 5761))
CAMERA_PORT = int(os.environ.get("FEF_CAMERA_PORT", 8765))
CAMERA_FPS = float(os.environ.get("FEF_CAMERA_FPS", 15))

FW_NAME = "robot 2.1 (webots)"
HARD_MIN_CM, MAX_LIMIT_CM, MAX_MOVE_MS, COMM_TIMEOUT_MS = 5.0, 60.0, 2000, 3000
RAMP_STEP_MS, RAMP_DELTA = 10, 30
PROX_RANGE_MM = 4.0                  # LJ12A3-4: 4 mm on steel
PROX = (("P1 FL", 0x01), ("P2 FR", 0x02), ("P3 RL", 0x04), ("P4 RR", 0x08))
PROX_COL = 0x10
FRONT_EDGE, REAR_EDGE = 0x03, 0x0C
WHEEL_R_CM = 3.25
WHEEL_ACCEL = 1.2                   # m/s^2: geared TT motors spin up gently (full torque at once tipped the chassis)
GEARBOX_DRAG_NM = 0.02             # a released TT gearmotor (1:48) still resists being back-driven
# PWM -> wheel speed: config drive.speed gives drive.forward_cm_per_s (measured on the real robot)
D = CFG["drive"]
RAD_S_PER_PWM = D["forward_cm_per_s"] / WHEEL_R_CM / D["speed"]
BATT_ADC = int(round(20.0 / CFG["battery"]["divider_ratio"] / 5.0 * 1023))     # 20 V PD bus

robot = Supervisor()
dt = int(robot.getBasicTimeStep())
me = robot.getSelf()

wheels = [robot.getDevice(n) for n in ("M1", "M2", "M3", "M4")]                 # FL RL RR FR
wheel_pos = [robot.getDevice(n + " sensor") for n in ("M1", "M2", "M3", "M4")]
for w, ps in zip(wheels, wheel_pos):
    w.setPosition(float("inf"))
    w.setVelocity(0)
    ps.enable(dt)
LEFT, RIGHT = (0, 1), (2, 3)
joint = {n: robot.getDevice(n) for n in ("base", "shoulder", "elbow", "wrist", "extend", "upper_extend")}
joint = {n: d for n, d in joint.items() if d is not None}   # short arm: base, shoulder, elbow only
joint_sensor = {n: robot.getDevice(n + " sensor") for n in joint}
for _s in joint_sensor.values():
    _s.enable(dt)
jaws = [robot.getDevice("jaw L"), robot.getDevice("jaw R")]
jaw_sensors = [robot.getDevice("jaw L sensor"), robot.getDevice("jaw R sensor")]
for _s in jaw_sensors:
    _s.enable(dt)
prox = {name: robot.getDevice(name) for name, _ in PROX}
sonar = robot.getDevice("HC-SR04")
for d in list(prox.values()) + [sonar]:
    d.enable(dt)
cams = {"front": robot.getDevice("cam front"), "wrist": robot.getDevice("cam wrist")}
cam_period = max(dt, int(1000 / CAMERA_FPS / dt) * dt)
for c in cams.values():
    c.enable(cam_period)


def log(*a):
    print("[fef_robot]", *a, flush=True)


# ------------------------------------------------------------------------------------------- servo mapping
IK = CFG["arm"]["ik"]
CH = {v: k for k, v in CFG["arm"]["channels"].items()}
G_OPEN, G_CLOSED = float(CFG["arm"]["gripper_open"]), float(CFG["arm"]["gripper_closed"])
JAW_TRAVEL = jaws[0].getMaxPosition()


def servo_to_joint(name, deg):
    """Servo degrees -> Webots joint radians (0 = the Fusion build pose: upper arm up, forearm level), or for the
    telescoping forearm's / upper arm's linear servo the slide position in m (0 = fully extended, D39/D40)."""
    if name in ("extend", "upper_extend"):
        e = IK[name]
        lmin, lmax = ((float(IK["forearm_min_cm"]), float(IK["forearm_cm"])) if name == "extend"
                      else (float(IK["upper_arm_min_cm"]), float(IK["upper_arm_cm"])))
        frac = (deg - e["servo_min"]) / (e["servo_max"] - e["servo_min"])
        return (lmin + max(0.0, min(1.0, frac)) * (lmax - lmin) - lmax) / 100.0
    m = IK[name]
    geo = (deg - m["offset"]) / m["sign"]            # ik.py geometric angle
    j = {"base": -geo, "shoulder": 90.0 - geo, "elbow": geo - 90.0, "wrist": -geo}[name]
    return math.radians(j)


def set_servo(ch, deg):
    name = CH.get(ch)
    if name is None:
        return False
    if name == "gripper":
        frac = (deg - G_OPEN) / (G_CLOSED - G_OPEN) if G_CLOSED != G_OPEN else 0.0
        pos = max(0.0, min(1.0, frac)) * JAW_TRAVEL
        for j in jaws:
            j.setPosition(pos)
    else:
        m = joint[name]
        a = servo_to_joint(name, deg)
        a = max(m.getMinPosition(), min(m.getMaxPosition(), a)) if m.getMinPosition() < m.getMaxPosition() else a
        m.setPosition(a)
    return True


# ------------------------------------------------------------------------------------------- column (P5)
def _col_geometry():
    """Radiator column axis (world m) and radius, from the Fusion workbench export."""
    p = {k: v["mm"] for k, v in WB["params"].items() if isinstance(v, dict) and "mm" in v}
    return p.get("col_y", 2820.0) / 1000.0, p.get("col_r", 200.0) / 1000.0


COL_Y, COL_R = _col_geometry()
P5_LOCAL = (0.102, 0.0, 0.040)       # P5 sensing face, robot frame (m)


def column_gap_mm():
    """Distance from the P5 face to the column surface. The column is the only metal in front of P5, so this is
    what the inductive sensor responds to (glass vials are invisible to it)."""
    R = me.getOrientation()
    p = me.getPosition()
    x = p[0] + R[0] * P5_LOCAL[0] + R[1] * P5_LOCAL[1] + R[2] * P5_LOCAL[2]
    y = p[1] + R[3] * P5_LOCAL[0] + R[4] * P5_LOCAL[1] + R[5] * P5_LOCAL[2]
    return (math.hypot(x - 0.0, y - COL_Y) - COL_R) * 1000.0


def true_pose():
    p = me.getPosition()
    R = me.getOrientation()
    yaw = math.atan2(R[3], R[0])                     # robot +x (forward) direction in the world
    heading = (90.0 - math.degrees(yaw)) % 360.0     # app convention: 0 = +y (toward the radiator), right turn +
    return {"x_cm": round(p[0] * 100, 2), "y_cm": round(p[1] * 100, 2), "heading_deg": round(heading, 2)}


# ------------------------------------------------------------------------------------------- virtual UNO
class Uno:
    def __init__(self):
        self.lock = threading.RLock()
        self.client = None                           # socket of the connected Pi
        self.estop = False
        self.limit = 10.0
        self.prox_en = 0
        self.prox_metal = 0
        self.dist_latest = -1.0
        self.dist_filtered = -1.0
        self.moving = False
        self.motor_test = None                       # (motor index, speed)
        self.tl = self.tr = 0                        # target PWM
        self.cl = self.cr = 0                        # current PWM (slewed)
        self.move_end = 0
        self.last_rx = 0
        self.last_ramp = 0
        self.now = 0                                 # simulation ms
        self.prox_mm = []                            # raw gaps (simulation only, for checks)
        self.wv = [0.0] * 4                          # wheel speed commands (rad/s)
        self.wpos = [None] * 4                       # wheel angles last tick (rad)

    # -- output
    def emit(self, obj):
        line = (json.dumps(obj, separators=(",", ":")) + "\n").encode()
        with self.lock:
            c = self.client
        if c is not None:
            try:
                c.sendall(line)
            except OSError:
                pass

    def ack(self, cmd, ok=True, err=None):
        self.emit({"ack": cmd, "ok": ok, **({"err": err} if err else {})})

    # -- firmware rules (robot.ino)
    def obstacle_ahead(self):
        if 0 <= self.dist_latest < HARD_MIN_CM:
            return True
        return 0 <= self.dist_filtered < max(self.limit, HARD_MIN_CM)

    def edge_bits(self):
        return ~self.prox_metal & self.prox_en & (FRONT_EDGE | REAR_EDGE) & 0x1F

    def prox_blocks(self, l, r):
        fwd = (l > 0 and r >= 0) or (r > 0 and l >= 0)
        back = (l < 0 and r <= 0) or (r < 0 and l <= 0)
        edge = self.edge_bits()
        if fwd:
            if edge & FRONT_EDGE:
                return 1
            if (self.prox_en & PROX_COL) and (self.prox_metal & PROX_COL):
                return 2
            return 0
        if back:
            return 1 if edge & REAR_EDGE else 0
        if l or r:
            return 1 if edge else 0
        return 0

    def stop_motors(self):
        self.tl = self.tr = self.cl = self.cr = 0
        self.moving = False
        self.motor_test = None

    def status(self):
        return {"type": "status", "fw": FW_NAME, "dist_cm": None if self.dist_filtered < 0 else round(self.dist_filtered, 1),
                "batt_adc": BATT_ADC, "estop": self.estop, "moving": self.moving, "left": self.cl, "right": self.cr,
                "limit_cm": round(self.limit, 1), "prox": self.prox_metal, "prox_en": self.prox_en, "up_ms": self.now,
                "sim_prox_mm": self.prox_mm}

    # -- commands (called from the socket thread)
    def command(self, line):
        with self.lock:
            self.last_rx = self.now
            parts = line.split()
            if not parts:
                return
            cmd, args = parts[0].upper(), parts[1:]
            try:
                if cmd == "PING":
                    self.ack("PING")
                elif cmd == "STATUS?":
                    self.emit(self.status())
                elif cmd == "DRV":
                    l, r, ms = (int(float(a)) for a in args[:3])
                    if self.estop:
                        return self.ack("DRV", False, "ESTOP")
                    l, r, ms = max(-255, min(255, l)), max(-255, min(255, r)), max(0, min(MAX_MOVE_MS, ms))
                    fwd = (l > 0 and r >= 0) or (r > 0 and l >= 0)
                    if fwd and self.obstacle_ahead():
                        return self.ack("DRV", False, "OBSTACLE")
                    pb = self.prox_blocks(l, r)
                    if pb:
                        log(f"DRV {l} {r} refused: {'EDGE' if pb == 1 else 'CONTACT'}, prox {self.prox_metal:05b} "
                            f"(bit0 FL .. bit4 COL), gaps mm {self.prox_mm}")
                        return self.ack("DRV", False, "EDGE" if pb == 1 else "CONTACT")
                    self.tl, self.tr, self.motor_test = l, r, None
                    self.moving = bool((l or r) and ms > 0)
                    if not self.moving:
                        self.stop_motors()
                    self.move_end = self.now + ms
                    self.last_ramp = self.now
                    self.ack("DRV")
                elif cmd == "STOP":
                    self.stop_motors()
                    self.ack("STOP")
                elif cmd == "ESTOP":
                    self.estop = True
                    self.stop_motors()
                    self.ack("ESTOP")
                elif cmd == "CLEAR":
                    self.estop = False
                    self.ack("CLEAR")
                elif cmd == "LIM":
                    self.limit = max(HARD_MIN_CM, min(MAX_LIMIT_CM, float(args[0])))
                    self.ack("LIM")
                elif cmd == "PRX":
                    m = int(args[0])
                    if not 0 <= m <= 31:
                        return self.ack("PRX", False, "BAD_ARGS")
                    self.prox_en = m
                    self.ack("PRX")
                elif cmd in ("MAP", "TRIM"):
                    self.ack(cmd)                    # simulated motors are wired and matched correctly
                elif cmd == "MOT":
                    n, sp, ms = int(args[0]), int(args[1]), int(args[2])
                    if not 1 <= n <= 4 or self.estop:
                        return self.ack("MOT", False, "BAD_ARGS" if not self.estop else "ESTOP")
                    self.motor_test = (n - 1, max(-255, min(255, sp)))
                    self.moving, self.move_end = True, self.now + max(0, min(MAX_MOVE_MS, ms))
                    self.ack("MOT")
                else:
                    self.ack(cmd, False, "UNKNOWN")
            except (ValueError, IndexError):
                self.ack(cmd, False, "BAD_ARGS")

    # -- one control-loop tick (main thread)
    def tick(self, now):
        with self.lock:
            self.now = now
            d = sonar.getValue()                     # cm (lookup table), 400 = no echo
            self.dist_latest = -1.0 if d >= 399.0 else d
            if self.dist_latest < 0:
                self.dist_filtered = -1.0
            else:
                self.dist_filtered = self.dist_latest if self.dist_filtered < 0 else 0.6 * self.dist_filtered + 0.4 * self.dist_latest
            metal = 0
            self.prox_mm = [round(prox[n].getValue(), 2) for n, _ in PROX] + [round(column_gap_mm(), 1)]
            for name, bit in PROX:
                if prox[name].getValue() <= PROX_RANGE_MM:
                    metal |= bit
            if column_gap_mm() <= PROX_RANGE_MM:
                metal |= PROX_COL
            self.prox_metal = metal

            if self.moving:
                fwd = self.motor_test is None and ((self.tl > 0 and self.tr >= 0) or (self.tr > 0 and self.tl >= 0))
                pb = 0 if self.motor_test else self.prox_blocks(self.tl, self.tr)
                if pb:
                    log(f"move {self.tl} {self.tr} stopped: {'CONTACT' if pb == 2 else 'EDGE'}, prox {self.prox_metal:05b}, "
                        f"gaps mm {self.prox_mm}")
                    self.stop_motors()
                    self.emit({"event": "CONTACT" if pb == 2 else "EDGE", "prox": self.prox_metal})
                elif fwd and self.obstacle_ahead():
                    self.stop_motors()
                    self.emit({"event": "OBSTACLE", "dist_cm": round(self.dist_filtered, 1)})
                elif now >= self.move_end:
                    self.stop_motors()
                    self.emit({"event": "MOVE_DONE", "reason": "time"})
                elif now - self.last_rx > COMM_TIMEOUT_MS:
                    self.stop_motors()
                    self.emit({"event": "MOVE_DONE", "reason": "comm_timeout"})
            if self.moving and self.motor_test is None and now - self.last_ramp >= RAMP_STEP_MS:
                self.last_ramp = now
                step = lambda c, t: c + max(-RAMP_DELTA, min(RAMP_DELTA, t - c))   # noqa: E731
                self.cl, self.cr = step(self.cl, self.tl), step(self.cr, self.tr)
            if self.motor_test:
                speeds = [0, 0, 0, 0]
                speeds[self.motor_test[0]] = self.motor_test[1]
            else:
                speeds = [self.cl, self.cl, self.cr, self.cr]
            dw = WHEEL_ACCEL * dt / 1000.0 / (WHEEL_R_CM / 100.0)          # max wheel speed change this tick
            pos = [ps.getValue() for ps in wheel_pos]
            spin = [(a - b) / (dt / 1000.0) if b is not None else 0.0 for a, b in zip(pos, self.wpos)]
            self.wpos = pos
            for i, (w, s) in enumerate(zip(wheels, speeds)):
                if not s:
                    self.wv[i] = spin[i]           # released: the next ramp starts from how fast it really turns
                # PWM 0 = RELEASE in robot.ino: the gearmotor coasts against its gearbox drag (no hard brake)
                w.setAvailableTorque(w.getMaxTorque() if s else GEARBOX_DRAG_NM)
                v = max(-w.getMaxVelocity(), min(w.getMaxVelocity(), s * RAD_S_PER_PWM))
                if s:
                    v = max(self.wv[i] - dw, min(self.wv[i] + dw, v))
                    self.wv[i] = v
                w.setVelocity(v)


uno = Uno()
truth_lock = threading.Lock()
vial_truth = {}                                      # "n" -> {x_cm, y_cm, z_cm, tilt_deg} (simulation only, for checks)
vial_nodes = {str(n): robot.getFromDef(f"VIAL_{n}") for n in range(1, 13)}
vial_nodes = {k: v for k, v in vial_nodes.items() if v is not None}


# --- vial safety monitor -------------------------------------------------------------------------------------
VIAL_R, VIAL_H = 0.014, 0.072
def _jaw_half():
    """Jaw pad half extents (m) in the jaw's own frame (= the model frame in the Fusion build pose), from the robot
    export, so a new jaw shape is never mistaken for 'the robot touched the vial'."""
    g = json.loads((ROOT / "data" / "sim" / "robot_geometry.json").read_text())
    b = [b for b in g["bodies"] if b["body"] == "Jaw L"][0]
    return tuple((hi - lo) / 2000.0 for lo, hi in zip(b["min"], b["max"]))


JAW_HALF = _jaw_half()                       # D39 jaws: 12 x 6 x 52 mm
JAW_MARGIN = 0.003
PUSH_LIMIT_M = 0.003                         # a standing vial may not slide more than 3 mm unless the jaws hold it
JAW_SHOVE_LIMIT_M = 0.010                    # ... or 10 mm while the jaws close on it (centring)
TIP_LIMIT_DEG = 10.0
DROP_SPEED = 0.6                             # m/s downward = fell more than ~2 cm (placing releases from 0.5 cm)
SURFACES_Z = (0.7505, 0.805)                 # desk top and plate top (world z of a standing vial's base)
SAFETY_PERIOD_MS = 32
jaw_nodes = [me.getFromProtoDef(n) for n in ("JAW_L", "JAW_R")]
jaw_nodes = [n for n in jaw_nodes if n is not None]
safety_events = []                           # dicts, newest last
_vstate = {}                                 # vial -> {"rest": (x, y, z) or None, "flags": set()}
for _n in vial_nodes.values():
    _n.enableContactPointsTracking(SAFETY_PERIOD_MS, False)


def _local(pt, node):
    p, R = node.getPosition(), node.getOrientation()
    d = (pt[0] - p[0], pt[1] - p[1], pt[2] - p[2])
    return (R[0] * d[0] + R[3] * d[1] + R[6] * d[2], R[1] * d[0] + R[4] * d[1] + R[7] * d[2],
            R[2] * d[0] + R[5] * d[1] + R[8] * d[2])


def _on_jaw(pt):
    for j in jaw_nodes:
        lx, ly, lz = _local(pt, j)
        if abs(lx) <= JAW_HALF[0] + JAW_MARGIN and abs(ly) <= JAW_HALF[1] + JAW_MARGIN and abs(lz) <= JAW_HALF[2] + JAW_MARGIN:
            return True
    return False


def _toucher(pt, me_key):
    for k, node in vial_nodes.items():
        if k != me_key:
            lx, ly, lz = _local(pt, node)
            if math.hypot(lx, ly) <= VIAL_R + 0.002 and -0.002 <= lz <= VIAL_H + 0.002:
                return f"vial {k}"
    return "robot" if math.dist(pt, me.getPosition()) < 0.6 else "something"


def _event(kind, vial, detail):
    st = _vstate[vial]
    if kind in st["flags"]:                  # one event of each kind per vial until it is set down again
        return
    st["flags"].add(kind)
    e = {"t_s": round(t_ms / 1000, 2), "event": kind, "vial": int(vial), "detail": detail}
    with truth_lock:
        safety_events.append(e)
    log(f"VIAL SAFETY {kind}: vial {vial} {detail}")


_contact_log = open(os.environ["FEF_CONTACT_LOG"], "a") if os.environ.get("FEF_CONTACT_LOG") else None


def _log_contacts(k, node):
    """Debug (FEF_CONTACT_LOG=file): the contacts of a vial that is off its surface, in the jaws' and its own frame (mm)."""
    mm = lambda v: [round(1000 * q, 2) for q in v]           # noqa: E731
    cps = node.getContactPoints(False)
    _contact_log.write(json.dumps({"t": t_ms, "vial": k, "robot": mm(me.getPosition()), "jaws_at": [round(sn.getValue() * 1000, 2) for sn in jaw_sensors],
                                   "vial_in_jawL": mm(_local(node.getPosition(), jaw_nodes[0])), "vel": [round(v, 3) for v in node.getVelocity()],
                                   "contacts": [{"z": round(1000 * _local(c.getPoint(), node)[2], 2), "L": mm(_local(c.getPoint(), jaw_nodes[0])),
                                                 "R": mm(_local(c.getPoint(), jaw_nodes[1])), "jaw": _on_jaw(c.getPoint())} for c in cps]}) + "\n")
    _contact_log.flush()


def check_vial_safety():
    for k, node in vial_nodes.items():
        st = _vstate.setdefault(k, {"rest": None, "flags": set()})
        if st.get("skip"):
            st["skip"] -= 1
            continue
        p, R = node.getPosition(), node.getOrientation()
        if _contact_log is not None and min(abs(p[2] - z) for z in SURFACES_Z) > 0.004:
            _log_contacts(k, node)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[8]))))
        vel = node.getVelocity()
        speed = math.sqrt(sum(v * v for v in vel[:3]))
        gripped = False
        for cp in node.getContactPoints(False):
            pt = cp.getPoint()
            lz = _local(pt, node)[2]
            if lz < 0.002 or min(abs(pt[2] - z) for z in SURFACES_Z) < 0.0015:
                continue                                                 # its base, or resting on the desk/plate
            if _on_jaw(pt):
                gripped = True
                continue
            _event("TOUCHED", k, f"by {_toucher(pt, k)} at {lz * 1000:.0f} mm up the vial, "
                                 f"point ({pt[0] * 100:.1f}, {pt[1] * 100:.1f}) cm")
        if tilt > TIP_LIMIT_DEG:
            _event("TIPPED", k, f"tilted {tilt:.0f} deg at ({p[0] * 100:.1f}, {p[1] * 100:.1f}) cm")
        if vel[2] < -DROP_SPEED:
            _event("DROPPED", k, f"falling at {-vel[2]:.2f} m/s from {(p[2] - 0.75) * 100:.1f} cm")
        if p[2] < 0.70:
            _event("FELL OFF", k, f"below the desk top at ({p[0] * 100:.1f}, {p[1] * 100:.1f}) cm")
        on_surface = min(abs(p[2] - z) for z in SURFACES_Z) < 0.002
        if st["rest"] is None:
            if on_surface and speed < 0.003 and tilt < 3.0 and not gripped:
                st["rest"] = (p[0], p[1], p[2])                          # standing still: new reference
                st["flags"].clear()
        else:
            if abs(p[2] - st["rest"][2]) > 0.004:                         # lifted (or fell): wait until it stands again
                st["rest"] = None
                continue
            slid = math.hypot(p[0] - st["rest"][0], p[1] - st["rest"][1])
            if slid > (JAW_SHOVE_LIMIT_M if gripped else PUSH_LIMIT_M):
                _event("PUSHED", k, f"slid {slid * 1000:.0f} mm along the {'plate' if p[2] > 0.78 else 'desk'}"
                                    f"{' by the closing jaws' if gripped else ''}")


def update_vial_truth():
    out = {}
    for k, node in vial_nodes.items():
        p, R = node.getPosition(), node.getOrientation()
        out[k] = {"x_cm": round(p[0] * 100, 2), "y_cm": round(p[1] * 100, 2), "z_cm": round((p[2] - 0.75) * 100, 2),
                  "tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, R[8])))), 1)}
    with truth_lock:
        vial_truth.update(out)
servo_lock = threading.Lock()
servo_queue = []
vial_puts = []                                       # (vial, x, y, z) requested by "VIAL PUT", applied in the main loop
robot_puts = []                                      # (x, y, heading_deg) requested by "ROBOT PUT"
arm_truth = {}                                       # "ARM?": joint angles (deg), jaw slides (mm), jaw centres (world cm)
frames = {}                                          # camera name -> latest JPEG bytes
frames_cond = threading.Condition()


class UnoHandler(socketserver.StreamRequestHandler):
    def handle(self):
        with uno.lock:
            uno.client = self.request
            uno.stop_motors()
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        log("Pi connected to the virtual UNO", self.client_address)
        try:
            uno.emit({"event": "BOOT", "fw": FW_NAME})
            for raw in self.rfile:
                uno.command(raw.decode("utf-8", "replace").strip())
        except (ConnectionResetError, BrokenPipeError):
            pass                                     # the other end hung up: same as a USB unplug
        finally:
            with uno.lock:
                if uno.client is self.request:
                    uno.client = None
                    uno.stop_motors()
            log("Pi disconnected from the virtual UNO")


class ServoHandler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            self._serve()
        except (ConnectionResetError, BrokenPipeError):
            pass                                     # the app went away mid-reply

    def _serve(self):
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        for raw in self.rfile:
            p = raw.decode("utf-8", "replace").split()
            if not p:
                continue
            if p[0].upper() == "SRV" and len(p) == 3:
                try:
                    with servo_lock:
                        servo_queue.append((int(p[1]), float(p[2])))
                    self.wfile.write(b"ok\n")
                except ValueError:
                    self.wfile.write(b"err BAD_ARGS\n")
            elif p[0].upper() == "POSE?":
                self.wfile.write((json.dumps(true_pose()) + "\n").encode())
            elif p[0].upper() == "SAFETY?":
                with truth_lock:
                    ev = list(safety_events)
                self.wfile.write((json.dumps({"events": ev, "monitored": len(vial_nodes)}) + "\n").encode())
            elif p[0].upper() == "SAFETY" and len(p) == 2 and p[1].upper() == "RESET":
                with truth_lock:
                    safety_events.clear()
                self.wfile.write(b"ok\n")
            elif p[0].upper() == "VIAL" and len(p) >= 5 and p[1].upper() == "PUT" and p[2] in vial_nodes:
                try:
                    z = SURFACES_Z[1] if len(p) > 5 and p[5].lower() == "plate" else SURFACES_Z[0]
                    with servo_lock:
                        vial_puts.append((p[2], float(p[3]) / 100, float(p[4]) / 100, z))
                    self.wfile.write(b"ok\n")
                except ValueError:
                    self.wfile.write(b"err BAD_ARGS\n")
            elif p[0].upper() == "ROBOT" and len(p) == 5 and p[1].upper() == "PUT":
                try:
                    with servo_lock:
                        robot_puts.append((float(p[2]) / 100, float(p[3]) / 100, float(p[4])))
                    self.wfile.write(b"ok\n")
                except ValueError:
                    self.wfile.write(b"err BAD_ARGS\n")
            elif p[0].upper() == "ARM?":
                with truth_lock:
                    a = dict(arm_truth)
                self.wfile.write((json.dumps(a) + "\n").encode())
            elif p[0].upper() == "VIAL?" and len(p) == 2:
                with truth_lock:
                    v = vial_truth.get(p[1])
                self.wfile.write((json.dumps(v) + "\n").encode())
            else:
                self.wfile.write(b"err UNKNOWN\n")


class CameraHandler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        name, _, kind = self.path.strip("/").partition(".")
        if name not in cams or kind not in ("jpg", "mjpg"):
            self.send_error(404)
            return
        if kind == "jpg":
            with frames_cond:
                frames_cond.wait_for(lambda: name in frames, timeout=5)
                jpg = frames.get(name)
            if jpg is None:
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        last = None
        try:
            while True:
                with frames_cond:
                    frames_cond.wait_for(lambda: frames.get(name) is not last, timeout=5)
                    jpg = frames.get(name)
                if jpg is None or jpg is last:
                    continue
                last = jpg
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass


class _TCP(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def serve(server):
    threading.Thread(target=server.serve_forever, daemon=True).start()


ThreadingHTTPServer.allow_reuse_address = True
ThreadingHTTPServer.daemon_threads = True
try:
    serve(_TCP(("127.0.0.1", ARDUINO_PORT), UnoHandler))
    serve(_TCP(("127.0.0.1", SERVO_PORT), ServoHandler))
    serve(ThreadingHTTPServer(("127.0.0.1", CAMERA_PORT), CameraHandler))
except OSError as exc:
    log(f"cannot open the bridge ports ({exc}) - is another simulation running?")
    sys.exit(1)
log(f"ready: UNO socket://127.0.0.1:{ARDUINO_PORT}, servos tcp {SERVO_PORT}, "
    f"cameras http://127.0.0.1:{CAMERA_PORT}/front.mjpg /wrist.mjpg")

# hold the arm in a start pose until the app takes over: FEF_ARM_POSE = a config pose name or "b,s,e,g" servo
# degrees (default: the config home pose)
_start = os.environ.get("FEF_ARM_POSE", "home")
_start = CFG["arm"]["poses"][_start] if _start in CFG["arm"]["poses"] else [float(v) for v in _start.split(",")]
for ch_name, deg in zip(("base", "shoulder", "elbow", "gripper", "wrist", "extend", "upper_extend"), _start):
    set_servo(CFG["arm"]["channels"][ch_name], deg)

t_ms = 0
next_cam = 0
while robot.step(dt) != -1:
    t_ms += dt
    with servo_lock:
        q, servo_queue[:] = list(servo_queue), []
        puts, vial_puts[:] = list(vial_puts), []
        rputs, robot_puts[:] = list(robot_puts), []
    for x, y, hd in rputs:
        z = me.getPosition()[2]
        me.getField("translation").setSFVec3f([x, y, z])
        me.getField("rotation").setSFRotation([0, 0, 1, math.radians(90.0 - hd)])   # app heading 0 = +y
        me.resetPhysics()
    for ch, deg in q:
        set_servo(ch, deg)
    for k, x, y, z in puts:
        node = vial_nodes[k]
        node.getField("translation").setSFVec3f([x, y, z])
        node.getField("rotation").setSFRotation([0, 0, 1, 0])
        node.resetPhysics()
        _vstate[k] = {"rest": None, "flags": set(), "skip": 4}        # positions update on the next steps
    uno.tick(t_ms)
    if t_ms % SAFETY_PERIOD_MS == 0:
        check_vial_safety()
    if t_ms % 96 == 0:
        update_vial_truth()
        a = {n: round(math.degrees(sn.getValue()), 2) for n, sn in joint_sensor.items()
             if n not in ("extend", "upper_extend")}
        for n in ("extend", "upper_extend"):
            if n in joint_sensor:
                a[n + "_mm"] = round(joint_sensor[n].getValue() * 1000, 1)
        a["jaws_mm"] = [round(j.getTargetPosition() * 1000, 1) for j in jaws]
        a["jaws_at_mm"] = [round(sn.getValue() * 1000, 1) for sn in jaw_sensors]   # measured slide (0 = open)
        a["jaw_world_cm"] = [[round(v * 100, 2) for v in n.getPosition()] for n in jaw_nodes]
        with truth_lock:
            arm_truth.clear()
            arm_truth.update(a)
    if t_ms >= next_cam:
        next_cam = t_ms + cam_period
        new = {}
        for name, c in cams.items():
            raw = c.getImage()
            if raw:
                img = np.frombuffer(raw, np.uint8).reshape(c.getHeight(), c.getWidth(), 4)[:, :, :3]
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if ok:
                    new[name] = jpg.tobytes()
        if new:
            with frames_cond:
                frames.update(new)
                frames_cond.notify_all()
