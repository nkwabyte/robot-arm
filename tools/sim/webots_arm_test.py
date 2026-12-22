#!/usr/bin/env python3
"""Pick a vial off the desk and place it on the raised plate's front edge, in the live Webots simulation, with the
app's own ArduinoLink, ArmIK and ArmController (the same calls RobotController.do_pick / do_place make).

Driving is closed-loop on the true pose from the simulation (navigation is not under test here); the arm targets
come from the true vial position (vision is not under test either). Checks: the vial lifts with the robot, stays
upright while carried, and ends standing on the plate. Run with the simulation up (tools/sim/run_webots.sh):
    .venv/bin/python tools/sim/webots_arm_test.py [vial number, default 4]
"""
import copy
import json
import math
import socket
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from main.core.settings import load_config, prox_mask  # noqa: E402
from main.hardware import webots as wb  # noqa: E402
from main.hardware.arm import ArmController  # noqa: E402
from main.hardware.ik import ArmIK  # noqa: E402
from main.hardware.serial_link import ArduinoLink  # noqa: E402

VIAL = next((a for a in sys.argv[1:] if a.isdigit()), "4")
PLATE_EDGE_Y = 200.7          # cm from the desk front edge (Fusion "Workbench": vial plate y min)
PLATE_TOP = 5.5               # cm above the desk
ROBOT_FRONT = 10.7            # cm ahead of the chassis centre (bumper / outriggers)
BASE_AXIS = 6.2               # cm ahead of the chassis centre
DEBUG = "-v" in sys.argv
PLACE_IN = 6.5               # cm: nominal place point in from the plate front edge (sets the side offset only)
LANE_X = 65.0                 # cm: drive lane right of the vial grid

cfg = wb.apply_config(copy.deepcopy(load_config(None, {})))
d = cfg["drive"]
pca = wb.WebotsPCA()
link = ArduinoLink(cfg["serial"]["port"], cfg["serial"]["baud"], cfg["serial"]["timeout_s"])
link.set_proximity(prox_mask(cfg))
link.set_limit(5.0)
arm = ArmController(cfg, pca)
ik = ArmIK(cfg)
sock = socket.create_connection(("127.0.0.1", wb.SERVO_PORT))
rf = sock.makefile("rb")
ok_all = True


def q(line):
    sock.sendall((line + "\n").encode())
    return json.loads(rf.readline())


def pose():
    return q("POSE?")


def vial():
    return q(f"VIAL? {VIAL}")


def check(name, ok, detail):
    global ok_all
    ok_all &= bool(ok)
    print(f"{'OK  ' if ok else 'FAIL'} {name}: {detail}", flush=True)


def ang(a):
    return (a + 180) % 360 - 180


def face(heading):
    for _ in range(30):
        err = ang(heading - pose()["heading_deg"])
        if abs(err) < 1.0:
            return
        s = d["turn_speed"] if err > 0 else -d["turn_speed"]
        link.drive(s, -s, int(max(60, min(800, abs(err) / d["turn_deg_per_s"] * 1000))))
        time.sleep(0.25)


def go_to(x, y, tol=2.0):
    """Turn toward (x, y) cm and drive there (true pose feedback), within tol cm."""
    for _ in range(12):
        p = pose()
        dx, dy = x - p["x_cm"], y - p["y_cm"]
        dist = math.hypot(dx, dy)
        if dist < tol:
            return True
        face(math.degrees(math.atan2(dx, dy)) % 360)
        r = link.drive(d["speed"], d["speed"], int(max(80, min(2000, dist / d["forward_cm_per_s"] * 1000))))
        if DEBUG:
            print(f"   go_to({x:.1f},{y:.1f}): at {p}, dist {dist:.1f} -> {r}")
        time.sleep(0.25)
        if r != "time":
            print("   drive ended:", r)
            return False
    return False


def advance(heading, along):
    """Face `heading` and drive straight until the robot's position along that direction reaches `along` cm
    (as the mission's final approach does: straight in, short pulses)."""
    face(heading)
    h = math.radians(heading)
    for _ in range(20):
        p = pose()
        left = along - (p["x_cm"] * math.sin(h) + p["y_cm"] * math.cos(h))
        if abs(left) < 0.4:
            return True
        s = d["speed"] if left > 0 else -d["speed"]
        r = link.drive(s, s, int(max(60, min(2000, abs(left) / d["forward_cm_per_s"] * 1000))))
        if DEBUG:
            print(f"   advance: {left:+.1f} cm to go -> {r}")
        time.sleep(0.25)
        if r != "time":
            print("   drive ended:", r)
            return False
    return False


def target_in_robot_frame(px, py):
    """World point (cm) -> IK frame (x right, y forward, origin below the base axis)."""
    p = pose()
    h = math.radians(p["heading_deg"])
    fx, fy = math.sin(h), math.cos(h)                    # forward unit vector (heading 0 = +y)
    rx, ry = fy, -fx                                     # right
    bx, by = p["x_cm"] + fx * BASE_AXIS, p["y_cm"] + fy * BASE_AXIS
    return (px - bx) * rx + (py - by) * ry, (px - bx) * fx + (py - by) * fy


arm.start()
v0 = vial()
print(f"vial {VIAL} at ({v0['x_cm']:.1f}, {v0['y_cm']:.1f}) cm, robot {pose()}")

# --- approach: stand in front of the vial, base axis 13.4 cm short of it (where the jaws hang vertically)
reach_y = ik.k["shoulder_fwd_cm"] + math.sqrt(ik.k["upper_arm_cm"] ** 2 - (ik.k["grasp_z_cm"] - ik.k["base_height_cm"]
                                                                           + ik.k["forearm_cm"]) ** 2)
stand_y = v0["y_cm"] - reach_y - BASE_AXIS
go_to(v0["x_cm"], stand_y - 15)
advance(0.0, stand_y)
tx, ty = target_in_robot_frame(v0["x_cm"], v0["y_cm"])
check("approach", abs(tx) < 5 and abs(ty - reach_y) < 2.5,
      f"vial at ({tx:+.1f}, {ty:.1f}) cm in the arm frame (ideal 0, {reach_y:.1f}; the base yaw takes up the side offset)")

# --- pick (as RobotController.do_pick with a target point)
z, dz = ik.k["grasp_z_cm"], ik.k["approach_dz_cm"]
hover = ik.inverse(tx, ty, z + dz, arm.gripper_open)
reach = ik.inverse(tx, ty, z, arm.gripper_open)
print(f"   pick hover {hover}, reach {reach}")
arm.move_to(hover)
arm.move_to(reach)
time.sleep(0.3)
arm.close_gripper()
time.sleep(0.6)
arm.move_to(dict(hover, gripper=arm.gripper_closed))
arm.pose("carry")
time.sleep(0.8)
v1 = vial()
check("pick: vial lifted", v1["z_cm"] > 5.0, f"vial base {v1['z_cm']:.1f} cm above the desk, tilt {v1['tilt_deg']:.0f} deg")

# --- carry round the vial grid to the plate edge
p = pose()
advance(0.0, p["y_cm"] - 8.0)                          # back off the desk vials first
go_to(LANE_X, p["y_cm"] - 8.0)
stand = PLATE_EDGE_Y - ROBOT_FRONT - 1.0
go_to(LANE_X, stand - 12.0)
advance(0.0, stand)
v2 = vial()
check("carry: vial still held", v2["z_cm"] > 5.0 and v2["tilt_deg"] < 25,
      f"vial base {v2['z_cm']:.1f} cm, tilt {v2['tilt_deg']:.0f} deg after driving to ({pose()['x_cm']:.1f}, {pose()['y_cm']:.1f})")

# --- place (as RobotController.do_place with a target point): PLACE_IN cm in from the plate edge
# Since D44 the wristless arm sets a vial down only at its upright reach (forearm hanging straight down), after
# turning the base at carry height, then one straight move down: every upright pose has elbow = shoulder - 20, so
# the move stays upright. This test still used the old IK hover at a fixed 5 cm in, entered straight from the
# sideways carry pose, and tipped the vial ~10 deg while releasing it (2026-12-21).
_, ry_plate = target_in_robot_frame(LANE_X, PLATE_EDGE_Y)
zp = ik.k["grasp_z_cm"] + ik.k.get("place_z_cm", 0.0) + 0.5
px, _ = target_in_robot_frame(LANE_X, PLATE_EDGE_Y + PLACE_IN)
py = math.sqrt(max(0.0, ik.vertical_reach(zp) ** 2 - px * px))
reach = ik.inverse(px, py, zp, arm.gripper_closed)
carry = dict(zip(("base", "shoulder", "elbow", "gripper"), cfg["arm"]["poses"]["carry"]))
hover = dict(reach, shoulder=carry["shoulder"], elbow=carry["elbow"])
print(f"   plate edge {ry_plate:.1f} cm ahead of the base axis; place hover {hover}, reach {reach}")
arm.move_to(hover)
arm.move_to(reach)
time.sleep(0.3)
arm.open_gripper()
time.sleep(0.5)
arm.move_to(dict(hover, gripper=arm.gripper_open))
arm.close_gripper()
arm.pose("home")
time.sleep(1.0)
v3 = vial()
on_plate = abs(v3["z_cm"] - PLATE_TOP) < 0.6 and v3["y_cm"] > PLATE_EDGE_Y + 2.5
check("place: vial standing on the plate", on_plate and v3["tilt_deg"] < 5,
      f"vial at ({v3['x_cm']:.1f}, {v3['y_cm']:.1f}) cm, base {v3['z_cm']:.1f} cm (plate top {PLATE_TOP}), "
      f"{v3['y_cm'] - PLATE_EDGE_Y:.1f} cm in from the edge, tilt {v3['tilt_deg']:.1f} deg")
ev = pca.vial_safety()
check("vial safety", ev == [], "no vial touched, pushed, tipped or dropped" if ev == [] else
      "; ".join(f"{e['event']} vial {e['vial']} at {e['t_s']} s: {e['detail']}" for e in (ev or [{"event": "NO ANSWER", "vial": 0, "t_s": 0, "detail": ""}])))
link.close()
pca.close()
print("webots_arm_test:", "ALL OK" if ok_all else "PROBLEMS")
sys.exit(0 if ok_all else 1)
