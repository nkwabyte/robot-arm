#!/usr/bin/env python3
"""Vial safety stress test in the live Webots simulation: where can the robot knock a vial over?

  drive  - the robot drives at a standing vial (straight ahead and off to the side) with the app's ArduinoLink and
           the same sonar stop limit the mission uses on its approach. Pass = it stops without touching the vial.
  grasp  - the arm picks a vial that stands off from where the app believes it is (IK target error, in the arm
           frame), lifts it and sets it back down. Maps the error window in which grasping is safe.

Every trial reads the simulation's vial safety monitor (touched / pushed / tipped / dropped). The robot does not
move during the grasp trials; the vial is stood up at the trial position with "VIAL PUT".
Run with the simulation up (tools/sim/run_webots.sh):  .venv/bin/python tools/sim/webots_vial_safety_test.py [drive|grasp]
"""
import copy
import json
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

BASE_AXIS = 6.2                       # cm ahead of the chassis centre
ROBOT_FRONT = 10.7                    # cm: bumper / outriggers
VIAL = "1"                            # the vial used for the trials (moved to the test spot)
which = set(sys.argv[1:]) or {"drive", "grasp"}
GRASP_LATERAL = (0.0, 0.2, 0.4, 0.6, 0.8)          # cm: vial sideways of the IK target
GRASP_RANGE = (-1.4, -1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0)  # cm: vial farther (+) / nearer (-) than the IK target

cfg = wb.apply_config(copy.deepcopy(load_config(None, {})))
d = cfg["drive"]
pca = wb.WebotsPCA()
link = ArduinoLink(cfg["serial"]["port"], cfg["serial"]["baud"], cfg["serial"]["timeout_s"])
link.set_proximity(prox_mask(cfg))
arm = ArmController(cfg, pca)
ik = ArmIK(cfg)
sock = socket.create_connection(("127.0.0.1", wb.SERVO_PORT))
rf = sock.makefile("rb")


def q(line):
    sock.sendall((line + "\n").encode())
    r = rf.readline().decode().strip()
    return json.loads(r) if r[:1] in "{[n" else r


def put(x, y):
    assert q(f"VIAL PUT {VIAL} {x:.2f} {y:.2f}") == "ok"
    time.sleep(0.6)
    q("SAFETY RESET")


def events():
    return q("SAFETY?")["events"]


def fmt(ev):
    return "; ".join(f"{e['event']} vial {e['vial']}: {e['detail']}" for e in ev)


arm.start()
results = {"drive": [], "grasp": []}
p0 = q("POSE?")
cx, cy = p0["x_cm"], p0["y_cm"]                    # robot facing +y (heading 0) at the start pose

if "drive" in which:
    print("--- drive at a standing vial (sonar stop limit as in the mission approach)")
    limit = max(cfg["safety"]["approach_min_cm"] + 0.5, cfg["mission"]["pick_distance_cm"] - 3.0)
    link.set_limit(limit)
    for side in (0.0, 3.0, 6.0, 9.0, 12.0):
        p = q("POSE?")
        put(p["x_cm"] + side, p["y_cm"] + ROBOT_FRONT + 30.0)
        reason = None
        for _ in range(6):
            reason = link.drive(d["speed"], d["speed"], 1500)
            if reason != "time":
                break
        time.sleep(0.5)
        v = q(f"VIAL? {VIAL}")
        p2 = q("POSE?")
        gap = v["y_cm"] - 1.4 - (p2["y_cm"] + ROBOT_FRONT)
        ev = events()
        ok = not ev
        results["drive"].append(ok)
        print(f"{'OK  ' if ok else 'FAIL'} vial {side:4.1f} cm right of the centre line: stopped '{reason}', "
              f"bumper {gap:.1f} cm from the vial{(' - ' + fmt(ev)) if ev else ''}", flush=True)
        link.drive(-d["speed"], -d["speed"], 2500)                  # back to the start line
        time.sleep(0.4)
        while q("POSE?")["y_cm"] > cy + 1.0:
            link.drive(-d["speed"], -d["speed"], 300)
    link.set_limit(cfg["safety"]["obstacle_stop_cm"])

if "grasp" in which:
    print("--- grasp with the vial off the IK target (lateral = sideways, range = along the arm)")
    p = q("POSE?")
    bx, by = p["x_cm"], p["y_cm"] + BASE_AXIS
    reach_y = ik.k["shoulder_fwd_cm"] + (ik.k["upper_arm_cm"] ** 2 - (ik.k["grasp_z_cm"] - ik.k["base_height_cm"]
                                                                      + ik.k["forearm_cm"]) ** 2) ** 0.5
    z, dz = ik.k["grasp_z_cm"], ik.k["approach_dz_cm"]
    hover = ik.inverse(0, reach_y, z + dz, arm.gripper_open)
    reach = ik.inverse(0, reach_y, z, arm.gripper_open)
    grid = {}
    for ex in [float(v) for v in GRASP_LATERAL]:
        for ey in [float(v) for v in GRASP_RANGE]:
            put(bx + ex, by + reach_y + ey)
            arm.move_to(hover)
            arm.move_to(reach)
            time.sleep(0.2)
            arm.close_gripper()
            time.sleep(0.5)
            arm.move_to(dict(hover, gripper=arm.gripper_closed))
            time.sleep(0.3)
            v = q(f"VIAL? {VIAL}")
            lifted = v["z_cm"] > 3.0 and v["tilt_deg"] < 10
            if lifted:                                          # set it back down
                arm.move_to(dict(reach, gripper=arm.gripper_closed))
                arm.open_gripper()
                time.sleep(0.3)
            arm.move_to(dict(hover, gripper=arm.gripper_open))
            arm.pose("home")
            time.sleep(0.4)
            ev = events()
            mark = "ok" if lifted and not ev else ("MISS" if not ev else "HIT")
            grid[(ex, ey)] = mark
            print(f"   lateral {ex:+.1f} cm, range {ey:+.1f} cm: {mark}{(' - ' + fmt(ev)) if ev else ''}", flush=True)
    print("grasp map (rows: range error cm; columns: lateral error cm). ok = picked cleanly, MISS = not lifted but "
          "untouched, HIT = vial touched/pushed/tipped")
    exs = sorted({k[0] for k in grid})
    print("range \\ lateral " + "".join(f"{e:>7.1f}" for e in exs))
    for ey in sorted({k[1] for k in grid}):
        print(f"{ey:>+15.1f} " + "".join(f"{grid[(ex, ey)]:>7}" for ex in exs))
    results["grasp"] = list(grid.values())

put(-37.5, 120.0)                                               # vial 1 back to its place in the grid
arm.pose("home")
link.close()
pca.close()
