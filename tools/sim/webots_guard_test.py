#!/usr/bin/env python3
"""The app's vial safety guards in the live Webots simulation (the whole app in-process: Robot(webots=...)).

  keep-out  a vial is stood off the robot's centre line, where the HC-SR04 does not see it (the stress test drove
            into such vials). The front camera maps it; a long forward drive must stop short of it.
  grasp     the vial is stood off the IK target by errors that knocked it over in the stress test; do_pick must
            centre on it with the wrist camera and pick it cleanly. A vial far from the target must make the pick
            give up without the jaws closing.
Every scenario must leave the simulation's vial safety monitor empty. Run with the simulation up
(tools/sim/run_webots.sh):  .venv/bin/python tools/sim/webots_guard_test.py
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
from main.app import Robot  # noqa: E402
from main.core.settings import load_config  # noqa: E402
from main.hardware import webots as wb  # noqa: E402

BASE_AXIS = 6.2
VIAL = "1"
sock = socket.create_connection(("127.0.0.1", wb.SERVO_PORT))
rf = sock.makefile("rb")
ok_all = True


def q(line):
    sock.sendall((line + "\n").encode())
    r = rf.readline().decode().strip()
    return json.loads(r) if r[:1] in "{[n" else r


def check(name, ok, detail):
    global ok_all
    ok_all &= bool(ok)
    print(f"{'OK  ' if ok else 'FAIL'} {name}: {detail}", flush=True)


def world_of(arm_x, arm_y):
    """Arm-frame point (cm) -> workbench cm, from the robot's true pose."""
    p = q("POSE?")
    h = math.radians(p["heading_deg"])
    yc = arm_y + BASE_AXIS
    return p["x_cm"] + arm_x * math.cos(h) + yc * math.sin(h), p["y_cm"] - arm_x * math.sin(h) + yc * math.cos(h)


def put_rel(arm_x, arm_y):
    x, y = world_of(arm_x, arm_y)
    assert q(f"VIAL PUT {VIAL} {x:.2f} {y:.2f}") == "ok"
    time.sleep(0.8)
    q("SAFETY RESET")


def events():
    return q("SAFETY?")["events"]


def fmt(ev):
    return "; ".join(f"{e['event']}: {e['detail']}" for e in ev) or "no vial touched, pushed, tipped or dropped"


cfg = load_config(None, {})
robot = Robot(copy.deepcopy(cfg), webots="127.0.0.1")
ctrl = robot.ctrl
try:
    t0 = time.time()
    while robot.feed.latest() is None and time.time() - t0 < 30:
        time.sleep(0.2)
    ctrl.request({"type": "arm_pose", "pose": "home"}, "manual")

    # ------------------------------------------------------------------ keep-out
    print("--- keep-out: vial off the centre line, where the sonar does not see it")
    for side in (6.0, 9.0):
        start = q("POSE?")
        ctrl.keepout.clear()
        put_rel(side, 34.0 - BASE_AXIS)                         # 34 cm ahead of the chassis centre
        v = q(f"VIAL? {VIAL}")
        true_rel = (v["x_cm"] - start["x_cm"], v["y_cm"] - start["y_cm"])
        seen, t0 = [], time.time()
        while not seen and time.time() - t0 < 8:
            time.sleep(0.2)
            seen = [e for e in ctrl.keepout.snapshot(robot.nav.pose())
                    if math.dist(e["robot_cm"], true_rel) < 6.0]
        check(f"vial {side:.0f} cm right is mapped", bool(seen),
              f"map {seen[0]['robot_cm'] if seen else None} cm vs true ({true_rel[0]:.1f}, {true_rel[1]:.1f}) cm")
        r = ctrl.request({"type": "drive", "direction": "forward", "distance_cm": 40}, "manual")
        time.sleep(0.6)
        v, p = q(f"VIAL? {VIAL}"), q("POSE?")
        gap = v["y_cm"] - 1.4 - (p["y_cm"] + 10.7)
        ev = events()
        check(f"forward 40 cm with the vial {side:.0f} cm right", not ev and gap >= 1.5,
              f"{r['reason']}; bumper line {gap:.1f} cm short of the vial; {fmt(ev)}")
        q(f"VIAL PUT {VIAL} -37.5 120")
        time.sleep(0.5)
        back = q("POSE?")["y_cm"] - start["y_cm"]
        if back > 0.5:
            ctrl.request({"type": "drive", "direction": "back", "distance_cm": back}, "manual")
        q(f"VIAL PUT {VIAL} -37.5 120")
        time.sleep(0.8)

    # ------------------------------------------------------------------ grasp check
    print("--- grasp check: vial off the IK target")
    ctrl.keepout.clear()
    aim = (0.0, 13.4)
    for ex, ey in ((0.0, 0.0), (0.6, 0.6), (-0.8, -1.0), (0.0, -1.4), (1.0, 1.0)):
        put_rel(aim[0] + ex, aim[1] + ey)
        r = ctrl.do_pick(1, target_xy=aim)
        time.sleep(0.5)
        v = q(f"VIAL? {VIAL}")
        lifted = v["z_cm"] > 5 and v["tilt_deg"] < 10
        ev = events()
        check(f"pick with the vial {ex:+.1f} / {ey:+.1f} cm off", r["ok"] and lifted and not ev,
              f"{r['reason']}; {ctrl.grasp.last}; vial base {v['z_cm']:.1f} cm; {fmt(ev)}")
        if lifted:                                              # set it back where it was picked
            ctrl.do_place(None, target_xy=tuple(ctrl.grasp.last["target"]), surface_z_cm=0.0)
            time.sleep(0.5)
            ev = events()
            v = q(f"VIAL? {VIAL}")
            check("   ... and set back down", not ev and v["tilt_deg"] < 5 and abs(v["z_cm"]) < 0.5, fmt(ev))
        ctrl.holding = None

    put_rel(aim[0] + 4.0, aim[1])                              # not where the app thinks: must not grasp
    closes = []
    orig = robot.arm.close_gripper
    robot.arm.close_gripper = lambda: closes.append(1) or orig()
    r = ctrl.do_pick(1, target_xy=aim)
    robot.arm.close_gripper = orig
    time.sleep(0.5)
    ev = events()
    check("pick with the vial 4 cm off is abandoned", not r["ok"] and not closes and not ev,
          f"{r['reason']}; jaws closed {len(closes)} times; {fmt(ev)}")
finally:
    q(f"VIAL PUT {VIAL} -37.5 120")
    robot.shutdown()
print("webots_guard_test:", "ALL OK" if ok_all else "PROBLEMS")
sys.exit(0 if ok_all else 1)
