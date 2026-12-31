#!/usr/bin/env python3
"""Grasp tolerance in Webots: the same vial offsets with and without the wrist-camera grasp check.

A vial is stood off the point the arm aims at. "blind" descends on the aim point (ArmIK only, as in
tools/sim/webots_vial_safety_test.py); "checked" runs the app's do_pick, which centres on the cap first.
Outcome from the simulation's truth: ok (lifted upright, no safety event), refused (jaws never closed, vial
untouched), miss (not lifted, untouched) or hit (touched, pushed, tipped or dropped).

  .venv/bin/python tools/paper/grasp_map.py --mode blind --slot 2 [--part 0 --parts 2]
Starts its own world. Output: output/results/paper/sim/grasp_<mode>_<part>.json
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.paper.mission_trials import OUT, WEBOTS, Bridge, ports  # noqa: E402

LATERAL, RANGE = (-1.2, -0.8, -0.4, 0.0, 0.4, 0.8, 1.2), (-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
BASE_AXIS, VIAL = 6.2, "1"


def main(a):
    from main.hardware import webots as wb
    wb.ARDUINO_PORT, wb.SERVO_PORT, wb.CAMERA_PORT = ports(a.slot)
    wb.WebotsPCA.__init__.__defaults__ = ("127.0.0.1", wb.SERVO_PORT, 2.0)
    from main.app import Robot
    from main.core.settings import load_config
    b = Bridge(wb.SERVO_PORT)
    robot = Robot(load_config(None, {}), webots="127.0.0.1")
    ctrl, arm, ik = robot.ctrl, robot.arm, robot.ctrl.ik
    while robot.feed.latest() is None:
        time.sleep(0.2)
    reach = ik.vertical_reach(ik.k["grasp_z_cm"])
    z, dz = ik.k["grasp_z_cm"], ik.k["approach_dz_cm"]
    hover, down = ik.inverse(0, reach, z + dz, arm.gripper_open), ik.inverse(0, reach, z, arm.gripper_open)
    closes, close = [], arm.close_gripper
    arm.close_gripper = lambda: closes.append(1) or close()
    out = []
    for ex, ey in [(x, y) for x in LATERAL for y in RANGE][a.part::a.parts]:
        ctrl.keepout.clear()
        b.q("ROBOT PUT 0 45 0")                      # every trial from the same pose
        time.sleep(0.6)
        p = b.q("POSE?")
        h, yc = math.radians(p["heading_deg"]), reach + ey + BASE_AXIS
        b.q(f"VIAL PUT {VIAL} {p['x_cm'] + ex * math.cos(h) + yc * math.sin(h):.2f} {p['y_cm'] - ex * math.sin(h) + yc * math.cos(h):.2f}")
        time.sleep(0.8)
        b.q("SAFETY RESET")
        closes.clear()
        reason = ""
        if a.mode == "blind":
            arm.move_to(hover)
            arm.move_to(down)
            time.sleep(0.2)
            arm.close_gripper()
            time.sleep(0.5)
            arm.move_to(dict(hover, gripper=arm.gripper_closed))
        else:
            reason = str(ctrl.do_pick(1, target_xy=(0.0, reach)).get("reason"))
        time.sleep(0.4)
        v, ev = b.q(f"VIAL? {VIAL}"), b.q("SAFETY?")["events"]
        lifted = v["z_cm"] > 3 and v["tilt_deg"] < 10
        res = "hit" if ev else "ok" if lifted else "refused" if not closes else "miss"
        out.append({"lateral_cm": ex, "range_cm": ey, "result": res, "tilt_deg": v["tilt_deg"], "reason": reason, "events": [e["event"] for e in ev]})
        print(a.mode, ex, ey, res, reason[:60], flush=True)
        arm.open_gripper()                           # whatever happened, the next trial stands the vial up again
        ctrl.holding = None
        arm.pose("home")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT.with_name("sim" + os.environ.get("FEF_OUT_TAG", "")) / f"grasp_{a.mode}_{a.part}.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=("blind", "checked"), required=True)
    ap.add_argument("--slot", type=int, default=2)
    ap.add_argument("--part", type=int, default=0)
    ap.add_argument("--parts", type=int, default=1)
    a = ap.parse_args()
    A, S, C = ports(a.slot)
    log = Path(tempfile.gettempdir()) / f"fef_grasp_{a.slot}.log"
    sim = subprocess.Popen([WEBOTS, "--batch", "--mode=realtime", "--minimize", "--stdout", "--stderr", f"--port={1234 + a.slot}", "workbench.wbt"],
                           cwd=ROOT / "sim/webots/worlds", stdout=open(log, "w"), stderr=subprocess.STDOUT, start_new_session=True,
                           env=dict(os.environ, FEF_ARDUINO_PORT=str(A), FEF_SERVO_PORT=str(S), FEF_CAMERA_PORT=str(C)))
    try:
        for _ in range(90):
            time.sleep(1)
            if "fef_robot] ready" in log.read_text(errors="replace"):
                break
        time.sleep(3)
        main(a)
    finally:
        os.killpg(sim.pid, signal.SIGTERM)
    os._exit(0)
