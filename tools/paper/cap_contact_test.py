#!/usr/bin/env python3
"""Repeat only the part of a mission where the arm touched a cap: pick vial 2, swing it to the carry pose, reverse 25 cm.

Same app, safety monitor and world as mission_trials.py. Each cycle puts the vial and the robot back first, the vial up to 3 mm off
the square grasp point. Output: one JSON line per cycle in --out.
Run:  .venv/bin/python tools/paper/cap_contact_test.py --slot 0 --cycles 20 --out /tmp/cap0.jsonl [--lift 0.4]
"""
import argparse
import json
import os
import random
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.paper.mission_trials import WEBOTS, Bridge, ports  # noqa: E402


def cycles(args):
    from main.hardware import webots as wb
    wb.ARDUINO_PORT, wb.SERVO_PORT, wb.CAMERA_PORT = ports(args.slot)
    wb.WebotsPCA.__init__.__defaults__ = ("127.0.0.1", wb.SERVO_PORT, 2.0)
    from main.app import Robot
    from main.core.settings import load_config
    b, rng, cfg = Bridge(wb.SERVO_PORT), random.Random(args.seed), load_config(None, {})
    cfg["arm"]["ik"]["grasp_z_cm"] += args.lift
    if args.carry_step is not None:
        cfg["arm"]["carry_step_deg"] = args.carry_step
    robot = Robot(cfg, webots="127.0.0.1")
    t0 = time.time()
    while robot.feed.latest() is None and time.time() - t0 < 30:
        time.sleep(0.2)
    end = time.time() + args.minutes * 60
    if args.close_only:
        return close_only(args, b, rng, robot, end)
    for i in range(args.cycles):
        if time.time() > end:
            break
        dx, dy = rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3)
        robot.ctrl.holding = None
        robot.ctrl.arm.open_gripper()
        robot.ctrl.request({"type": "arm_pose", "pose": "home"}, "cli")
        b.q("VIAL PUT 2 -40 60")
        b.q("ROBOT PUT 0 70 0")
        time.sleep(0.5)
        r_v = robot.ctrl.ik.vertical_reach(robot.ctrl.ik.k["grasp_z_cm"])
        b.q(f"VIAL PUT 2 {dx:.2f} {70 + 6.2 + r_v + dy:.2f}")
        time.sleep(1.0)
        robot.nav.set_pose(0.0, 25.0, 0.0)
        robot.ctrl.keepout.clear()
        b.q("SAFETY RESET")
        pick = robot.ctrl.request({"type": "pick", "number": 2, "target_xy": [0.0, round(r_v, 2)]}, "cli")
        z1 = b.q("VIAL? 2")
        drive = robot.ctrl.request({"type": "drive", "direction": "back", "distance_cm": 25.0}, "cli") if pick["ok"] else {}
        time.sleep(0.4)
        rec = {"slot": args.slot, "cycle": i, "lift": args.lift, "off_cm": [round(dx, 2), round(dy, 2)], "pick": pick, "drive": drive.get("reason"),
               "vial_after_pick": z1, "vial_after_drive": b.q("VIAL? 2"), "events": b.q("SAFETY?")["events"]}
        with open(args.out, "a") as f:
            f.write(json.dumps(rec) + "\n")
    os._exit(0)


def close_only(args, b, rng, robot, end):
    """The jaws closing on a standing vial, arm still: the vial may not rise, and the jaws may not keep moving."""
    arm, ik = robot.arm, robot.ctrl.ik
    z = ik.k["grasp_z_cm"]
    r_v = ik.vertical_reach(z)
    hover, reach = ik.inverse(0, r_v, z + 6, arm.gripper_open), ik.inverse(0, r_v, z, arm.gripper_open)
    b.q("ROBOT PUT 0 70 0")
    i = 0
    while time.time() < end:
        dx, dy = rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25)
        arm.move_to(hover)
        b.q(f"VIAL PUT 2 {dx:.2f} {70 + 6.2 + r_v + dy:.2f}")
        time.sleep(0.25)
        arm.move_to(reach)
        time.sleep(0.25)
        if args.close_step:
            arm.move_to({"gripper": arm.gripper_closed}, step_deg=args.close_step)
        else:
            arm.close_gripper()
        time.sleep(0.4)
        z_, j_ = [], []
        for _ in range(7):
            z_.append(b.q("VIAL? 2")["z_cm"])
            j_.append(b.q("ARM?")["jaws_at_mm"])
            time.sleep(0.1)
        arm.open_gripper()
        time.sleep(0.15)
        with open(args.out, "a") as f:
            f.write(json.dumps({"cycle": i, "off_cm": [round(dx, 2), round(dy, 2)], "rise_mm": round(10 * max(z_), 2),
                                "jaw_jitter_mm": round(max(max(q[k] for q in j_) - min(q[k] for q in j_) for k in (0, 1)), 2)}) + "\n")
        i += 1
    os._exit(0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--slot", type=int, default=0)
    ap.add_argument("--cycles", type=int, default=20)
    ap.add_argument("--minutes", type=float, default=5.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--lift", type=float, default=0.0)
    ap.add_argument("--carry-step", type=float, help="arm.carry_step_deg; 0 = the old full-speed swing")
    ap.add_argument("--close-only", action="store_true", help="only close the jaws on a standing vial")
    ap.add_argument("--close-step", type=float, help="degrees per step while closing (default arm.close_step_deg)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--child", action="store_true")
    a = ap.parse_args()
    if a.child:
        cycles(a)
    pa, ps, pc = ports(a.slot)
    env = dict(os.environ, FEF_ARDUINO_PORT=str(pa), FEF_SERVO_PORT=str(ps), FEF_CAMERA_PORT=str(pc))
    log = open(Path(tempfile.gettempdir()) / f"fef_cap_{a.slot}.log", "w+")
    w = subprocess.Popen([WEBOTS, "--batch", "--mode=realtime", "--minimize", "--stdout", "--stderr", f"--port={1234 + a.slot}", "workbench.wbt"],
                         cwd=ROOT / "sim/webots/worlds", env=env, stdout=log, stderr=log, start_new_session=True)
    try:
        for _ in range(90):
            time.sleep(1)
            if "fef_robot] ready" in Path(log.name).read_text(errors="replace"):
                break
        time.sleep(3)
        subprocess.run([sys.executable, __file__, "--child"] + sys.argv[1:], cwd=ROOT, timeout=a.minutes * 60 + 90)
    finally:
        os.killpg(w.pid, signal.SIGTERM)             # only the simulator started here
        w.wait(15)
