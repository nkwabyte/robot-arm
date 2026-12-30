#!/usr/bin/env python3
"""Repeated autonomous pick-and-place missions in Webots, scored against the simulation's true poses.

Each trial starts a fresh Webots world and runs one auto-start mission (pick one reachable vial, carry it round the
others, set it down on the plate's front row, drive back). Failed, paused and timed-out trials are kept.

  nominal    the vials on their grid and the robot on its start pose
  perturbed  every vial moved by up to +-1.5 cm in x and y; the robot by up to +-2 cm and +-3 deg
  numbered   perturbed as above, and the operator asks for one vial by its number and for one spot: trials 1-16 are the
             four front vials (1-4) x the four spots the robot can get to. Success needs that vial on that spot.
             Written to output/results/paper/sim_numbered/

The app reads the robot's true start pose once at the start (App.sync_start_pose), as it always does in Webots.
Run:  .venv/bin/python tools/paper/mission_trials.py --condition nominal --trials 10 --slot 0
Two runs with different --slot values can go side by side. Output: output/results/paper/sim/<condition>/trial_XX.json
"""
import argparse
import json
import math
import os
import random
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "output" / "results" / "paper" / "sim"
WEBOTS = os.environ.get("WEBOTS", "/Applications/Webots.app/Contents/MacOS/webots")
PLATE_EDGE_Y, PLACE_IN = 200.7, 6.5              # cm: plate front edge (workbench_geometry.json col_y - vp_w); place_in_cm
TIMEOUT_S = 420.0
SPOTS = (700, 701, 713, 714)


def ports(slot):
    return 5760 + 10 * slot, 5761 + 10 * slot, 8765 + 10 * slot


class Bridge:
    def __init__(self, port):
        self.s = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.f = self.s.makefile("rb")

    def q(self, line):
        self.s.sendall((line + "\n").encode())
        r = self.f.readline().decode().strip()
        return json.loads(r) if r[:1] in "{[n" else r

    def vials(self):
        out = {}
        for n in range(1, 13):
            v = self.q(f"VIAL? {n}")
            if v:
                out[n] = v
        return out


def child(args):
    """One mission against a running world (own process: the app starts many threads)."""
    sys.path.insert(0, str(ROOT))
    from main.hardware import webots as wb
    wb.ARDUINO_PORT, wb.SERVO_PORT, wb.CAMERA_PORT = ports(args.slot)
    wb.WebotsPCA.__init__.__defaults__ = ("127.0.0.1", wb.SERVO_PORT, 2.0)
    from main.app import Robot
    from main.core.settings import load_config

    b = Bridge(wb.SERVO_PORT)
    rng = random.Random((2000 if args.condition == "numbered" else 1000) + args.trial)
    if args.condition != "nominal":
        for n, v in b.vials().items():
            assert b.q(f"VIAL PUT {n} {v['x_cm'] + rng.uniform(-1.5, 1.5):.2f} {v['y_cm'] + rng.uniform(-1.5, 1.5):.2f}") == "ok"
        assert b.q(f"ROBOT PUT {rng.uniform(-2, 2):.2f} {45 + rng.uniform(-2, 2):.2f} {rng.uniform(-3, 3):.2f}") == "ok"
        time.sleep(1.5)
    b.q("SAFETY RESET")
    start, before = b.q("POSE?"), b.vials()
    robot = Robot(load_config(None, {}), webots="127.0.0.1")
    rec = {"condition": args.condition, "trial": args.trial, "start_pose": start, "vials_before": before}
    try:
        t0 = time.time()
        while robot.feed.latest() is None and time.time() - t0 < 30:
            time.sleep(0.2)
        act = {"type": "mission", "op": "start"}
        if args.condition == "numbered":
            want = (1 + (args.trial - 1) // 4, SPOTS[(args.trial - 1) % 4])
            rec["asked"] = {"vial": want[0], "node": want[1]}
            rec["place_reply"] = robot.targeting.select_node(want[1])
            act["targets"] = [want[0]]
        rec["start_reply"] = robot.ctrl.request(act, "cli")
        t0, states, path, tilt, lifted, end = time.time(), [], [], 0.0, None, "timeout"
        while time.time() - t0 < TIMEOUT_S:
            t = round(time.time() - t0, 2)
            m = robot.mission
            if not states or states[-1][1] != m.state:
                states.append([t, m.state, m.detail])
            p, vs = b.q("POSE?"), b.vials()
            path.append([t, p["x_cm"], p["y_cm"], p["heading_deg"]])
            tilt = max([tilt] + [v["tilt_deg"] for v in vs.values()])
            up = [n for n, v in vs.items() if v["z_cm"] > 3.0]
            if up and lifted is None:
                lifted = {"t_s": t, "vial": up[0]}
            if m.state in ("COMPLETE", "FAILED", "PAUSED"):
                end = m.state
                break
            time.sleep(0.25)
        time.sleep(1.0)
        after, pose = b.vials(), b.q("POSE?")
        nodes = {n["id"]: n["x_cm"] for n in json.loads((ROOT / "data/workbench_map.json").read_text())["nodes"] if 700 <= n["id"] <= 714}
        placed = []
        for n, v in after.items():
            if abs(v["z_cm"] - 5.5) < 0.6 and v["y_cm"] > PLATE_EDGE_Y and before[n]["y_cm"] < PLATE_EDGE_Y:
                node = min(nodes, key=lambda i: abs(nodes[i] - v["x_cm"]))
                placed.append({"vial": n, "node": node, "tilt_deg": v["tilt_deg"], "lateral_err_cm": round(v["x_cm"] - nodes[node], 2),
                               "depth_cm": round(v["y_cm"] - PLATE_EDGE_Y, 2), "depth_err_cm": round(v["y_cm"] - PLATE_EDGE_Y - PLACE_IN, 2)})
        moved = [n for n in after if n not in {q["vial"] for q in placed}
                 and math.dist((after[n]["x_cm"], after[n]["y_cm"]), (before[n]["x_cm"], before[n]["y_cm"])) > 0.3]
        dh = abs((pose["heading_deg"] - start["heading_deg"] + 180) % 360 - 180)
        ev = b.q("SAFETY?")["events"]
        rec.update(end_state=end, reason=robot.mission.finished_reason or robot.mission.detail, duration_s=round(time.time() - t0, 1),
                   states=states, lifted=lifted, placed=placed, other_vials_moved=moved, safety_events=ev, max_tilt_deg=tilt,
                   end_pose=pose, return_err_cm=round(math.dist((pose["x_cm"], pose["y_cm"]), (start["x_cm"], start["y_cm"])), 2),
                   return_err_deg=round(dh, 2), vials_after=after, path=path,
                   success=bool(end == "COMPLETE" and len(placed) == 1 and placed[0]["tilt_deg"] < 5 and not ev and not moved))
        if "asked" in rec:
            rec["right_vial"] = bool(placed) and all(q["vial"] == rec["asked"]["vial"] for q in placed)
            rec["right_spot"] = bool(placed) and all(q["node"] == rec["asked"]["node"] for q in placed)
            rec["success"] = rec["success"] and rec["right_vial"] and rec["right_spot"]
    except Exception as exc:
        rec.update(end_state="HARNESS_ERROR", reason=repr(exc), success=False)
    d = OUT.with_name("sim_numbered") if args.condition == "numbered" else OUT / args.condition
    d.mkdir(parents=True, exist_ok=True)
    (d / f"trial_{args.trial:02d}.json").write_text(json.dumps(rec, indent=1))
    print(json.dumps({k: rec.get(k) for k in ("condition", "trial", "asked", "place_reply", "success", "end_state", "reason", "duration_s", "placed", "return_err_cm", "max_tilt_deg", "safety_events")}), flush=True)
    os._exit(0)


def run_world(args, trial):
    a, s, c = ports(args.slot)
    env = dict(os.environ, FEF_ARDUINO_PORT=str(a), FEF_SERVO_PORT=str(s), FEF_CAMERA_PORT=str(c))
    log = open(Path(tempfile.gettempdir()) / f"fef_trial_{args.slot}.log", "w+")
    wb = subprocess.Popen([WEBOTS, "--batch", "--mode=realtime", "--minimize", "--stdout", "--stderr", f"--port={1234 + args.slot}", "workbench.wbt"],
                          cwd=ROOT / "sim/webots/worlds", env=env, stdout=log, stderr=log, start_new_session=True)
    try:
        for _ in range(90):
            time.sleep(1)
            if "fef_robot] ready" in Path(log.name).read_text(errors="replace"):
                break
        time.sleep(3)
        subprocess.run([sys.executable, __file__, "--child", "--condition", args.condition, "--trial", str(trial), "--slot", str(args.slot)],
                       cwd=ROOT, timeout=TIMEOUT_S + 120, stderr=subprocess.DEVNULL)
    except subprocess.TimeoutExpired:
        print(f"trial {trial}: harness timeout", flush=True)
    finally:
        os.killpg(wb.pid, signal.SIGTERM)            # only the simulator this trial started
        try:
            wb.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(wb.pid, signal.SIGKILL)
        time.sleep(2)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--condition", choices=("nominal", "perturbed", "numbered"), default="nominal")
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--first", type=int, default=1)
    ap.add_argument("--slot", type=int, default=0)
    ap.add_argument("--trial", type=int)
    ap.add_argument("--child", action="store_true")
    a = ap.parse_args()
    if a.child:
        child(a)
    for i in range(a.first, a.first + a.trials):
        run_world(a, i)
