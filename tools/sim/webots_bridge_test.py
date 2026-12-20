#!/usr/bin/env python3
"""End-to-end check of the Webots backend with the app's own drivers (ArduinoLink, ArmController, CameraManager).

Start the simulation first (tools/sim/run_webots.sh [--headless]), then:
    .venv/bin/python tools/sim/webots_bridge_test.py
It compares what the app commands with the true pose from the simulation, against config.json (drive speeds) and
the firmware rules (edge stop). Camera frames go to /tmp/webots_front.jpg and /tmp/webots_wrist.jpg.
"""
import copy
import math
import sys
import time
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from main.core.settings import load_config, prox_mask  # noqa: E402
from main.hardware import webots as wb  # noqa: E402
from main.hardware.arm import ArmController  # noqa: E402
from main.hardware.serial_link import ArduinoLink  # noqa: E402
from main.vision.system import CameraManager  # noqa: E402

ok_all = True


def check(name, ok, detail):
    global ok_all
    ok_all &= bool(ok)
    print(f"{'OK  ' if ok else 'FAIL'} {name}: {detail}", flush=True)


def turn_delta(a, b):
    return (b - a + 180) % 360 - 180


cfg = wb.apply_config(copy.deepcopy(load_config(None, {})))
d = cfg["drive"]
pca = wb.WebotsPCA()
pose = pca.pose
link = ArduinoLink(cfg["serial"]["port"], cfg["serial"]["baud"], cfg["serial"]["timeout_s"])
link.set_motor_map(cfg["motors"]["map"])
link.set_proximity(prox_mask(cfg))
link.set_limit(cfg["safety"]["obstacle_stop_cm"])
time.sleep(0.5)
st = link.status()
check("UNO status", st.get("fw", "").startswith("robot 2.1") and st.get("prox_en") == prox_mask(cfg),
      f"fw {st.get('fw')}, dist {st.get('dist_cm')} cm, prox {st.get('prox')}/{st.get('prox_en')}, batt_adc {st.get('batt_adc')}")
check("all four edge sensors on metal", (st.get("prox", 0) & 0x0F) == 0x0F, f"prox bits {st.get('prox')}")

# straight: drive.speed for 1.5 s -> config forward_cm_per_s
p0 = pose()
r = link.drive(d["speed"], d["speed"], 1500)
time.sleep(0.4)
p1 = pose()
dist = math.hypot(p1["x_cm"] - p0["x_cm"], p1["y_cm"] - p0["y_cm"])
want = d["forward_cm_per_s"] * 1.5
check("drive forward", r == "time" and abs(dist - want) < 0.2 * want,
      f"{dist:.1f} cm in 1.5 s (config {want:.1f}), heading change {turn_delta(p0['heading_deg'], p1['heading_deg']):+.1f} deg, end '{r}'")

# turn right in place: turn_speed for 1.0 s -> config turn_deg_per_s
r = link.drive(d["turn_speed"], -d["turn_speed"], 1000)
time.sleep(0.4)
p2 = pose()
turned = turn_delta(p1["heading_deg"], p2["heading_deg"])
check("turn right in place", r == "time" and turned > 0 and abs(turned - d["turn_deg_per_s"]) < 0.25 * d["turn_deg_per_s"],
      f"{turned:+.1f} deg in 1.0 s (config {d['turn_deg_per_s']}), centre moved "
      f"{math.hypot(p2['x_cm'] - p1['x_cm'], p2['y_cm'] - p1['y_cm']):.1f} cm")
r = link.drive(-d["turn_speed"], d["turn_speed"], 1000)
time.sleep(0.4)
p3 = pose()
check("turn left in place", turn_delta(p2["heading_deg"], p3["heading_deg"]) < 0,
      f"{turn_delta(p2['heading_deg'], p3['heading_deg']):+.1f} deg")

# reverse back
r = link.drive(-d["speed"], -d["speed"], 1500)
time.sleep(0.4)
p4 = pose()
check("drive backward", r == "time", f"moved {math.hypot(p4['x_cm'] - p3['x_cm'], p4['y_cm'] - p3['y_cm']):.1f} cm, end '{r}'")

# arm through the app's ArmController
arm = ArmController(cfg, pca)
arm.start()
for name in ("pick_ready", "pick_reach", "carry", "home"):
    t0 = time.time()
    arm.pose(name)
    check(f"arm pose {name}", True, f"{arm.snapshot()} in {time.time() - t0:.1f} s")
arm.close_gripper()
arm.open_gripper()

# cameras
cm = CameraManager(cfg)
for name in ("front", "wrist"):
    cm.set_active(name)
    ok, frame = cm.read()
    if ok:
        cv2.imwrite(f"/tmp/webots_{name}.jpg", frame)
    check(f"camera {name}", ok and frame is not None and frame.shape[:2] == (480, 640),
          f"{None if frame is None else frame.shape} -> /tmp/webots_{name}.jpg")
t0, n = time.time(), 0
cm.set_active("front")
while time.time() - t0 < 2.0:
    n += bool(cm.read()[0])
check("camera frame rate", n / 2.0 >= 8, f"{n / 2.0:.1f} fps")
cm.release()

# desk edge: turn to face the front edge (heading 180 = -y) and creep; the virtual UNO must stop with EDGE
for _ in range(20):
    h = pose()["heading_deg"]
    err = turn_delta(h, 180.0)
    if abs(err) < 4:
        break
    s = d["turn_speed"] if err > 0 else -d["turn_speed"]
    link.drive(s, -s, int(min(600, abs(err) / d["turn_deg_per_s"] * 1000)))
    time.sleep(0.2)
reason, tries = None, 0
while tries < 15:
    tries += 1
    reason = link.drive(d["speed"], d["speed"], 2000)
    if reason != "time":
        break
pe = pose()
st = link.status()
check("table-edge stop", reason == "edge" and pe["y_cm"] > 3.0,
      f"move ended '{reason}', robot centre {pe['y_cm']:.1f} cm from the front edge, prox {st.get('prox')}")
refused = link.drive(d["speed"], d["speed"], 500)
check("forward refused at the edge", refused == "edge", f"'{refused}'")
back = link.drive(-d["speed"], -d["speed"], 800)
check("reverse allowed at the edge", back == "time", f"'{back}'")

ev = pca.vial_safety()
check("vial safety", ev == [], "no vial touched, pushed, tipped or dropped" if ev == [] else
      "; ".join(f"{e['event']} vial {e['vial']} at {e['t_s']} s: {e['detail']}" for e in (ev or [{"event": "NO ANSWER", "vial": 0, "t_s": 0, "detail": ""}])))
link.close()
pca.close()
print("webots_bridge_test:", "ALL OK" if ok_all else "PROBLEMS")
sys.exit(0 if ok_all else 1)
