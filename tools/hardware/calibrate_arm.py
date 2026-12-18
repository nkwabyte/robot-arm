#!/usr/bin/env python3
"""Jog the arm joints from the keyboard and save poses into config.json.

Run with the wheels lifted and the arm clear.  Commands (type, then Enter):
  1 2 3 4        select joint: base, shoulder, elbow, gripper
  a / d          selected joint -5 / +5 deg        A / D   -1 / +1 deg
  s <pose>       save the current angles as pose (home carry pick_ready pick_reach place_ready place_reach)
  g              show the angles         q   quit
Saved poses go to config.json (create it first with: python -c "import json;from main.core.settings import DEFAULTS;json.dump(DEFAULTS,open('config.json','w'),indent=2)").
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from main.hardware.arm import JOINTS, ArmController  # noqa: E402
from main.hardware.pca9685 import PCA9685  # noqa: E402
from main.core.settings import CONFIG_PATH, load_config  # noqa: E402

cfg = load_config(None)
p = cfg["pca9685"]
arm = ArmController(cfg, PCA9685(p["i2c_bus"], p["address"], p["frequency_hz"], p["min_us"], p["max_us"]))
arm.start()
sel = 0
print(__doc__)
while True:
    cmd = input(f"[{JOINTS[sel]} {arm.angles[JOINTS[sel]]:.0f}] > ").strip()
    if cmd in ("1", "2", "3", "4"):
        sel = int(cmd) - 1
    elif cmd in ("a", "d", "A", "D"):
        step = 5 if cmd in "ad" else 1
        arm.set_joint(JOINTS[sel], arm.angles[JOINTS[sel]] + (step if cmd.lower() == "d" else -step))
    elif cmd.startswith("s "):
        name = cmd[2:].strip()
        pose = [round(arm.angles[j], 1) for j in JOINTS]
        cfg["arm"]["poses"][name] = pose
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8")) if CONFIG_PATH.exists() else {}
        data.setdefault("arm", {}).setdefault("poses", {})[name] = pose
        CONFIG_PATH.write_text(json.dumps(data, indent=2), encoding="utf-8")
        print("saved pose", name, pose)
    elif cmd == "g":
        print({j: round(a, 1) for j, a in arm.angles.items()})
    elif cmd == "q":
        break
