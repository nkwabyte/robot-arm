"""Supervisor check for the workbench world: let the vials settle, report drift / tilt / sinking, then quit.

Used by tools/sim/check_webots_world.sh (runs a copy of the world with this supervisor added).
"""
import math
import os
from controller import Supervisor

OUT = open(os.environ.get("WORLD_CHECK_OUT", "/tmp/world_check.txt"), "w")
_print = print


def print(*a, **k):  # noqa: A001 - mirror to a file: Webots drops stdout when the run quits
    _print(*a, **k)
    _print(*a, file=OUT, flush=True)



sup = Supervisor()
dt = int(sup.getBasicTimeStep())
vials = []
for i in range(1, 100):
    n = sup.getFromDef(f"VIAL_{i}")
    if n is None:
        break
    vials.append((i, n, list(n.getPosition())))
print(f"world_check: {len(vials)} vials found")
steps = 0
for _ in range(int(3000 / dt)):          # 3 s of simulated time
    rc = sup.step(dt)
    steps += 1
    if rc == -1:
        print(f"world_check: step returned -1 after {steps} steps")
        break
print(f"world_check: ran {steps} steps, t={sup.getTime():.3f}s")
worst = 0.0
bad = []
for i, n, p0 in vials:
    p = n.getPosition()
    r = n.getOrientation()                # 3x3 row-major; r[8] = cos(tilt)
    tilt = math.degrees(math.acos(max(-1, min(1, r[8]))))
    drift = math.dist(p[:2], p0[:2]) * 1000
    dz = (p[2] - p0[2]) * 1000
    worst = max(worst, drift)
    status = "ok" if drift < 2 and tilt < 2 and dz > -3 else "MOVED"
    if status != "ok":
        bad.append(i)
    print(f"vial {i:2d}: drift {drift:5.2f} mm  dz {dz:+6.2f} mm  tilt {tilt:4.1f} deg  {status}")
print(f"world_check: worst drift {worst:.2f} mm; {'ALL OK' if not bad else 'problems: ' + str(bad)}")

# Drop test on the raised plate: put vials on pink spots round the column cut-out and check they rest on the plate.
import json
from pathlib import Path
root = Path(__file__).resolve().parents[4]
m = json.loads((root / "data" / "workbench_map.json").read_text())
g = json.loads((root / "data" / "sim" / "workbench_geometry.json").read_text())["params"]
L, W, cy = g["vp_l"]["mm"] / 1000, g["vp_w"]["mm"] / 1000, g["col_y"]["mm"] / 1000
ztop = (g["wb_h"]["mm"] + g["vp_gap"]["mm"] + g["vp_t"]["mm"]) / 1000
pink = {n["id"]: n for n in m["nodes"] if n["group"] == "pink"}
tests = [s for s in (1, 3, 6, 9, 11) if s in pink]
for (i, n, _), spot in zip(vials, tests):
    u, v = pink[spot]["u"], pink[spot]["v"]
    n.getField("translation").setSFVec3f([(u - 708.0) * L / 1416.0, cy - v * W / 696.0, ztop + 0.003])
    n.getField("rotation").setSFRotation([0, 0, 1, 0])
    n.resetPhysics()
for _ in range(int(1500 / dt)):
    if sup.step(dt) == -1:
        break
plate_bad = []
for (i, n, _), spot in zip(vials, tests):
    p = n.getPosition()
    r = n.getOrientation()
    tilt = math.degrees(math.acos(max(-1, min(1, r[8]))))
    dz = (p[2] - ztop) * 1000
    ok = abs(dz) < 1.5 and tilt < 2
    if not ok:
        plate_bad.append(spot)
    print(f"plate spot {spot:2d} (vial {i}): base {dz:+5.2f} mm from plate top, tilt {tilt:4.1f} deg  {'ok' if ok else 'FELL'}")
print(f"world_check: plate drop test {'ALL OK' if not plate_bad else 'problems at spots ' + str(plate_bad)}")
OUT.close()
sup.simulationQuit(0)
