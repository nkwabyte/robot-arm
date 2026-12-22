"""Robot self-test in the workbench world (supervisor so it can read the true pose).

Checks: rests level on its wheels, sensor readings, straight drive, turn in place, arm + jaw motors reach their
targets, and the edge sensors (P1/P2) detect the desk's front edge before the front wheels reach it.
Results -> $ROBOT_CHECK_OUT (default /tmp/robot_check.txt); camera frames -> /tmp/cam_front.png, /tmp/cam_wrist.png.
"""
import math
import os
from controller import Supervisor

OUT = open(os.environ.get("ROBOT_CHECK_OUT", "/tmp/robot_check.txt"), "w")


def log(*a):
    print(*a)
    print(*a, file=OUT, flush=True)


r = Supervisor()
dt = int(r.getBasicTimeStep())
me = r.getSelf()
wheels = [r.getDevice(n) for n in ("M1", "M2", "M3", "M4")]          # FL, RL, RR, FR
for w in wheels:
    w.setPosition(float("inf"))
    w.setVelocity(0)
arm = {n: r.getDevice(n) for n in ("base", "shoulder", "elbow", "wrist", "extend", "upper_extend")}
arm = {n: d for n, d in arm.items() if d is not None}       # the short arm has base, shoulder and elbow only
LONG = "wrist" in arm
armS = {n: r.getDevice(n + " sensor") for n in arm}
jaws = [r.getDevice("jaw L"), r.getDevice("jaw R")]
jawS = [r.getDevice("jaw L sensor"), r.getDevice("jaw R sensor")]
for s in list(armS.values()) + jawS:
    s.enable(dt)
ds = {n: r.getDevice(n) for n in ("P1 FL", "P2 FR", "P3 RL", "P4 RR", "P5 COL", "HC-SR04")}
for d in ds.values():
    d.enable(dt)
cams = {n: r.getDevice(n) for n in ("cam front", "cam wrist")}
for c in cams.values():
    c.enable(dt * 4)
# hold the arm still: the short arm in its build pose; the long arm (D37-D40) folded up with both slides retracted
STOW = ({"base": 0.0, "shoulder": 0.0, "elbow": math.radians(-90), "wrist": 0.0, "extend": -0.14, "upper_extend": -0.10}
        if LONG else {"base": 0.0, "shoulder": 0.0, "elbow": 0.0})
for n, m in arm.items():
    m.setPosition(STOW[n])


def run(ms):
    for _ in range(max(1, int(ms / dt))):
        if r.step(dt) == -1:
            raise SystemExit


def pose():
    p = me.getPosition()
    R = me.getOrientation()
    yaw = math.degrees(math.atan2(R[3], R[0]))
    tilt = math.degrees(math.acos(max(-1, min(1, R[8]))))
    return p, yaw, tilt


def drive(l, rgt):
    for i, w in enumerate(wheels):
        w.setVelocity(l if i in (0, 1) else rgt)


def sensors():
    return {n: round(d.getValue(), 2) for n, d in ds.items()}


ok = True
run(1500)
p, yaw, tilt = pose()
log(f"rest: z {p[2]*1000:.1f} mm above floor (desk top 750), tilt {tilt:.2f} deg, yaw {yaw:.1f} deg")
ok &= abs(p[2] - 0.75) < 0.004 and tilt < 1.0
s = sensors()
log(f"sensors at rest: {s}")
ok &= all(0.5 < s[k] < 4 for k in ("P1 FL", "P2 FR", "P3 RL", "P4 RR"))
for n, c in cams.items():
    c.saveImage(f"/tmp/{n.replace(' ', '_')}.png", 90)

# straight drive: 8 rad/s for 2 s (expected ~ 8 * 0.0325 * 2 = 0.52 m)
p0, y0, _ = pose()
drive(8, 8); run(2000); drive(0, 0); run(500)
p1, y1, t1 = pose()
dist = math.dist(p0[:2], p1[:2])
log(f"drive straight 2 s @ 8 rad/s: moved {dist*1000:.0f} mm (ideal 520), heading drift {y1-y0:+.1f} deg, tilt {t1:.1f}")
ok &= dist > 0.3 and abs(y1 - y0) < 5

# turn in place
drive(-6, 6); run(1500); drive(0, 0); run(500)
p2, y2, _ = pose()
log(f"turn in place 1.5 s: yaw change {((y2-y1+180)%360)-180:+.1f} deg, centre moved {math.dist(p1[:2], p2[:2])*1000:.0f} mm")

# arm + jaws
tgt = ({"base": math.radians(30), "shoulder": math.radians(10), "elbow": math.radians(-80), "wrist": math.radians(20),
        "extend": -0.07, "upper_extend": -0.05} if LONG else
       {"base": math.radians(30), "shoulder": math.radians(40), "elbow": math.radians(-20)})
for n, v in tgt.items():
    arm[n].setPosition(v)
for j in jaws:
    j.setPosition(0.010)
run(3500)                                             # the linear servo needs ~2.2 s for 70 mm
for n, v in tgt.items():
    if n in ("extend", "upper_extend"):
        e = (armS[n].getValue() - v) * 1000
        log(f"arm {n}: target {v * 1000:+.0f} mm, reached {armS[n].getValue() * 1000:+.1f} (err {e:+.1f})")
        ok &= abs(e) < 2
        continue
    e = math.degrees(armS[n].getValue() - v)
    log(f"arm {n}: target {math.degrees(v):+.0f} deg, reached {math.degrees(armS[n].getValue()):+.1f} (err {e:+.1f})")
    ok &= abs(e) < 2
log(f"jaws: {[round(s.getValue()*1000,1) for s in jawS]} mm closed (target 10)")
ok &= all(abs(s.getValue() - 0.010) < 0.001 for s in jawS)
for n in arm:
    arm[n].setPosition(STOW[n])
for j in jaws:
    j.setPosition(0)
run(3500)
_, _, tilt = pose()
log(f"after arm moves: tilt {tilt:.2f} deg")
# D42: jaws held at an end of their travel (fully open, then fully closed) must stay put. With the joint stops exactly
# at the motor range, ODE kicked them ~10 mm off every ~2 s, onto the cap of the vial being approached.
for target in (0.0, jaws[0].getMaxPosition()):
    for j in jaws:
        j.setPosition(target)
    run(1500)
    worst = 0.0
    for _ in range(int(6000 / dt)):
        r.step(dt)
        worst = max(worst, max(abs(s.getValue() - target) for s in jawS))
    log(f"jaws held at {target * 1000:.0f} mm for 6 s: worst drift {worst * 1000:.1f} mm")
    ok &= worst < 0.0005
for j in jaws:
    j.setPosition(0)

# edge test: put the robot 0.25 m from the desk front edge facing it (-y), creep until P1/P2 see no desk
me.getField("translation").setSFVec3f([0.3, 0.25, 0.752])
me.getField("rotation").setSFRotation([0, 0, 1, -1.5708])
me.resetPhysics()
run(800)
stopped = None
drive(3, 3)
for _ in range(int(8000 / dt)):
    r.step(dt)
    s = sensors()
    if s["P1 FL"] > 15 or s["P2 FR"] > 15:   # nothing within 15 mm = no desk below
        drive(0, 0)
        stopped = s
        break
run(800)
p, yaw, tilt = pose()
# front wheel contact is 66 mm ahead of the centre; robot faces -y, so it is at y - 0.066
wheel_y = p[1] - 0.066
bumper_y = p[1] - 0.107
log(f"edge test: stop on {stopped}; front wheel contact {wheel_y*1000:+.0f} mm from the edge (y=0), "
    f"outrigger tip {bumper_y*1000:+.0f} mm, z {p[2]*1000:.0f}, tilt {tilt:.1f}")
ok &= stopped is not None and wheel_y > 0.005 and abs(p[2] - 0.75) < 0.01
log(f"robot_check: {'ALL OK' if ok else 'PROBLEMS - see above'}")
OUT.close()
r.simulationQuit(0)
