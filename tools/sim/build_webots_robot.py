"""Generate the Webots robot PROTO (sim/webots/protos/FefRobot.proto) from the Fusion "robot" export.

Inputs
  data/sim/robot_geometry.json      user parameters, every body's bounding box (model mm: x forward, y left, z up,
                                     origin = chassis centre on the table) and the as-built arm joints
  data/sim/robot_meshes_index.json  which STL (sim/webots/protos/meshes/, model mm) belongs to which body

Kinematic tree (all joints at 0 = the Fusion build pose: upper arm vertical, forearm level):
  chassis ── 4 wheel hinges (M1 FL, M2 RL, M3 RR, M4 FR; + = roll forward)
          └─ base yaw hinge (+z, ±80°) ── arm1 ── shoulder hinge (+y) ── arm2 (upper arm outer stage)
               └─ "upper_extend" slider (+z along the upper arm, -0.10..0 m) ── arm2b (inner stage, elbow servo)
                     └─ elbow hinge (+y) ── arm3 (forearm outer stage)
               └─ "extend" slider (+x along the forearm, -0.14..0 m) ── arm3b (inner stage, wrist camera)
                     └─ wrist hinge (+y) ── arm4 (bracket + gripper, hanging down) ── jaw L / jaw R sliders
  Joint angle vs ik.py geometric angles:  base = -geo_base,  shoulder = 90° - geo_shoulder,  elbow = geo_elbow - 90°,
  wrist = -geo_wrist,  extend = (forearm length - 45 cm) in m,  upper_extend = (upper arm length - 40 cm) in m
  (D38/D39 long arm: L1 400 mm, L2 310-450 mm to the wrist pivot (telescoping), fingertips 121 mm below it)

Masses are ESTIMATES (D37-D39: carbon-fibre arm plates, 35/25 kg·cm shoulder/elbow servos, MG90S wrist and gripper
servos, Actuonix L16 linear servo, 1.23 kg steel counterweight + ballast box with 7 x 96 g plates). Sensor ranges are typical
datasheet values. The front camera is not in the Fusion model: its mount here is ASSUMED.

    python tools/sim/build_webots_robot.py
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GEOM = ROOT / "data" / "sim" / "robot_geometry.json"
INDEX = ROOT / "data" / "sim" / "robot_meshes_index.json"
OUT = ROOT / "sim" / "webots" / "protos" / "FefRobot.proto"

# ---------------------------------------------------------------- estimates (grams), by Fusion component
MASS_G = {
    "Deck 1": 120, "Deck 2": 60, "Motor brackets": 10, "P5 bracket": 8, "Front bumper": 40, "Standoffs": 3,
    "Wheels": 30, "Motors TT": 30, "Power bank": 400, "Buck1": 25, "PD trigger": 30, "Buck2": 40,
    "PCA9685": 10, "Raspberry Pi 5": 60, "Arduino UNO": 60, "Arm adapter": 40, "MG996R base servo": 55,
    "Wrist camera cradle": 15, "Edge sensors": 25, "Column sensor": 25, "Ultrasonic": 9, "Sensor outriggers": 15,
    # wheel and arm bodies, by body name (a stock TT wheel is ~30 g: tyre + hub)
    "Tyre": 18, "Hub": 12, "Shoulder horn cap": 2, "Elbow horn cap": 2,
    "Linear servo L16-100": 70, "Upper linear servo rod": 4, "Upper rod-end bridge": 4, "Inner upper plate": 14,
    "Turntable": 15, "Shoulder servo": 66, "Upper arm plate": 28, "Upper arm tie": 5, "Elbow servo": 60,
    "Forearm plate": 23, "Wrist servo": 14, "Linear servo L16": 74, "Linear servo rod": 10,
    "Linear servo rear clevis": 5, "Inner plate": 17, "Wrist servo cross plate": 2, "Rod-end bridge": 5, "Wrist horn": 1, "Wrist bracket": 4, "Gripper servo": 14,
    "Jaw carrier": 8, "Jaw": 6,
    # steel counterweight (7.85 g/cm3)
    "Upper block": 531, "Lower block": 597, "Top strip": 101,
    "Ballast plate": 96, "Ballast tray": 22, "Ballast lid": 5, "Ballast spacer": 4,   # D41: 7 plates loaded
    # enclosure (PETG volume x 1.27 g/cm3, plus its magnets): lid 42 cm3, panels 9-13 cm3, inserts 4-5 cm3
    "Enclosure lid": 58, "Lid vent grille": 5, "Skirt side": 17, "Skirt front": 12, "Skirt rear": 13, "Louvre": 6,
}
WHEEL_R, WHEEL_W = 0.0325, 0.026
TT_MAX_VEL, TT_MAX_TORQUE = 21.0, 0.15          # TT 1:48: ~200 rpm; 0.15 N·m (not the 0.08 stall): at 0.08 the skid-steer scrub stalls turns at ~50 deg/s
SERVO_MAX_VEL, SERVO_MAX_TORQUE = 6.2, 1.0      # MG996R (base): 0.17 s/60°, ~10 kg·cm
JOINT_TORQUE = {"base": 1.0, "shoulder": 3.4, "elbow": 2.4, "wrist": 0.2}   # N·m: 35 / 25 kg·cm class, MG90S
JOINT_VEL = {"base": 6.2, "shoulder": 4.4, "elbow": 4.4, "wrist": 8.7}      # rad/s: 0.24 s/60° (DS32xx), MG90S 0.12
SLIDE_TRAVEL, SLIDE_VEL, SLIDE_FORCE = 0.14, 0.032, 50.0   # Actuonix L16-140-35-6-R: 140 mm, 32 mm/s no load, 50 N
UPPER_TRAVEL = 0.10                                          # Actuonix L16-100-35-6-R: 100 mm, same speed / force
JAW_TRAVEL, JAW_FORCE, JAW_MASS = 0.012, 8.0, 0.04
STOP_MARGIN = 0.001   # hard stops 1 mm past each slider motor's range: a motor held against its own stop made ODE
                      # kick the joint off it every ~2 s (jaws snapped 10 mm inward with the gripper open, D42)   # each jaw slides in up to 12 mm (40 -> 16 mm gap)
FRONT_CAM_MM, FRONT_CAM_TILT_DEG = (99.0, 0.0, 132.0), 20.0   # ASSUMED mount: front edge of deck 2, tilted down

APPEAR = {
    "Plastic - Matte (White)": "PBRAppearance { baseColor 0.93 0.92 0.88 roughness 0.7 metalness 0 }",
    "Plastic - Matte (Yellow)": "PBRAppearance { baseColor 0.95 0.68 0.1 roughness 0.6 metalness 0 }",
    "Plastic - Matte (Black)": "PBRAppearance { baseColor 0.06 0.06 0.06 roughness 0.6 metalness 0 }",
    "Plastic - Glossy (Blue)": "PBRAppearance { baseColor 0.15 0.2 0.55 roughness 0.3 metalness 0 }",
    "Plastic - Glossy (Green)": "PBRAppearance { baseColor 0.2 0.55 0.25 roughness 0.3 metalness 0 }",
    "Paint - Enamel Glossy (Dark Grey)": "PBRAppearance { baseColor 0.2 0.2 0.21 roughness 0.3 metalness 0 }",
    "Plastic - Glossy (Yellow)": "PBRAppearance { baseColor 0.96 0.72 0.12 roughness 0.3 metalness 0 }",
    "FEF teal (matte)": "PBRAppearance { baseColor 0.055 0.55 0.55 roughness 0.6 metalness 0 }",
    "FEF charcoal (matte)": "PBRAppearance { baseColor 0.23 0.24 0.25 roughness 0.6 metalness 0 }",
    "Rubber - Soft": "PBRAppearance { baseColor 0.04 0.04 0.04 roughness 0.95 metalness 0 }",
    "Steel - Satin": "PBRAppearance { baseColor 0.6 0.6 0.6 roughness 0.35 metalness 1 }",
    "Aluminum - Satin": "PBRAppearance { baseColor 0.85 0.85 0.85 roughness 0.35 metalness 1 }",
}


def f(v):
    s = f"{v:.6f}".rstrip("0").rstrip(".")
    return s if s not in ("-0", "") else "0"


def vec(*vs):
    return " ".join(f(v) for v in vs)


def mass_of(comp, body):
    for k, g in MASS_G.items():
        if body.startswith(k):
            return g
    for k, g in MASS_G.items():
        if comp.startswith(k):
            return g
    return 5


def frame_of(comp, body):
    if comp.startswith("Arm 1"):
        return "arm1"
    if comp.startswith("Arm 2b"):
        return "arm2b"
    if comp.startswith("Arm 2"):
        return "arm2"
    if comp.startswith("Arm 3b") or comp.startswith("Wrist camera"):
        return "arm3b"
    if comp.startswith("Arm 3"):
        return "arm3"
    if comp.startswith("Arm 4"):
        return {"Jaw L": "jawL", "Jaw R": "jawR"}.get(body, "arm4")
    if comp.startswith("Wheels"):
        return "wheel"
    return "chassis"


def stl_min(fn):
    """Lowest corner (mm) of a binary STL in sim/webots/protos/meshes/."""
    import struct
    d = (OUT.parent / "meshes" / fn).read_bytes()
    n = struct.unpack_from("<I", d, 80)[0]
    lo = [float("inf")] * 3
    for i in range(n):
        v = struct.unpack_from("<9f", d, 84 + i * 50 + 12)
        for k in range(3):
            lo[k] = min(lo[k], v[k], v[k + 3], v[k + 6])
    return lo


def meshes(parts, origin_mm):
    """Visual meshes (model mm) shifted so the Solid's origin sits at origin_mm.

    A mesh whose STL extent does not match the body's assembled bounding box (Fusion exported it without its joint
    placement - the wrist camera cradle) is moved onto that box.
    """
    shapes = []
    for p in parts:
        sh = (f'Shape {{ appearance {APPEAR.get(p["appearance"], APPEAR["Steel - Satin"])} '
              f'geometry Mesh {{ url [ "meshes/{p["file"]}" ] }} castShadows TRUE }}')
        d = [a - b for a, b in zip(p["min"], stl_min(p["file"]))]
        if max(abs(v) for v in d) > 0.5:
            sh = f"Transform {{ translation {vec(*d)} children [ {sh} ] }}"
        shapes.append(sh)
    o = [-c / 1000 for c in origin_mm]
    return (f"Transform {{ translation {vec(*o)} scale 0.001 0.001 0.001 children [\n          "
            + "\n          ".join(shapes) + "\n        ] }")


def box(lo, hi, origin_mm):
    c = [((a + b) / 2 - o) / 1000 for a, b, o in zip(lo, hi, origin_mm)]
    s = [(b - a) / 1000 for a, b in zip(lo, hi)]
    return f"Pose {{ translation {vec(*c)} children [ Box {{ size {vec(*s)} }} ] }}"


def physics(parts, origin_mm):
    m = sum(p["mass_g"] for p in parts) / 1000
    com = [sum(p["mass_g"] * ((p["min"][i] + p["max"][i]) / 2 - origin_mm[i]) for p in parts)
           / 1000 / max(m * 1000, 1e-9) for i in range(3)]
    return f"Physics {{ density -1 mass {f(m)} centerOfMass [ {vec(*com)} ] }}", m


def main():
    g = json.loads(GEOM.read_text())
    idx = json.loads(INDEX.read_text())
    bodies = {(b["comp"], b["body"], i): b for i, b in enumerate(g["bodies"])}
    files = {}
    for e in idx:
        files.setdefault((e["comp"], e["body"]), []).append(e["file"])
    parts = {"chassis": [], "arm1": [], "arm2": [], "arm2b": [], "arm3": [], "arm3b": [], "arm4": [], "jawL": [], "jawR": [], "wheel": []}
    used = {}
    for (comp, body, _), b in bodies.items():
        if not b["visible"]:
            continue
        k = (comp, body)
        n = used.get(k, 0)
        used[k] = n + 1
        fl = files.get(k, [])
        if n >= len(fl):
            continue
        p = dict(b, file=fl[n], mass_g=mass_of(comp, body))
        parts[frame_of(comp, body)].append(p)

    J = {j["name"]: j for j in g["joints"]}
    base_o = J["Base (yaw)"]["origin"]                         # (62, 0, 162.9)
    sh_o = [J["Shoulder"]["origin"][0], 0.0, J["Shoulder"]["origin"][2]]
    el_o = [J["Elbow"]["origin"][0], 0.0, J["Elbow"]["origin"][2]]
    wr_o = [J["Wrist (pitch)"]["origin"][0], 0.0, J["Wrist (pitch)"]["origin"][2]]
    lim = J["Base (yaw)"].get("limits_deg") or [-80, 80]
    rel = lambda a, b: [(x - y) / 1000 for x, y in zip(a, b)]  # noqa: E731

    # chassis collision: decks, bumper, outriggers, power bank, adapter, base servo, enclosure
    ch_bound = [box(p["min"], p["max"], (0, 0, 0)) for p in parts["chassis"]
                if any(p["comp"].startswith(k) for k in ("Deck", "Front bumper", "Sensor outriggers", "Power bank",
                                                           "Arm adapter", "MG996R base servo", "Motors TT", "Enclosure"))]
    ch_phys, m_ch = physics(parts["chassis"], (0, 0, 0))

    # wheels (tyre + hub meshes per corner), motors M1 FL, M2 RL, M3 RR, M4 FR
    wheels = []
    names = {(1, 1): "M1 FL", (-1, 1): "M2 RL", (-1, -1): "M3 RR", (1, -1): "M4 FR"}
    corner = {}
    for w in parts["wheel"]:
        cx, cy = (w["min"][0] + w["max"][0]) / 2, (w["min"][1] + w["max"][1]) / 2
        corner.setdefault((1 if cx > 0 else -1, 1 if cy > 0 else -1), []).append(w)
    for key, ws in sorted(corner.items()):
        lo = [min(w["min"][i] for w in ws) for i in range(3)]
        hi = [max(w["max"][i] for w in ws) for i in range(3)]
        c = [(a + b) / 2 for a, b in zip(lo, hi)]
        w = {"mass_g": sum(p["mass_g"] for p in ws)}
        nm = names[key]
        tag = nm.split()[0]
        wheels.append(f"""      HingeJoint {{
        jointParameters HingeJointParameters {{ axis 0 1 0 anchor {vec(*[v / 1000 for v in c])} }}
        device [
          RotationalMotor {{ name "{tag}" maxVelocity {f(TT_MAX_VEL)} maxTorque {f(TT_MAX_TORQUE)} }}
          PositionSensor {{ name "{tag} sensor" }}
        ]
        endPoint Solid {{
          translation {vec(*[v / 1000 for v in c])}
          name "wheel {nm}"
          contactMaterial "wheel"
          children [
        {meshes(ws, c)}
          ]
          boundingObject Pose {{ rotation 1 0 0 1.5708 children [ Cylinder {{ height {f(WHEEL_W)} radius {f(WHEEL_R)} subdivision 32 }} ] }}
          physics Physics {{ density -1 mass {f(w["mass_g"] / 1000 + 0.0)} }}
        }}
      }}""")

    # sensors on the chassis
    sens = []
    for comp_prefix, label in (("Edge sensors", None),):
        for p in parts["chassis"]:
            if p["comp"].startswith(comp_prefix):
                cx, cy = (p["min"][0] + p["max"][0]) / 2, (p["min"][1] + p["max"][1]) / 2
                pos = {(1, 1): "P1 FL", (1, -1): "P2 FR", (-1, 1): "P3 RL", (-1, -1): "P4 RR"}[
                    (1 if cx > 0 else -1, 1 if cy > 0 else -1)]
                sens.append(f'      DistanceSensor {{ translation {vec(cx / 1000, cy / 1000, p["min"][2] / 1000)} '
                            f'rotation 0 1 0 1.5708 name "{pos}" type "generic" '
                            f'lookupTable [ 0 0 0, 0.02 20 0 ] numberOfRays 1 }}')
    p5 = [p for p in parts["chassis"] if p["comp"].startswith("Column sensor")][0]
    sens.append(f'      DistanceSensor {{ translation {vec(p5["max"][0] / 1000, 0, (p5["min"][2] + p5["max"][2]) / 2000)} '
                f'name "P5 COL" type "generic" lookupTable [ 0 0 0, 0.02 20 0 ] }}')
    us = [p for p in parts["chassis"] if p["comp"].startswith("Ultrasonic")][0]
    sens.append(f'      DistanceSensor {{ translation {vec(us["max"][0] / 1000, 0, (us["min"][2] + us["max"][2]) / 2000)} '
                f'name "HC-SR04" type "sonar" lookupTable [ 0.02 2 0, 4 400 0 ] aperture 0.26 numberOfRays 5 }}')
    import math
    t = math.radians(FRONT_CAM_TILT_DEG)
    sens.append(f'      Camera {{ translation {vec(*[v / 1000 for v in FRONT_CAM_MM])} rotation 0 1 0 {f(t)} '
                f'name "cam front" width 640 height 480 fieldOfView 1.0472 near 0.01 '
                f'children [ Pose {{ translation -0.004 0 0 children [ Shape {{ appearance {APPEAR["Plastic - Matte (Black)"]} '
                f'geometry Box {{ size 0.008 0.024 0.024 }} }} ] }} ] }}')

    # arm chain
    a1_phys, _ = physics(parts["arm1"], base_o)
    a2_phys, _ = physics(parts["arm2"], sh_o)
    a2b_phys, _ = physics(parts["arm2b"], el_o)
    a3_phys, _ = physics(parts["arm3"], el_o)
    a3b_phys, _ = physics(parts["arm3b"], wr_o)
    a4_phys, _ = physics(parts["arm4"] + parts["jawL"] + parts["jawR"], wr_o)
    a1_b = "\n".join(box(p["min"], p["max"], base_o) for p in parts["arm1"])
    a2_b = "\n".join(box(p["min"], p["max"], sh_o) for p in parts["arm2"])
    a2b_b = "\n".join(box(p["min"], p["max"], el_o) for p in parts["arm2b"] if p["body"] != "Upper linear servo rod")
    a3_b = "\n".join(box(p["min"], p["max"], el_o) for p in parts["arm3"])
    a3b_b = "\n".join(box(p["min"], p["max"], wr_o) for p in parts["arm3b"] if p["body"] != "Linear servo rod")
    a4_b = "\n".join(box(p["min"], p["max"], wr_o) for p in parts["arm4"])
    cradle = [p for p in parts["arm3b"] if p["comp"].startswith("Wrist camera")][0]
    wc = [((cradle["min"][0] + cradle["max"][0]) / 2 - wr_o[0]) / 1000, 0, (cradle["min"][2] - wr_o[2]) / 1000 - 0.002]

    def jaw(side, p):
        ax = "0 -1 0" if side == "L" else "0 1 0"
        c = [(a + b) / 2 for a, b in zip(p["min"], p["max"])]          # jaw frame at the jaw's own centre
        return f"""                    SliderJoint {{
                      jointParameters JointParameters {{ axis {ax} minStop {f(-STOP_MARGIN)} maxStop {f(JAW_TRAVEL + STOP_MARGIN)} dampingConstant 2 }}
                      device [
                        LinearMotor {{ name "jaw {side}" maxVelocity 0.03 maxForce {f(JAW_FORCE)} minPosition 0 maxPosition {f(JAW_TRAVEL)} }}
                        PositionSensor {{ name "jaw {side} sensor" }}
                      ]
                      endPoint DEF JAW_{side} Solid {{
                        translation {vec(*rel(c, wr_o))}
                        name "jaw {side}"
                        contactMaterial "gripper"
                        children [
                      {meshes([p], c)}
                        ]
                        boundingObject {box(p["min"], p["max"], c)}
                        physics Physics {{ density -1 mass {f(JAW_MASS)} centerOfMass [ 0 0 0 ] }}
                      }}
                    }}"""

    arm = f"""      HingeJoint {{
        jointParameters HingeJointParameters {{ axis 0 0 1 anchor {vec(*[v / 1000 for v in base_o])} minStop {f(math.radians(lim[0]))} maxStop {f(math.radians(lim[1]))} }}
        device [
          RotationalMotor {{ name "base" maxVelocity {f(JOINT_VEL["base"])} maxTorque {f(JOINT_TORQUE["base"])} minPosition {f(math.radians(lim[0]))} maxPosition {f(math.radians(lim[1]))} }}
          PositionSensor {{ name "base sensor" }}
        ]
        endPoint Solid {{
          translation {vec(*[v / 1000 for v in base_o])}
          name "arm1 turntable"
          children [
        {meshes(parts["arm1"], base_o)}
            HingeJoint {{
              jointParameters HingeJointParameters {{ axis 0 1 0 anchor {vec(*rel(sh_o, base_o))} }}
              device [
                RotationalMotor {{ name "shoulder" maxVelocity {f(JOINT_VEL["shoulder"])} maxTorque {f(JOINT_TORQUE["shoulder"])} }}
                PositionSensor {{ name "shoulder sensor" }}
              ]
              endPoint Solid {{
                translation {vec(*rel(sh_o, base_o))}
                name "arm2 upper arm"
                children [
              {meshes(parts["arm2"], sh_o)}
                  SliderJoint {{
                    jointParameters JointParameters {{ axis 0 0 1 minStop {f(-UPPER_TRAVEL - STOP_MARGIN)} maxStop {f(STOP_MARGIN)} dampingConstant 5 }}
                    device [
                      LinearMotor {{ name "upper_extend" maxVelocity {f(SLIDE_VEL)} maxForce {f(SLIDE_FORCE)} minPosition {f(-UPPER_TRAVEL)} maxPosition 0 }}
                      PositionSensor {{ name "upper_extend sensor" }}
                    ]
                    endPoint Solid {{
                      translation {vec(*rel(el_o, sh_o))}
                      name "arm2b upper arm inner stage"
                      children [
                  {meshes(parts["arm2b"], el_o)}
                  HingeJoint {{
                    jointParameters HingeJointParameters {{ axis 0 1 0 anchor 0 0 0 }}
                    device [
                      RotationalMotor {{ name "elbow" maxVelocity {f(JOINT_VEL["elbow"])} maxTorque {f(JOINT_TORQUE["elbow"])} }}
                      PositionSensor {{ name "elbow sensor" }}
                    ]
                    endPoint Solid {{
                      translation 0 0 0
                      name "arm3 forearm"
                      children [
                    {meshes(parts["arm3"], el_o)}
                    SliderJoint {{
                      jointParameters JointParameters {{ axis 1 0 0 minStop {f(-SLIDE_TRAVEL - STOP_MARGIN)} maxStop {f(STOP_MARGIN)} dampingConstant 5 }}
                      device [
                        LinearMotor {{ name "extend" maxVelocity {f(SLIDE_VEL)} maxForce {f(SLIDE_FORCE)} minPosition {f(-SLIDE_TRAVEL)} maxPosition 0 }}
                        PositionSensor {{ name "extend sensor" }}
                      ]
                      endPoint Solid {{
                        translation {vec(*rel(wr_o, el_o))}
                        name "arm3b forearm inner stage"
                        children [
                    {meshes(parts["arm3b"], wr_o)}
                    Camera {{ translation {vec(*wc)} rotation 0 1 0 1.5708 name "cam wrist" width 640 height 480 fieldOfView 1.0472 near 0.01 }}
                    HingeJoint {{
                      jointParameters HingeJointParameters {{ axis 0 1 0 anchor 0 0 0 }}
                      device [
                        RotationalMotor {{ name "wrist" maxVelocity {f(JOINT_VEL["wrist"])} maxTorque {f(JOINT_TORQUE["wrist"])} }}
                        PositionSensor {{ name "wrist sensor" }}
                      ]
                      endPoint Solid {{
                        translation 0 0 0
                        name "arm4 wrist gripper"
                        children [
                      {meshes(parts["arm4"], wr_o)}
{jaw("L", parts["jawL"][0])}
{jaw("R", parts["jawR"][0])}
                        ]
                        boundingObject Group {{ children [
                          {a4_b}
                        ] }}
                        physics {a4_phys}
                      }}
                    }}
                        ]
                        boundingObject Group {{ children [
                          {a3b_b}
                        ] }}
                        physics {a3b_phys}
                      }}
                    }}
                      ]
                      boundingObject Group {{ children [
                        {a3_b}
                      ] }}
                      physics {a3_phys}
                    }}
                  }}
                      ]
                      boundingObject Group {{ children [
                        {a2b_b}
                      ] }}
                      physics {a2b_phys}
                    }}
                  }}
                ]
                boundingObject Group {{ children [
                  {a2_b}
                ] }}
                physics {a2_phys}
              }}
            }}
          ]
          boundingObject Group {{ children [
            {a1_b}
          ] }}
          physics {a1_phys}
        }}
      }}"""

    total = sum(p["mass_g"] for k in parts for p in parts[k])
    proto = f"""#VRML_SIM R2027a utf8
# license: project-internal (FEF-AI 4SD)
# keywords: robot/wheeled, robot/arm
# The FEF-AI 4SD vial-sorting robot: 4WD skid-steer chassis (TT motors), long arm (base, shoulder, elbow, telescoping
# forearm, wrist pitch) with a two-jaw gripper that hangs straight down, a steel counterweight,
# front + wrist cameras, P1-P4 edge sensors (down), P5 column sensor (forward) and an HC-SR04.
# GENERATED by tools/sim/build_webots_robot.py from the Fusion "robot" export - do not edit by hand.
# Frame: x forward, y left, z up; origin = chassis centre on the ground. Estimated total mass {total / 1000:.2f} kg.

PROTO FefRobot [
  field SFVec3f    translation     0 0 0
  field SFRotation rotation        0 0 1 0
  field SFString   name            "FEF robot"
  field SFString   controller      "<none>"
  field MFString   controllerArgs  []
  field SFString   customData      ""
  field SFBool     supervisor      FALSE
  field SFBool     synchronization TRUE
]
{{
  Robot {{
    translation IS translation
    rotation IS rotation
    name IS name
    model "FEF-AI 4SD robot"
    controller IS controller
    controllerArgs IS controllerArgs
    customData IS customData
    supervisor IS supervisor
    synchronization IS synchronization
    children [
      {meshes(parts["chassis"], (0, 0, 0))}
{chr(10).join(wheels)}
{chr(10).join(sens)}
{arm}
    ]
    boundingObject Group {{ children [
      {chr(10) + "      ".join(ch_bound)}
    ] }}
    physics {ch_phys}
  }}
}}
"""
    OUT.write_text(proto)
    print(f"wrote {OUT.relative_to(ROOT)}: chassis {len(parts['chassis'])} parts ({m_ch:.2f} kg), "
          f"{len(parts['wheel'])} wheels, arm {len(parts['arm1'])}/{len(parts['arm2'])}/{len(parts['arm2b'])}/{len(parts['arm3'])}/{len(parts['arm3b'])}/{len(parts['arm4'])} parts, "
          f"jaws {len(parts['jawL'])}+{len(parts['jawR'])}; total {total / 1000:.2f} kg")


if __name__ == "__main__":
    main()
