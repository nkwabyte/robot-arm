"""Generate the Webots workbench world from the Fusion "Workbench" export.

Input : data/sim/workbench_geometry.json  (user parameters + every body's bounding box, model coords in mm:
        x right, y from the desk front edge toward the radiator, z up, origin = desk front-edge centre on the floor)
Output: sim/webots/worlds/workbench.wbt   (Webots ENU: same axes, metres)

The desk top and the raised vial plate keep their exact outline (cut-out round the radiator column); the spot map
is mapped onto the plate's top face; the vials are free physics bodies at their Fusion positions.

    python tools/sim/build_webots_world.py
"""
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GEOM = ROOT / "data" / "sim" / "workbench_geometry.json"
OUT = ROOT / "sim" / "webots" / "worlds" / "workbench.wbt"

VIAL_MASS_KG = 0.036          # glass ~17 g + 14 mL liquid + cap ~5 g (ASSUMED until weighed)
VIAL_FRICTION = 0.6           # glass on brushed steel (ASSUMED)
ARC_STEPS = 48                # segments on the half circle round the column
WHEEL_MU = 0.7                # wheel rubber on the desk (asymmetric friction on the wheel cylinders stopped all turning)
WHEEL_FDS = 0.02              # force-dependent slip, m/s per N: rubber creeps under side load. Without it ODE's friction
                              # pyramid made skid-steer turns flip between 65 and 88 deg/s as the arm moved the CoM
ROBOT_START = (0.0, 0.45, 0.75, 1.5708)   # x, y, z (on the desk top), heading: facing the vials (+y)


def f(v):
    return f"{v:.5f}".rstrip("0").rstrip(".") if abs(v) > 1e-9 else "0"


def vec(*vs):
    return " ".join(f(v) for v in vs)


def load():
    g = json.loads(GEOM.read_text())
    p = {k: v["mm"] / 1000.0 for k, v in g["params"].items() if isinstance(v.get("mm"), (int, float))}
    bodies = g["bodies"]
    return p, bodies


def notch_outline(x0, x1, y0, y1, cy, r):
    """Rectangle x0..x1, y0..y1 whose back edge (y1) has a half-disc notch of radius r centred at (0, cy=y1)."""
    pts = [(x0, y0), (x1, y0), (x1, y1), (r, y1)]
    for i in range(1, ARC_STEPS):
        a = math.pi * i / ARC_STEPS                        # 0..pi, going from +x round the front of the column
        pts.append((r * math.cos(a), cy - r * math.sin(a)))
    pts += [(-r, y1), (x0, y1)]
    return pts


def strips(x0, x1, y0, cy, r):
    """Convex vertical strips covering the notched rectangle (for the top face and the collision boxes)."""
    xs = sorted({x0, x1, -r, r} | {r * math.cos(math.pi * i / ARC_STEPS) for i in range(ARC_STEPS + 1)})
    xs = [x for x in xs if x0 <= x <= x1]

    def ytop(x):
        return cy if abs(x) >= r - 1e-9 else cy - math.sqrt(max(r * r - x * x, 0.0))
    return [(a, b, ytop(a), ytop(b)) for a, b in zip(xs, xs[1:]) if b - a > 1e-6], ytop


def slab_shape(name, outline, strip_list, y0, z0, z1, appearance, uv=None):
    """IndexedFaceSet slab: top built from strips, bottom same, sides from the outline."""
    coords, idx, tex, tidx = [], [], [], []

    def add(x, y, z):
        coords.append((x, y, z))
        if uv:
            tex.append(uv(x, y))
        return len(coords) - 1
    for a, b, ya, yb in strip_list:                      # top (CCW from above) and bottom (CW from above)
        for z, up in ((z1, True), (z0, False)):
            q = [add(a, y0, z), add(b, y0, z), add(b, yb, z), add(a, ya, z)]
            if not up:
                q = q[::-1]
            idx.append(q)
    n = len(outline)                                     # outline is CCW seen from above
    for i in range(n):
        (xa, ya), (xb, yb) = outline[i], outline[(i + 1) % n]
        q = [add(xa, ya, z0), add(xb, yb, z0), add(xb, yb, z1), add(xa, ya, z1)]
        idx.append(q)
    s = f"""      Shape {{
        appearance {appearance}
        geometry IndexedFaceSet {{
          coord Coordinate {{ point [ {", ".join(vec(*c) for c in coords)} ] }}
"""
    if uv:
        s += f"""          texCoord TextureCoordinate {{ point [ {", ".join(vec(*t) for t in tex)} ] }}
"""
        tidx = idx
        s += f"""          texCoordIndex [ {" ".join(" ".join(map(str, q)) + " -1" for q in tidx)} ]
"""
    s += f"""          coordIndex [ {" ".join(" ".join(map(str, q)) + " -1" for q in idx)} ]
          creaseAngle 0.2
        }}
      }}
"""
    return s


def slab_bounds(strip_list, y0, z0, z1):
    """Conservative collision boxes that never cover the notch: one seamless box from the front edge to the bottom
    of the notch, then one box per strip beside/around it. The strips overlap by 0.2 mm so a distance-sensor ray
    can't slip through a seam (it did: false table-edge stops in the middle of the desk)."""
    xa, xb = strip_list[0][0], strip_list[-1][1]
    ymin = min(min(ya, yb) for _, _, ya, yb in strip_list)
    out = [f"        Pose {{ translation {vec((xa + xb) / 2, (y0 + ymin) / 2, (z0 + z1) / 2)} "
           f"children [ Box {{ size {vec(xb - xa, ymin - y0, z1 - z0)} }} ] }}"]
    ov = 0.0002
    for a, b, ya, yb in strip_list:
        yt = min(ya, yb)
        if yt - ymin < 1e-6:
            continue
        a2, b2 = max(xa, a - ov), min(xb, b + ov)
        ya2 = ymin - ov
        out.append(f"        Pose {{ translation {vec((a2 + b2) / 2, (ya2 + yt) / 2, (z0 + z1) / 2)} "
                   f"children [ Box {{ size {vec(b2 - a2, yt - ya2, z1 - z0)} }} ] }}")
    return "\n".join(out)


PAINT_BLACK = "PBRAppearance { baseColor 0.05 0.05 0.05 roughness 0.35 metalness 0 }"
OAK = "PBRAppearance { baseColor 0.62 0.45 0.27 roughness 0.75 metalness 0 }"
CAST_STEEL = ('PBRAppearance { baseColor 1 1 1 roughness 0.55 metalness 0.6 '
              'baseColorMap ImageTexture { url [ "textures/spot_map.jpg" ] filtering 4 } }')
STAINLESS = "PBRAppearance { baseColor 0.78 0.78 0.77 roughness 0.25 metalness 1 }"
GALV = "PBRAppearance { baseColor 0.72 0.73 0.72 roughness 0.5 metalness 1 }"
ROD = "PBRAppearance { baseColor 0.7 0.7 0.7 roughness 0.3 metalness 1 }"
GLASS = "PBRAppearance { baseColor 0.95 0.98 1 transparency 0.82 roughness 0.04 metalness 0 }"
LIQUID = "PBRAppearance { baseColor 0.75 0.88 0.95 transparency 0.55 roughness 0.1 metalness 0 }"
CAP = "PBRAppearance { baseColor 0.03 0.03 0.03 roughness 0.25 metalness 0 }"
LABEL_WHITE = "PBRAppearance { baseColor 0.98 0.98 0.97 roughness 0.8 metalness 0 }"


def brushed_top():
    return ("BrushedAluminium { colorOverride 0.92 0.92 0.92 "
            "textureTransform TextureTransform { scale 4 4 } IBLStrength 1.2 }")


def box_solid(name, lo, hi, appearance, bound=True):
    c = [(a + b) / 2 for a, b in zip(lo, hi)]
    s = [b - a for a, b in zip(lo, hi)]
    shape = f"Shape {{ appearance {appearance} geometry Box {{ size {vec(*s)} }} }}"
    return (f"    Solid {{ translation {vec(*c)} name \"{name}\" children [ {shape} ]"
            + (f" boundingObject Box {{ size {vec(*s)} }}" if bound else "") + " }")


def cyl_solid(name, cx, cy, z0, z1, r, appearance):
    shape = f"Shape {{ appearance {appearance} geometry Cylinder {{ height {f(z1 - z0)} radius {f(r)} subdivision 48 }} }}"
    return (f"    Solid {{ translation {vec(cx, cy, (z0 + z1) / 2)} name \"{name}\" children [ {shape} ] "
            f"boundingObject Cylinder {{ height {f(z1 - z0)} radius {f(r)} }} }}")


def label_patch(n, r, z0, z1, width):
    """Curved label facing -y (the desk front), textured with the number."""
    half = width / 2 / r
    segs = 10
    pts, tex, idx = [], [], []
    for i in range(segs + 1):
        th = -half + 2 * half * i / segs
        x, y = r * math.sin(th), -r * math.cos(th)
        u = i / segs
        pts += [(x, y, z0), (x, y, z1)]
        tex += [(u, 0), (u, 1)]
    for i in range(segs):
        a, b = 2 * i, 2 * (i + 1)
        idx.append([a, b, b + 1, a + 1])
    return (f"Shape {{ appearance PBRAppearance {{ baseColor 1 1 1 roughness 0.8 metalness 0 "
            f"baseColorMap ImageTexture {{ url [ \"textures/vial_label_{n}.png\" ] }} }} "
            f"geometry IndexedFaceSet {{ coord Coordinate {{ point [ {', '.join(vec(*p) for p in pts)} ] }} "
            f"texCoord TextureCoordinate {{ point [ {', '.join(vec(*t) for t in tex)} ] }} "
            f"coordIndex [ {' '.join(' '.join(map(str, q)) + ' -1' for q in idx)} ] "
            f"texCoordIndex [ {' '.join(' '.join(map(str, q)) + ' -1' for q in idx)} ] creaseAngle 1 }} }}")


def vial(n, x, y, z, p):
    r = p["vial_d"] / 2
    gh, ch, cr = p["vial_glass_h"], p["vial_cap_h"], p["vial_cap_d"] / 2
    ri, bt, fh = r - p["vial_wall"], p["vial_base_t"], p["vial_fill_h"]
    lz, lh, lt = p.get("vial_label_z", 0.009), p.get("vial_label_h", 0.014), p.get("vial_label_t", 0.0002)
    h = gh + ch
    kids = [
        f"Pose {{ translation 0 0 {f(gh / 2)} children [ Shape {{ appearance {GLASS} geometry Cylinder {{ height {f(gh)} radius {f(r)} subdivision 32 }} }} ] }}",
        f"Pose {{ translation 0 0 {f((bt + fh) / 2)} children [ Shape {{ appearance {LIQUID} geometry Cylinder {{ height {f(fh - bt)} radius {f(ri)} subdivision 32 }} }} ] }}",
        f"Pose {{ translation 0 0 {f(gh + ch / 2)} children [ Shape {{ appearance {CAP} geometry Cylinder {{ height {f(ch)} radius {f(cr)} subdivision 32 }} }} ] }}",
        f"Pose {{ translation 0 0 {f(lz + lh / 2)} children [ Shape {{ appearance {LABEL_WHITE} geometry Cylinder {{ height {f(lh)} radius {f(r + lt)} subdivision 32 }} }} ] }}",
        label_patch(n, r + lt + 0.0002, lz + (lh - 0.0124) / 2, lz + (lh + 0.0124) / 2, 0.018),
    ]
    return (f"    DEF VIAL_{n} Solid {{\n      translation {vec(x, y, z + 0.0005)}\n      name \"vial {n}\"\n"
            f"      model \"vial\"\n      description \"sample vial number {n}\"\n      recognitionColors [ 0.98 0.98 0.97 ]\n"
            f"      contactMaterial \"vial\"\n      children [\n        " + "\n        ".join(kids) + "\n      ]\n"
            f"      boundingObject Pose {{ translation 0 0 {f(h / 2)} children [ Cylinder {{ height {f(h)} radius {f(r)} }} ] }}\n"
            f"      physics Physics {{ density -1 mass {f(VIAL_MASS_KG)} centerOfMass [ 0 0 {f(0.026)} ] }}\n    }}")


def look_at(eye, target):
    """Webots Viewpoint (FLU: x forward, z up) -> axis-angle orientation."""
    fx = [t - e for t, e in zip(target, eye)]
    n = math.sqrt(sum(c * c for c in fx)); fx = [c / n for c in fx]
    up = [0, 0, 1]
    yl = [up[1] * fx[2] - up[2] * fx[1], up[2] * fx[0] - up[0] * fx[2], up[0] * fx[1] - up[1] * fx[0]]
    n = math.sqrt(sum(c * c for c in yl)); yl = [c / n for c in yl]
    zu = [fx[1] * yl[2] - fx[2] * yl[1], fx[2] * yl[0] - fx[0] * yl[2], fx[0] * yl[1] - fx[1] * yl[0]]
    m = [[fx[0], yl[0], zu[0]], [fx[1], yl[1], zu[1]], [fx[2], yl[2], zu[2]]]
    ang = math.acos(max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1) / 2)))
    if ang < 1e-6:
        return (0, 0, 1, 0)
    ax = [m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1]]
    n = math.sqrt(sum(c * c for c in ax))
    if n < 1e-9:  # 180 degrees
        d = [math.sqrt(max((m[i][i] + 1) / 2, 0)) for i in range(3)]
        return (*d, ang)
    return (ax[0] / n, ax[1] / n, ax[2] / n, ang)


def main():
    p, bodies = load()
    mm = lambda v: [c / 1000.0 for c in v]  # noqa: E731
    B = {(b["comp"], b["body"]): b for b in bodies}
    wb_l, wb_h, top_t = p["wb_l"], p["wb_h"], p["wb_top_t"]
    cy, rn = p["col_y"], p["col_r"] + p["col_gap"]
    tube = p["wb_tube"]

    # desk top: x -wb_l/2..wb_l/2, y 0..col_y, notch round the column
    dt_out = notch_outline(-wb_l / 2, wb_l / 2, 0.0, cy, cy, rn)
    dt_strips, _ = strips(-wb_l / 2, wb_l / 2, 0.0, cy, rn)
    desk_shape = slab_shape("desk top", dt_out, dt_strips, 0.0, wb_h - top_t, wb_h, brushed_top(),
                            uv=lambda x, y: (x / 0.5, y / 0.5))
    # raised vial plate
    vp_l, vp_w, vp_t, vp_gap = p["vp_l"], p["vp_w"], p["vp_t"], p["vp_gap"]
    vy0 = cy - vp_w
    vz0 = wb_h + vp_gap
    vp_out = notch_outline(-vp_l / 2, vp_l / 2, vy0, cy, cy, rn)
    vp_strips, _ = strips(-vp_l / 2, vp_l / 2, vy0, cy, rn)
    plate_shape = slab_shape("vial plate", vp_out, vp_strips, vy0, vz0, vz0 + vp_t, CAST_STEEL,
                             uv=lambda x, y: ((x + vp_l / 2) / vp_l, (y - vy0) / vp_w))

    parts = []
    parts.append("    DEF DESK_TOP Solid {\n      name \"desk top\"\n      contactMaterial \"desk\"\n      children [\n"
                 + desk_shape + "      ]\n      boundingObject Group { children [\n"
                 + slab_bounds(dt_strips, 0.0, wb_h - top_t, wb_h) + "\n      ] }\n    }")
    parts.append("    DEF VIAL_PLATE Solid {\n      name \"raised vial plate\"\n      contactMaterial \"desk\"\n      children [\n"
                 + plate_shape + "      ]\n      boundingObject Group { children [\n"
                 + slab_bounds(vp_strips, vy0, vz0, vz0 + vp_t) + "\n      ] }\n    }")

    # desk frame (black steel tube), shelf, rods, radiator
    for (comp, body), b in B.items():
        lo, hi = mm(b["min"]), mm(b["max"])
        if comp.startswith("Desk frame") and body.startswith("Leg"):
            parts.append(box_solid(body.lower(), lo, hi, PAINT_BLACK))
        elif comp.startswith("Desk frame") and "rails" in body:
            z0, z1 = lo[2], hi[2]
            x0, x1, y0, y1 = lo[0], hi[0], lo[1], hi[1]
            nm = body.lower()
            parts.append(box_solid(nm + " front", [x0, y0, z0], [x1, y0 + tube, z1], PAINT_BLACK))
            parts.append(box_solid(nm + " back", [x0, y1 - tube, z0], [x1, y1, z1], PAINT_BLACK))
            parts.append(box_solid(nm + " left", [x0, y0 + tube, z0], [x0 + tube, y1 - tube, z1], PAINT_BLACK))
            parts.append(box_solid(nm + " right", [x1 - tube, y0 + tube, z0], [x1, y1 - tube, z1], PAINT_BLACK))
        elif comp.startswith("Shelf"):
            parts.append(box_solid("shelf", lo, hi, OAK))
        elif comp.startswith("Vial plate") and body.startswith("Rod"):
            parts.append(cyl_solid(body.lower(), (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2], hi[2],
                                   (hi[0] - lo[0]) / 2, ROD))
        elif comp.startswith("Radiator"):
            parts.append(cyl_solid(body.lower(), (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2], hi[2],
                                   (hi[0] - lo[0]) / 2, STAINLESS if "base" in body else GALV))

    vials = []
    for (comp, body), b in sorted(B.items(), key=lambda kv: (len(kv[0][0]), kv[0][0])):
        m = re.fullmatch(r"Vial (\d+)", comp)
        if m and body == "Glass":
            lo, hi = mm(b["min"]), mm(b["max"])
            vials.append(vial(int(m.group(1)), (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2], p))

    eye, target = (0.95, 0.35, 1.55), (0.0, 1.75, 0.76)
    ori = look_at(eye, target)
    world = f"""#VRML_SIM R2027a utf8
# Generated by tools/sim/build_webots_world.py from data/sim/workbench_geometry.json (Fusion "Workbench").
# Do not edit by hand: change the Fusion parameters, re-export and re-run the generator.
# Axes: x right, y from the desk front edge toward the radiator, z up; origin = desk front-edge centre on the floor.

EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/objects/floors/protos/Floor.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/appearances/protos/BrushedAluminium.proto"
EXTERNPROTO "../protos/FefRobot.proto"

WorldInfo {{
  info [ "FEF-AI 4SD vial-sorting workbench (dimensions ASSUMED until measured in the lab)" ]
  title "FEF workbench"
  basicTimeStep 8
  contactProperties [
    ContactProperties {{ material1 "vial" material2 "desk" coulombFriction [ {VIAL_FRICTION} ] bounce 0.05 softCFM 0.0001 }}
    ContactProperties {{ material1 "vial" material2 "vial" coulombFriction [ 0.4 ] bounce 0.05 }}
    ContactProperties {{ material1 "wheel" material2 "desk" coulombFriction [ {WHEEL_MU} ] bounce 0 softCFM 0.00001 forceDependentSlip [ {WHEEL_FDS} ] }}
    ContactProperties {{ material1 "gripper" material2 "vial" coulombFriction [ 1.2 ] bounce 0 softCFM 0.0001 }}
  ]
}}
Viewpoint {{
  orientation {vec(*ori)}
  position {vec(*eye)}
  fieldOfView 0.9
  near 0.02
}}
TexturedBackground {{ texture "empty_office" luminosity 1 }}
TexturedBackgroundLight {{ texture "empty_office" luminosity 1 }}
Floor {{ size 8 8 }}
DEF WORKBENCH Group {{
  children [
{chr(10).join(parts)}
  ]
}}
DEF ROBOT FefRobot {{
  translation {vec(*ROBOT_START[:3])}
  rotation 0 0 1 {f(ROBOT_START[3])}
  controller "fef_robot"
  supervisor TRUE
}}
DEF VIALS Group {{
  children [
{chr(10).join(vials)}
  ]
}}
"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(world)
    print(f"wrote {OUT.relative_to(ROOT)}: {len(parts)} workbench solids, {len(vials)} vials")


if __name__ == "__main__":
    main()
