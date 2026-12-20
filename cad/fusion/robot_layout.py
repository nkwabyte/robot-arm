"""FEF-AI 4SD robot - layout + detailed lower deck (Fusion 360 script).

History: v0 original motors; v1 four identical TT motors (D19); v2 detailed lower deck;
v3 print-ready: motor walls and the P5 tab are separate bolt-on brackets, so the deck prints flat;
v4 detailed upper deck (deck 2): Pi 5 + UNO bosses, arm bolt circle, 6 standoffs (2 added beside the arm);
v5 arm adapter (base-servo pocket) + wrist camera cradle; board bosses now blind pilot holes; bucks/PCA moved clear of
the arm bolts;
v6 front bumper: guards the front wheels, P5 senses the column through a 1.2 mm skin;
v7 edge sensors P1-P4 moved OUTSIDE the wheels on four bolt-on corner outriggers (a wheel could reach a side edge
before an inboard sensor): deck-1 sensor bosses and M12 holes removed, 8 M3 outrigger bolt holes added.

Since v7 the outriggers ("Sensor outriggers x4") and the PSB holder are sketch-based parametric features built directly
in the Fusion design (user parameters outr_* / psbh_*), not by this script; this script still holds the base layout.
If you re-run it, re-create those two from HARDWARE_BUILD.md §14 / §15.4.

Run in Fusion (Utilities > Scripts and Add-Ins, or via the Fusion MCP connector). Creates a NEW unsaved design with
the detailed lower deck, a plain upper deck and placeholder boxes for every part, so the arrangement can be checked before any part is
detailed. Every size is an ASSUMPTION until measured - see the DIM table and docs/HARDWARE_BUILD.md §14.
Set EXPORT_DIR to write the STL print files (cad/stl) after building.

Axes: X forward, Y left, Z up; origin on the table under the centre of the chassis. Units in the table: mm.
"""
import adsk.core
import adsk.fusion

DIM = {
    # chassis
    "plate_l": 200, "plate_w": 100, "plate_t": 4,
    "deck1_z": 52,          # bottom of the lower deck (above the TT gearboxes)
    "deck2_z": 110,         # bottom of the upper deck (room for PCA9685 + 8 A buck hung under it)
    # wheels (TT-style 65 x 26 assumed for all four)
    "wheel_d": 65, "wheel_w": 26, "wheel_gap": 4,
    "axle_x": 66,           # front axle at +axle_x, rear at -axle_x (symmetric wheelbase 132 mm)
    # TT gear motors (ASSUMED 70 x 22.5 x 37, axle 11 mm from the gearbox end, 18.5 mm above its base)
    "tt_l": 70, "tt_w": 22.5, "tt_h": 37, "tt_axle_from_end": 11, "tt_axle_h": 18.5,
    # parts
    "bank_l": 137, "bank_w": 70, "bank_h": 28.6, "bank_cx": -7,     # clear of the rear sensor bosses
    "pi_l": 56, "pi_w": 85, "pi_h": 20,
    "uno_l": 53, "uno_w": 69, "uno_h": 30,
    "pca_l": 62, "pca_w": 25, "pca_h": 15,
    "buck_l": 21, "buck_w": 43, "buck_h": 14,          # Buck1 / Buck3 (LM2596-class)
    "buck8a_l": 60, "buck8a_w": 51, "buck8a_h": 22,    # Buck2 (servo 6 V, >= 8 A)
    "arm_base_d": 80, "arm_base_h": 45, "arm_cx": 62,
    "prox_d": 12, "prox_len": 55, "prox_gap": 2,       # M12 sensor, face 2 mm above the plate
    "prox_x": 91, "prox_y": 95,       # v7: on the corner outriggers, 25 mm ahead/behind the wheel contact, 15 mm outside the tyre
    "old_prox_x": 88, "old_prox_y": 39,                # v1-v6 boss position: still sets the cradle wall ends and the grid gaps
    "outr_bolts": ((96, 34), (96, 46)),                # v7: M3 bolts per corner (mirrored to all four), pad + deck
    "us_w": 45, "us_h": 20, "us_t": 11, "us_lift": 5, "us_hole_d": 16.5, "us_hole_pitch": 26,
    "standoff_d": 6, "standoff_x": 75, "standoff_y": 46,
    "standoff_mid_x": 60,   # extra pair beside the arm (stiffens deck 2 under the arm load)
    # lower-deck details (v2)
    "corner_r": 6,
    "boss_d": 22, "boss_h": 4,                         # M12 sensor bosses (deck locally 8 mm thick)
    "cradle_h": 8, "cradle_t": 2.5, "cradle_gap": 1,   # power-bank cradle walls
    "strap_l": 22, "strap_w": 3.5,                     # hook-and-loop strap slots
    "wire_l": 10, "wire_w": 8,                         # motor-wire slots
    "mount_t": 4, "mount_len": 37,                     # TT motor mounting wall (inner side of each motor)
    "mount_slot_dx": (-4, -20), "mount_slot_len": 14,  # vertical M3 slots, x from the axle (ASSUMED hole positions)
    "flange_w": 10, "flange_t": 4,                     # bracket flange bolted under the deck (M3 countersunk)
    "p5_z_below": 12,                                   # P5 axis below the deck underside
    "grid_pitch": 10,                                   # M3 grid for the buck converters (sizes unknown)
    # upper-deck details (v4)
    "board_boss_h": 5, "pi_boss_d": 6, "uno_boss_d": 7,
    "pi_cx": -68,           # Pi 5 centre x; long side (85) across the robot, USB/Ethernet end facing right (-y)
    "uno_x1": 19,           # front edge of the UNO; long side across the robot, USB/barrel jack facing right (-y)
    "arm_pcd": 72, "arm_bolt_d": 4.5, "arm_bolts": 6, "arm_cable_d": 25,   # arm adapter bolt circle (M4)
    "pilot_m25": 2.2, "pilot_m3": 2.6, "pilot_depth": 7,   # blind pilot holes in the board bosses (self-tapping)
    # arm adapter (v5): MG996R base servo standing in a pocket, output shaft on the arm axis (ASSUMED MG996R sizes)
    "ad_d": 82, "ad_t": 5,
    "sv_l": 40.7, "sv_w": 19.7, "sv_h": 37, "sv_flange_z": 26.5, "sv_flange_l": 54.5, "sv_flange_t": 2.5,
    "sv_hole_pitch": 49.5, "sv_shaft_off": 10.35, "sv_shaft_top": 42.9,
    "pocket_gap": 0.4, "tower_side_t": 2.5,
    # wrist camera cradle (ASSUMED GOOUUU ESP32-S3-CAM board 28 x 52 mm)
    "cam_w": 28, "cam_l": 52, "cradle_wall": 8,
    # front bumper (v6): beam in front of the deck, two tabs bolted under deck 1 through its M3 grid holes
    "bump_x0": 103, "bump_t": 4, "bump_z0": 20, "bump_half_w": 78, "bump_skin": 1.2,
    "bump_tab_y": (15, 28), "bump_tab_x0": 78, "bump_rib_y": 25.5, "bump_bolts": ((80, 20), (90, 20)),
}

EXPORT_DIR = None            # e.g. "/path/to/robot-arm/cad/stl" to export the STL print files


def mm(v):
    return v / 10.0                                    # Fusion API works in cm


def P(x, y, z):
    return adsk.core.Point3D.create(mm(x), mm(y), mm(z))


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


TBM = adsk.fusion.TemporaryBRepManager.get()


def box(cx, cy, z0, lx, ly, h):
    obb = adsk.core.OrientedBoundingBox3D.create(P(cx, cy, z0 + h / 2.0), V(1, 0, 0), V(0, 1, 0), mm(lx), mm(ly), mm(h))
    return TBM.createBox(obb)


def cyl(p1, p2, d):
    return TBM.createCylinderOrCone(P(*p1), mm(d / 2.0), P(*p2), mm(d / 2.0))


def cut(target, tool):
    TBM.booleanOperation(target, tool, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return target


def add(target, tool):
    TBM.booleanOperation(target, tool, adsk.fusion.BooleanTypes.UnionBooleanType)
    return target


def rounded_plate(l, w, r, z0, t):
    body = box(0, 0, z0, l, w - 2 * r, t)
    add(body, box(0, 0, z0, l - 2 * r, w, t))
    for sx in (1, -1):
        for sy in (1, -1):
            cx, cy = sx * (l / 2.0 - r), sy * (w / 2.0 - r)
            add(body, cyl((cx, cy, z0), (cx, cy, z0 + t), 2 * r))
    return body


def slot_z(cx, cy, z0, z1, lx, ly):
    """Rectangular through-cut between z0 and z1."""
    return box(cx, cy, z0, lx, ly, z1 - z0)


def standoffs(d):
    pts = [(sx * d["standoff_x"], sy * d["standoff_y"]) for sx in (1, -1) for sy in (1, -1)]
    return pts + [(d["standoff_mid_x"], sy * d["standoff_y"]) for sy in (1, -1)]


def csk_m3(plate, x, y, z_bot, z_top):
    """M3 through hole, countersunk (90 deg, head 6.6 mm) from the top face at z_top."""
    cut(plate, cyl((x, y, z_bot - 1), (x, y, z_top + 0.01), 3.4))
    cut(plate, TBM.createCylinderOrCone(P(x, y, z_top - 1.6), mm(1.7), P(x, y, z_top + 0.01), mm(3.3)))


def pi5_holes(d):
    """Pi 5: 85 x 56 board, holes 58 x 49 at 3.5 mm from the edges, clustered away from the USB/Ethernet end
    (official mechanical drawing). Long side along y, USB end at -y."""
    x0 = d["pi_cx"] - d["pi_l"] / 2.0
    return [(x0 + 3.5, y) for y in (39, -19)] + [(x0 + 52.5, y) for y in (39, -19)]


def uno_holes(d):
    """Arduino UNO R3 holes (board coords u along the 68.58 mm side from the USB end, v across):
    (13.97, 2.54) (15.24, 50.8) (66.04, 7.62) (66.04, 35.56). Placed with u -> +y and v -> -x (seen from above)."""
    pts = [(13.97, 2.54), (15.24, 50.8), (66.04, 7.62), (66.04, 35.56)]
    return [(d["uno_x1"] - v, -34.29 + u) for u, v in pts]


def deck2_detailed(d):
    """Printable upper deck (prints flat, bottom face on the bed): plate, Pi 5 + UNO bosses, countersunk standoff
    holes, M4 bolt circle for the arm adapter, cable holes, M3 grid for the parts hung underneath."""
    import math
    z0, t = d["deck2_z"], d["plate_t"]
    zt = z0 + t
    L, W = d["plate_l"], d["plate_w"]
    plate = rounded_plate(L, W, d["corner_r"], z0, t)
    bh = d["board_boss_h"]
    pi, uno = pi5_holes(d), uno_holes(d)
    for x, y in pi:
        add(plate, cyl((x, y, zt), (x, y, zt + bh), d["pi_boss_d"]))
    for x, y in uno:
        add(plate, cyl((x, y, zt), (x, y, zt + bh), d["uno_boss_d"]))
    zc0, zc1 = z0 - 1, zt + bh + 1
    zp = zt + bh - d["pilot_depth"]                              # blind: nothing to reach under the deck
    for x, y in pi:
        cut(plate, cyl((x, y, zp), (x, y, zc1), d["pilot_m25"]))   # M2.5 self-tapping (or drill for heat-set inserts)
    for x, y in uno:
        cut(plate, cyl((x, y, zp), (x, y, zc1), d["pilot_m3"]))    # M3 self-tapping
    so = standoffs(d)
    for x, y in so:
        csk_m3(plate, x, y, z0, zt)                             # flush heads: boards may overhang them
    ax = d["arm_cx"]
    arm = arm_bolts(d)
    for x, y in arm:
        cut(plate, cyl((x, y, zc0), (x, y, zc1), d["arm_bolt_d"]))
    cut(plate, cyl((ax, 0, zc0), (ax, 0, zc1), d["arm_cable_d"]))   # servo cables down to the PCA9685
    for sy in (1, -1):                                              # cable slots beside the UNO
        cut(plate, slot_z(-10, sy * 40.5, zc0, zc1, 30, 6))
    keep = pi + uno + so + arm
    for gx in range(-85, 16, d["grid_pitch"]):                      # M3 grid for buck2 / PCA9685 / buck1+3 below
        for gy in range(-40, 41, d["grid_pitch"]):
            if any((gx - x) ** 2 + (gy - y) ** 2 < 7 ** 2 for x, y in keep):
                continue
            if -29 <= gx <= 9 and abs(gy) >= 34:                    # cable slots
                continue
            cut(plate, cyl((gx, gy, zc0), (gx, gy, zc1), 3.2))
    return plate


def arm_bolts(d):
    import math
    return [(d["arm_cx"] + d["arm_pcd"] / 2.0 * math.cos(math.radians(30 + 60 * i)),
             d["arm_pcd"] / 2.0 * math.sin(math.radians(30 + 60 * i))) for i in range(d["arm_bolts"])]


def arm_adapter(d):
    """Disc bolted to deck 2 (6 x M4) + tower holding the MG996R base servo upright, its flange resting on the tower
    and screwed into the end walls. Shaft on the arm axis. Prints disc-down, no supports."""
    z0 = d["deck2_z"] + d["plate_t"]
    zt = z0 + d["ad_t"]
    ax = d["arm_cx"]
    disc = cyl((ax, 0, z0), (ax, 0, zt), d["ad_d"])
    x_max = d["plate_l"] / 2.0 - 1                                  # clip to the deck's front edge
    cut(disc, box(x_max + 25, 0, z0 - 1, 50, 100, d["ad_t"] + 2))
    bx = ax - d["sv_shaft_off"]                                     # servo body centre (shaft toward the front)
    g = d["pocket_gap"]
    pl, pw = d["sv_l"] + 2 * g, d["sv_w"] + 2 * g
    tl, tw = d["sv_flange_l"], pw + 2 * d["tower_side_t"]
    th = d["sv_flange_z"]
    tower = box(bx, 0, zt, tl, tw, th)
    cut(tower, box(bx, 0, zt - 0.01, pl, pw, th + 1))               # pocket
    for sx in (1, -1):                                              # cable slots at both ends, at the floor
        cut(tower, box(bx + sx * (pl / 2.0 + 3), 0, zt - 0.01, 8, 10, 8))
        for sy in (1, -1):                                          # M3 self-tapping into the end walls
            x = bx + sx * d["sv_hole_pitch"] / 2.0
            cut(tower, cyl((x, sy * 5, zt + th - 12), (x, sy * 5, zt + th + 1), d["pilot_m3"]))
    add(disc, tower)
    for x, y in arm_bolts(d):
        cut(disc, cyl((x, y, z0 - 1), (x, y, zt + 1), d["arm_bolt_d"]))
    cut(disc, cyl((ax, 0, z0 - 1), (ax, 0, zt + 1), d["arm_cable_d"]))
    return disc


def mg996r(d):
    z = d["deck2_z"] + d["plate_t"] + d["ad_t"]
    bx = d["arm_cx"] - d["sv_shaft_off"]
    body = box(bx, 0, z, d["sv_l"], d["sv_w"], d["sv_h"])
    add(body, box(bx, 0, z + d["sv_flange_z"], d["sv_flange_l"], d["sv_w"], d["sv_flange_t"]))
    add(body, cyl((d["arm_cx"], 0, z + d["sv_h"]), (d["arm_cx"], 0, z + d["sv_shaft_top"]), 6))
    return body


def camera_cradle(d, cx, cy, z0):
    """Open-ended tray for the camera board: 2.5 mm back, 8 mm walls on 3 sides (USB-C end open), 2 pairs of zip-tie
    slots - one pair ties the board in, the cross pair ties the cradle to an arm link. Prints back-down, no supports."""
    w, l, wall, bt = d["cam_w"] + 1, d["cam_l"] + 1, 2, 2.5
    body = box(cx, cy, z0, l + wall, w + 2 * wall, bt + d["cradle_wall"])
    cut(body, box(cx + wall / 2.0, cy, z0 + bt, l + 0.01, w, d["cradle_wall"] + 1))
    for dx in (-l / 4.0, l / 4.0):                                  # ties across the board
        cut(body, box(cx + dx, cy, z0 - 1, 3.5, w - 6, bt + 2))
    for dy in (-w / 4.0, w / 4.0):                                  # ties around the link
        cut(body, box(cx, cy + dy, z0 - 1, 6, 3.5, bt + 2))
    for dx in (-l / 2.0 + 6, l / 2.0 - 4):                          # 3 mm ribs: clearance for pins under the board
        add(body, box(cx + dx, cy, z0 + bt, 3, w - 2, 3))
    return body


def bumper(d):
    """Front beam (x bump_x0..+t, full wheel width) joined by two ribs to two tabs bolted under deck 1. Top face flush
    with the deck underside, so it prints upside down (that face on the bed), no supports. P5's face sits 1 mm behind
    a 1.2 mm skin: the steel column touching the bumper is ~2.2 mm from the sensor, inside its 4 mm range."""
    z_top = d["deck1_z"]
    z0, x0, t = d["bump_z0"], d["bump_x0"], d["bump_t"]
    hw = d["bump_half_w"]
    body = box(x0 + t / 2.0, 0, z0, t, 2 * hw, z_top - z0)
    for sy in (1, -1):                                              # rounded beam ends
        add(body, cyl((x0 + t / 2.0, sy * hw, z0), (x0 + t / 2.0, sy * hw, z_top), t))
    ty0, ty1 = d["bump_tab_y"]
    tx0 = d["bump_tab_x0"]
    for sy in (1, -1):
        add(body, box((tx0 + x0) / 2.0, sy * (ty0 + ty1) / 2.0, z_top - 4, x0 - tx0 + 0.01, ty1 - ty0, 4))   # tab
        add(body, box((tx0 + x0) / 2.0, sy * d["bump_rib_y"], z0 + 4, x0 - tx0 + 0.01, 4, z_top - z0 - 4))  # rib
        for bx, by in d["bump_bolts"]:
            cut(body, cyl((bx, sy * by, z_top - 6), (bx, sy * by, z_top + 1), 3.4))
    pz = d["deck1_z"] - d["p5_z_below"]
    cut(body, cyl((x0 - 1, 0, pz), (x0 + t - d["bump_skin"], 0, pz), 13))   # pocket for P5's face
    return body


def motor_mount_geom(d, sx, sy):
    """x range of the motor wall, wall y centre, flange y centre for the motor at corner (sx, sy)."""
    ax = sx * d["axle_x"]
    x_out = ax + sx * d["tt_axle_from_end"]
    x_in = x_out - sx * d["mount_len"]
    wall_y = sy * (d["plate_w"] / 2.0 - d["tt_w"] - d["mount_t"] / 2.0)
    flange_y = sy * (d["plate_w"] / 2.0 - d["tt_w"] - d["mount_t"] - d["flange_w"] / 2.0 + d["mount_t"] / 2.0)
    bolt_y = sy * (d["plate_w"] / 2.0 - d["tt_w"] - d["mount_t"] - 5.5)      # nut clears the wall
    return ax, x_out, x_in, wall_y, flange_y, bolt_y


def bracket_bolts(d):
    """Deck holes for all bolt-on brackets (4 motor brackets x 2, P5 bracket x 2)."""
    pts = []
    for sx in (1, -1):
        for sy in (1, -1):
            ax, x_out, x_in, _, _, by = motor_mount_geom(d, sx, sy)
            pts += [(x_out - sx * 6, by), (x_in + sx * 6, by)]
    pts += [(86, 8), (86, -8)]
    return pts


def motor_bracket(d, sx, sy):
    """L bracket: vertical wall on the inner side of a TT motor (2 vertical M3 slots) + flange bolted under the deck.
    Print lying on one end (L profile flat on the bed): no supports."""
    z0 = d["deck1_z"]
    axle_z = d["wheel_d"] / 2.0
    m_bot = axle_z - d["tt_axle_h"]
    ax, x_out, x_in, wy, fy, by = motor_mount_geom(d, sx, sy)
    xc, lx = (x_out + x_in) / 2.0, abs(x_out - x_in)
    body = box(xc, wy, m_bot, lx, d["mount_t"], z0 - m_bot)
    add(body, box(xc, fy, z0 - d["flange_t"], lx, d["flange_w"] + d["mount_t"], d["flange_t"]))
    for dx in d["mount_slot_dx"]:
        ln = d["mount_slot_len"]
        cut(body, box(ax + sx * dx, wy, axle_z - ln / 2.0, 3.4, d["mount_t"] + 2, ln))
    for x in (x_out - sx * 6, x_in + sx * 6):
        cut(body, cyl((x, by, z0 - d["flange_t"] - 1), (x, by, z0 + 1), 3.4))
    return body


def p5_bracket(d):
    """L bracket under the front edge holding the P5 column sensor (horizontal M12 hole). Print on its side."""
    z0 = d["deck1_z"]
    pz = z0 - d["p5_z_below"]
    tab_x = d["plate_l"] / 2.0 - 5
    body = box(tab_x, 0, pz - 14, 4, 26, z0 - (pz - 14))
    add(body, box(tab_x - 2 - 7, 0, z0 - d["flange_t"], 14, 26, d["flange_t"]))
    cut(body, cyl((tab_x - 5, 0, pz), (tab_x + 5, 0, pz), 12.5))
    for y in (8, -8):
        cut(body, cyl((86, y, z0 - d["flange_t"] - 1), (86, y, z0 + 1), 3.4))
    return body


def deck1_detailed(d):
    """Printable lower deck (prints flat, bottom face on the bed): plate, sensor bosses, power-bank cradle, ultrasonic
    wall, countersunk holes for the bolt-on motor and P5 brackets."""
    z0, t = d["deck1_z"], d["plate_t"]
    zt = z0 + t
    L, W = d["plate_l"], d["plate_w"]
    hw = W / 2.0
    plate = rounded_plate(L, W, d["corner_r"], z0, t)
    prox = [(sx * d["old_prox_x"], sy * d["old_prox_y"]) for sx in (1, -1) for sy in (1, -1)]   # no bosses since v7
    so = standoffs(d)

    # power-bank cradle: two long walls (stop short of the rear bosses) + rear wall; front open for the cables
    bx0 = d["bank_cx"] - d["bank_l"] / 2.0 - d["cradle_gap"]
    bx1 = d["bank_cx"] + d["bank_l"] / 2.0 + d["cradle_gap"]
    iy = d["bank_w"] / 2.0 + d["cradle_gap"]
    ct = d["cradle_t"]
    wall_x0 = -d["old_prox_x"] + d["boss_d"] / 2.0 + 2
    for sy in (1, -1):
        add(plate, box((wall_x0 + bx1) / 2.0, sy * (iy + ct / 2.0), zt, bx1 - wall_x0, ct, d["cradle_h"]))
    rear_half = d["old_prox_y"] - d["boss_d"] / 2.0 - 1
    add(plate, box(bx0 - ct / 2.0, 0, zt, ct, 2 * rear_half, d["cradle_h"]))

    # ultrasonic wall on top of the front edge, two transducer holes
    us_zc = zt + d["us_lift"] + d["us_h"] / 2.0
    usw = box(L / 2.0 - 2, 0, zt, 4, d["us_w"] + 5, us_zc + 14 - zt)
    for sy in (1, -1):
        y = sy * d["us_hole_pitch"] / 2.0
        cut(usw, cyl((L / 2.0 - 6, y, us_zc), (L / 2.0 + 2, y, us_zc), d["us_hole_d"]))
    add(plate, usw)

    # --- cuts through the plate
    zc0, zc1 = z0 - 1, zt + d["boss_h"] + 1
    bolts = bracket_bolts(d)
    for x, y in bolts:                                      # countersunk M3 for the bolt-on brackets
        cut(plate, cyl((x, y, zc0), (x, y, zt + 0.01), 3.4))
        cut(plate, TBM.createCylinderOrCone(P(x, y, zt - 1.55), mm(1.7), P(x, y, zt + 0.01), mm(3.3)))
    for bx, by in d["outr_bolts"]:                          # v7: corner outrigger bolts (M3, nut under the deck)
        for sx in (1, -1):
            for sy in (1, -1):
                cut(plate, cyl((sx * bx, sy * by, zc0), (sx * bx, sy * by, zc1), 3.4))
    for x, y in so:
        cut(plate, cyl((x, y, zc0), (x, y, zc1), 3.4))
    for sx_ in (-65, 20):                                   # strap slots beside the cradle
        for sy in (1, -1):
            cut(plate, slot_z(sx_, sy * (iy + ct + 2.5), zc0, zc1, d["strap_l"], d["strap_w"]))
    for sy in (1, -1):                                      # motor-wire slots between front and rear motors
        cut(plate, slot_z(0, sy * (hw - 6.5), zc0, zc1, d["wire_l"], d["wire_w"]))
    g = d["grid_pitch"]                                     # M3 grid for buck converters, front zone
    for gx in range(int(bx1) + 8, int(L / 2.0) - 8, g):
        for gy in range(-40, 41, g):
            if any((gx - x) ** 2 + (gy - y) ** 2 < (d["boss_d"] / 2.0 + 3) ** 2 for x, y in prox):
                continue
            if any((gx - x) ** 2 + (gy - y) ** 2 < 6 ** 2 for x, y in so + bolts):
                continue
            cut(plate, cyl((gx, gy, zc0), (gx, gy, zc1), 3.2))
    return plate


def part(root, name, bodies, opacity=1.0):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    base = comp.features.baseFeatures.add()
    base.startEdit()
    for i, b in enumerate(bodies):
        rb = comp.bRepBodies.add(b, base)
        rb.name = name if len(bodies) == 1 else f"{name} {i + 1}"
    base.finishEdit()
    for b in comp.bRepBodies:
        b.opacity = opacity
    return comp


def run(_context: str):
    app = adsk.core.Application.get()
    app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    # view Z-up (Fusion defaults to Y-up)
    cam = app.activeViewport.camera
    cam.target = P(0, 0, 60)
    cam.eye = P(-450, -400, 350)
    cam.upVector = V(0, 0, 1)
    app.activeViewport.camera = cam
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = design.rootComponent
    d = DIM
    t = d["plate_t"]
    r_w = d["wheel_d"] / 2.0
    axle_z = r_w
    wy = d["plate_w"] / 2.0 + d["wheel_gap"] + d["wheel_w"] / 2.0        # wheel centre |y|
    so = standoffs(d)
    prox_xy = [(sx * d["prox_x"], sy * d["prox_y"]) for sx in (1, -1) for sy in (1, -1)]

    # --- printable decks
    deck1 = part(root, "Deck 1 (lower) - printable", [deck1_detailed(d)])
    brackets = part(root, "Motor brackets x4 (printable)",
                    [motor_bracket(d, sx, sy) for sx, sy in ((1, 1), (-1, -1), (1, -1), (-1, 1))])
    p5b = part(root, "P5 bracket (printable)", [p5_bracket(d)])
    bump = part(root, "Front bumper (printable)", [bumper(d)])
    deck2 = part(root, "Deck 2 (upper) - printable", [deck2_detailed(d)])
    part(root, "Standoffs M3", [cyl((x, y, d["deck1_z"] + t), (x, y, d["deck2_z"]), d["standoff_d"]) for x, y in so], 0.8)

    # --- wheels
    axles = {"FL": (d["axle_x"], 1), "FR": (d["axle_x"], -1),
             "RL": (-d["axle_x"], 1), "RR": (-d["axle_x"], -1)}
    wheels = []
    for name, (ax, s) in axles.items():
        y0 = s * (wy - d["wheel_w"] / 2.0)
        y1 = s * (wy + d["wheel_w"] / 2.0)
        wheels.append(cyl((ax, y0, axle_z), (ax, y1, axle_z), d["wheel_d"]))
    part(root, "Wheels (65 x 26 assumed)", wheels, 0.6)

    # --- four TT motors under deck 1, flush with the side edges; axle at the outer end, bodies point inward
    tts = []
    for name in ("FL", "RL", "RR", "FR"):
        ax, s_y = axles[name]
        fwd = 1 if ax > 0 else -1
        x_end = ax + fwd * d["tt_axle_from_end"]
        cy = s_y * (d["plate_w"] / 2.0 - d["tt_w"] / 2.0)
        tts.append(box(x_end - fwd * d["tt_l"] / 2.0, cy, axle_z - d["tt_axle_h"], d["tt_l"], d["tt_w"], d["tt_h"]))
    part(root, "Motors TT (M1 FL, M2 RL, M3 RR, M4 FR)", tts, 0.7)

    # --- power + electronics
    z1 = d["deck1_z"] + t
    z2 = d["deck2_z"] + t
    part(root, "Power bank Nobis 90 W", [box(d["bank_cx"], 0, z1, d["bank_l"], d["bank_w"], d["bank_h"])], 0.7)
    part(root, "Buck1 5.1 V (Pi) + Buck3 7.4 V (motors), under deck 2",
         [box(-48.5, s * 36.5, d["deck2_z"] - d["buck_h"], d["buck_w"], d["buck_l"], d["buck_h"]) for s in (1, -1)], 0.7)
    part(root, "PD trigger + fuse + switch + GND block (deck 1 front)", [box(75, 0, z1, 18, 30, 15)], 0.7)
    part(root, "Buck2 6 V 8 A (servos, under deck 2)",
         [box(-50, 0, d["deck2_z"] - d["buck8a_h"], d["buck8a_l"], d["buck8a_w"], d["buck8a_h"])], 0.7)
    part(root, "PCA9685 (under deck 2, turned across)",
         [box(2.5, 0, d["deck2_z"] - d["pca_h"], d["pca_w"], d["pca_l"], d["pca_h"])], 0.7)
    zb = z2 + d["board_boss_h"]                                  # boards sit on the bosses
    part(root, "Raspberry Pi 5", [box(d["pi_cx"], 0, zb, d["pi_l"], d["pi_w"], d["pi_h"])], 0.7)
    part(root, "Arduino UNO + HW-130", [box(d["uno_x1"] - d["uno_l"] / 2.0, 0, zb,
                                             d["uno_l"], d["uno_w"], d["uno_h"])], 0.7)
    adapter = part(root, "Arm adapter (printable)", [arm_adapter(d)])
    part(root, "MG996R base servo", [mg996r(d)], 0.7)
    za = z2 + d["ad_t"] + d["sv_shaft_top"]
    part(root, "Arm above the base servo (envelope)",
         [cyl((d["arm_cx"], 0, za), (d["arm_cx"], 0, za + d["arm_base_h"]), d["arm_base_d"])], 0.4)
    cradle = part(root, "Wrist camera cradle (printable; shown beside the arm, real position depends on the arm)",
                  [camera_cradle(d, d["arm_cx"], 0, za + d["arm_base_h"] + 5)])

    # --- sensors
    face_z = d["prox_gap"]
    part(root, "Edge sensors P1-P4 (M12, down)",
         [cyl((x, y, face_z), (x, y, face_z + d["prox_len"]), d["prox_d"]) for x, y in prox_xy], 0.8)
    pz = d["deck1_z"] - d["p5_z_below"]    # under deck 1, between the TT motors, held by the deck's front tab
    part(root, "Column sensor P5 (M12, forward)",
         [cyl((100 - d["prox_len"] + 2, 0, pz), (102, 0, pz), d["prox_d"])], 0.8)
    part(root, "Ultrasonic HC-SR04",
         [box(100 - 4 - d["us_t"] / 2.0, 0, z1 + d["us_lift"], d["us_t"], d["us_w"], d["us_h"])], 0.8)

    app.activeViewport.fit()
    b = deck1.bRepBodies.item(0)
    print("layout created:", root.occurrences.count, "components; deck 1 volume %.0f cm3" % b.volume)
    if EXPORT_DIR:
        em = design.exportManager
        files = {"deck1.stl": b,
                 "deck2.stl": deck2.bRepBodies.item(0),
                 "motor_bracket_A_FL_RR.stl": brackets.bRepBodies.item(0),   # print 2
                 "motor_bracket_B_FR_RL.stl": brackets.bRepBodies.item(2),   # print 2 (mirror of A)
                 "p5_bracket.stl": p5b.bRepBodies.item(0),
                 "arm_adapter.stl": adapter.bRepBodies.item(0),
                 "camera_cradle.stl": cradle.bRepBodies.item(0),
                 "bumper.stl": bump.bRepBodies.item(0)}
        for fname, body in files.items():
            opts = em.createSTLExportOptions(body, EXPORT_DIR.rstrip("/") + "/" + fname)
            opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            em.execute(opts)
        print("exported", ", ".join(files))
