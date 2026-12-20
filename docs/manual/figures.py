"""Figures for the FEF-AI 4SD assembly manual (matplotlib).

Every position comes from cad/fusion/robot_layout.py (DIM table, mm, X forward, Y left) or from the PSB board file,
so the arrows point at the real places. Top views are drawn with the FRONT at the top of the page and the robot's
LEFT on the left of the page: page_x = -y, page_y = x.

Run through build_manual.py; figures go to docs/manual/fig/.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import (Circle, FancyArrowPatch, FancyBboxPatch, Polygon,  # noqa: E402
                                Rectangle, ConnectionPatch)

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(HERE, "fig")
CAD = os.path.join(ROOT, "docs", "cad")

# wire / rail colours used everywhere in the manual
C20 = "#d62728"      # 20 V bus
GND = "#222222"      # ground
C51 = "#ff7f0e"      # 5.1 V (Pi)
C6 = "#9467bd"       # 6.0 V (servos)
C74 = "#8c564b"      # 7.4 V (motors)
SIG = "#1f77b4"      # signals
I2C = "#2ca02c"      # I2C
HL = "#ff1f8f"       # highlight arrows / callouts
PRINT = "#e8e8e8"    # printed parts
BOUGHT = "#cfe3f7"   # bought modules
DASH = "#7f7f7f"

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "axes.linewidth": 0.8})


# ----------------------------------------------------------------------------------------------------------- helpers
def new(w, h):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def save(fig, name):
    os.makedirs(OUT, exist_ok=True)
    p = os.path.join(OUT, name)
    fig.savefig(p, dpi=200, bbox_inches="tight", pad_inches=0.08, facecolor="white")
    plt.close(fig)
    return p


def rect(ax, x0, y0, w, h, fc=PRINT, ec="#333", lw=1.0, ls="-", label=None, fs=8, z=2, tc="#111", rot=0,
         alpha=1.0, bold=False):
    ax.add_patch(Rectangle((x0, y0), w, h, fc=fc, ec=ec, lw=lw, ls=ls, zorder=z, alpha=alpha))
    if label:
        ax.text(x0 + w / 2, y0 + h / 2, label, ha="center", va="center", fontsize=fs, color=tc, zorder=z + 1,
                rotation=rot, fontweight="bold" if bold else "normal")


def rbox(ax, x, y, w, h, text, fc, ec="#333", fs=8.5, tc="#111", bold=False, z=3):
    """Rounded box centred at (x, y)."""
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0.02,rounding_size=0.08",
                                fc=fc, ec=ec, lw=1.1, zorder=z))
    ax.text(x, y, text, ha="center", va="center", fontsize=fs, color=tc, zorder=z + 1,
            fontweight="bold" if bold else "normal", linespacing=1.25)


def circ(ax, x, y, d, fc=PRINT, ec="#333", lw=1.0, ls="-", z=3, label=None, fs=7):
    ax.add_patch(Circle((x, y), d / 2, fc=fc, ec=ec, lw=lw, ls=ls, zorder=z))
    if label:
        ax.text(x, y, label, ha="center", va="center", fontsize=fs, zorder=z + 1)


def arrow(ax, p0, p1, color=HL, lw=2.2, style="-|>", ms=14, rad=0.0, z=10, ls="-"):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=ms, color=color, lw=lw, zorder=z,
                                 connectionstyle=f"arc3,rad={rad}", linestyle=ls, shrinkA=0, shrinkB=0))


def wire(ax, pts, color, lw=2.4, z=4, ls="-"):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, zorder=z, solid_capstyle="round", ls=ls)


def callout(ax, xy, text_xy, text, n=None, color=HL, fs=8.5, ha="left", rad=0.0, tc="#111", box=True):
    """Arrow from a label to a point, with an optional numbered bubble."""
    arrow(ax, text_xy, xy, color=color, lw=1.8, ms=12, rad=rad)
    label = f"{text}" if n is None else f" {n}  {text}"
    kw = dict(boxstyle="round,pad=0.3", fc="white", ec=color, lw=1.3) if box else None
    ax.text(*text_xy, label, ha=ha, va="center", fontsize=fs, color=tc, zorder=12, bbox=kw)


def bubble(ax, x, y, n, color=HL, r=None, fs=9):
    ax.text(x, y, str(n), ha="center", va="center", fontsize=fs, color="white", fontweight="bold", zorder=13,
            bbox=dict(boxstyle="circle,pad=0.25", fc=color, ec="white", lw=1.0))


def zoom_lines(fig, ax_main, ax_zoom, rect_xywh, color=HL):
    """Draw the zoomed area on ax_main and connect its corners to ax_zoom (the 'magnifier' look)."""
    x, y, w, h = rect_xywh
    ax_main.add_patch(Rectangle((x, y), w, h, fc="none", ec=color, lw=2.0, zorder=20))
    flip = ax_main.yaxis_inverted()
    top, bot = (y, y + h) if flip else (y + h, y)
    for ya, yb in ((top, 1), (bot, 0)):
        con = ConnectionPatch(xyA=(x + w, ya), coordsA=ax_main.transData, xyB=(0, yb), coordsB=ax_zoom.transAxes,
                              color=color, lw=1.3, ls="--", zorder=19)
        fig.add_artist(con)
    for s in ax_zoom.spines.values():
        s.set_edgecolor(color)
        s.set_linewidth(2.0)


def T(x, y):
    """Robot (x forward, y left) -> page coordinates for top views (front up, left on the left)."""
    return -y, x


def trect(ax, cx, cy, lx, ly, **kw):
    """Rectangle given by robot centre (cx, cy) and sizes along x (lx) and y (ly), drawn in a top view."""
    px, py = T(cx, cy)
    rect(ax, px - ly / 2, py - lx / 2, ly, lx, **kw)


# DIM values used (from cad/fusion/robot_layout.py)
D = dict(L=200, W=100, axle=66, wheel_d=65, wheel_w=26, wheel_gap=4, tt_l=70, tt_w=22.5, tt_end=11,
         bank_l=137, bank_w=70, bank_cx=-7, prox=(91, 95), so=[(75, 46), (75, -46), (-75, 46), (-75, -46),
                                                                 (60, 46), (60, -46)],
         arm_cx=62, arm_pcd=72, pi_cx=-68, pi=(56, 85), uno_x1=19, uno=(53, 69))
SENS = {"P1": (91, 95), "P2": (91, -95), "P3": (-91, 95), "P4": (-91, -95)}   # v7: on the corner outriggers
OUTR_PAD = (92, 107, 30, 83)      # x0, x1, y0, y1 of the deck pad (front-left; mirrored)
OUTR_TAB = (79, 107, 83, 107)     # drop wall + sensor tab
MOT = {"M1": (1, 1), "M2": (-1, 1), "M3": (-1, -1), "M4": (1, -1)}     # (sx, sy): FL, RL, RR, FR


def deck_outline(ax, fc=PRINT):
    x0, y0 = T(D["L"] / 2, D["W"] / 2)
    ax.add_patch(FancyBboxPatch((x0 + 6, y0 - D["L"] + 6), D["W"] - 12, D["L"] - 12,
                                boxstyle="round,pad=6", fc=fc, ec="#333", lw=1.2, zorder=1))


def wheels(ax, label=False):
    for name, (sx, sy) in MOT.items():
        cy = sy * (D["W"] / 2 + D["wheel_gap"] + D["wheel_w"] / 2)
        trect(ax, sx * D["axle"], cy, D["wheel_d"], D["wheel_w"], fc="#3a3a3a", ec="#111", z=1)
        if label:
            px, py = T(sx * D["axle"], cy)
            ax.text(px, py, "wheel", color="white", ha="center", va="center", fontsize=7, rotation=90, zorder=3)


def motors(ax, ls="--", label=True, fs=9):
    for name, (sx, sy) in MOT.items():
        x_end = sx * (D["axle"] + D["tt_end"])
        cx = x_end - sx * D["tt_l"] / 2
        cy = sy * (D["W"] / 2 - D["tt_w"] / 2)
        trect(ax, cx, cy, D["tt_l"], D["tt_w"], fc="#f2c14e", ec="#8a6d00", ls=ls, lw=1.2, z=2, alpha=0.85,
              label=name if label else None, fs=fs, bold=True)


def front_arrow(ax, y_top=118, x=0):
    arrow(ax, (x, y_top), (x, y_top + 18), color="#444", lw=2.5, ms=18)
    ax.text(x, y_top + 22, "FRONT", ha="center", va="bottom", fontsize=10, fontweight="bold", color="#444")


def outriggers(ax, fc="#9e9e9e", label=False):
    """The four corner outriggers in a top view (pad on the deck + tab outside the wheel)."""
    for sx in (1, -1):
        for sy in (1, -1):
            for x0, x1, y0, y1 in (OUTR_PAD, OUTR_TAB):
                trect(ax, sx * (x0 + x1) / 2, sy * (y0 + y1) / 2, x1 - x0, y1 - y0, fc=fc, ec="#555", z=4, alpha=0.9)
            for by in (34, 46):
                circ(ax, *T(sx * 96, sy * by), 3.4, fc="white", ec="#333", z=5)


def side_labels(ax, y=0):
    ax.text(-92, y, "LEFT", rotation=90, ha="center", va="center", fontsize=10, fontweight="bold", color="#444")
    ax.text(92, y, "RIGHT", rotation=-90, ha="center", va="center", fontsize=10, fontweight="bold", color="#444")


# ------------------------------------------------------------------------------------------------------- figures
def fig_cover_labels():
    """Overview render with labels (positions read off render_front.png)."""
    img = plt.imread(os.path.join(CAD, "render_front.png"))
    fig, ax = plt.subplots(figsize=(9, 5.06))
    ax.imshow(img[60:1040, 380:1700])
    ax.axis("off")
    ox, oy = 380, 60
    pts = [((760, 240), (460, 120), "Raspberry Pi 5 (rear)"),
           ((930, 260), (900, 70), "Arduino UNO + HW-130 shield"),
           ((1150, 330), (1330, 150), "Arm base servo + adapter"),
           ((1290, 420), (1560, 330), "Upper deck"),
           ((1050, 560), (1500, 520), "Standoffs (6 x 54 mm)"),
           ((1270, 600), (1600, 640), "Ultrasonic HC-SR04"),
           ((1300, 780), (1560, 900), "Front bumper (column contact)"),
           ((875, 445), (440, 520), "Lower deck: power bank on it"),
           ((870, 560), (440, 760), "TT motors (yellow) + wheels"),
           ]
    for (x, y), (tx, ty), t in pts:
        callout(ax, (x - ox, y - oy), (tx - ox, ty - oy), t, fs=8.5, ha="center")
    return save(fig, "overview_labeled.png")


def fig_orientation():
    fig, ax = new(6.2, 7.2)
    deck_outline(ax, fc="#f4f4f4")
    wheels(ax)
    motors(ax)
    outriggers(ax)
    for n, (x, y) in SENS.items():
        px, py = T(x, y)
        circ(ax, px, py, 14, fc=SIG, ec="#0b3c66", z=5)
        ax.text(px, py, n, ha="center", va="center", color="white", fontsize=8, fontweight="bold", zorder=6)
    # bumper + P5
    rect(ax, -78, 103, 156, 4, fc="#f0b429", ec="#8a6d00", z=3)
    circ(ax, 0, 98, 12, fc=SIG, ec="#0b3c66", z=5)
    ax.text(0, 98, "P5", ha="center", va="center", color="white", fontsize=8, fontweight="bold", zorder=6)
    front_arrow(ax, 112)
    side_labels(ax)
    # legend text
    notes = ["M1 front-left    M4 front-right", "M2 rear-left      M3 rear-right",
             "P1 front-left edge   P2 front-right edge", "P3 rear-left edge     P4 rear-right edge",
             "P5 column contact (behind the bumper)", "Grey: corner outriggers - P1-P4 sit OUTSIDE the wheels"]
    for i, t in enumerate(notes):
        ax.text(-110, -128 - 9 * i, t, fontsize=8.5, family="DejaVu Sans Mono", ha="left")
    ax.text(0, 0, "seen from ABOVE", ha="center", va="center", fontsize=9, color="#777", style="italic")
    ax.set_xlim(-115, 115)
    ax.set_ylim(-180, 145)
    return save(fig, "orientation.png")


def fig_deck1():
    fig, ax = new(6.6, 8.2)
    deck_outline(ax)
    wheels(ax)
    motors(ax)            # under the deck: dashed
    # corner outriggers (bolted on top) + the sensors they carry
    outriggers(ax)
    for n, (x, y) in SENS.items():
        px, py = T(x, y)
        circ(ax, px, py, 12.5, fc=SIG, ec="#0b3c66", z=6, label=n, fs=7, )
    # cradle + bank
    bx0, bx1 = D["bank_cx"] - D["bank_l"] / 2 - 1, D["bank_cx"] + D["bank_l"] / 2 + 1
    trect(ax, (bx0 + bx1) / 2, 0, bx1 - bx0, D["bank_w"] + 2, fc="#fafafa", ec="#555", z=3)
    trect(ax, D["bank_cx"], 0, D["bank_l"], D["bank_w"], fc=BOUGHT, ec="#335", z=4,
          label="POWER BANK\n(USB-C ports\nto the front)", fs=8)
    for x in (-65, 20):
        for s in (1, -1):
            trect(ax, x, s * 41, 22, 3.5, fc="#555", ec="#555", z=4)
    # standoff holes
    for x, y in D["so"]:
        px, py = T(x, y)
        circ(ax, px, py, 6, fc="white", ec="#c00", lw=1.4, z=5)
    # ultrasonic + PD trigger
    trect(ax, 98, 0, 4, 50, fc="#bbb", z=4)
    trect(ax, 90.5, 0, 11, 45, fc=BOUGHT, ec="#335", z=5, label="HC-SR04", fs=7)
    trect(ax, 75, 0, 12, 30, fc=BOUGHT, ec="#335", z=5, label="PD trig.", fs=6.5)
    # wire slots
    for s in (1, -1):
        trect(ax, 0, s * 43.5, 10, 8, fc="white", ec="#333", z=4)
    rect(ax, -78, 103, 156, 4, fc="#f0b429", ec="#8a6d00", z=3)
    front_arrow(ax, 112)
    side_labels(ax)
    # callouts
    callout(ax, T(-91, 95), (-150, -128), "Corner outriggers + sensors P1-P4 (step A3)", n=1, ha="left")
    callout(ax, T(75, 46), (-150, 128), "6 standoff holes (step A7)", n=2)
    callout(ax, T(66, 30), (-150, 60), "TT motors + brackets\nunder the deck (step A2)", n=3)
    callout(ax, T(-65, -41), (60, -140), "Strap slots", n=4)
    callout(ax, T(0, -43.5), (62, -40), "Motor-wire slots", n=5)
    callout(ax, T(90.5, -20), (62, 130), "Ultrasonic wall (step A5)", n=6)
    callout(ax, T(75, 0), (25, 145), "USB-C PD trigger", n=7)
    ax.set_xlim(-155, 160)
    ax.set_ylim(-150, 160)
    return save(fig, "deck1_top.png")


def fig_motor_corner():
    """Cross-section looking from the front at the front-left corner + a top-view key."""
    fig = plt.figure(figsize=(8.6, 4.6))
    ax = fig.add_axes([0.0, 0.0, 0.62, 1.0])
    ax.set_aspect("equal")
    ax.axis("off")
    # page x = -y (robot left on the left), page y = z
    rect(ax, -85, -2, 140, 2, fc="#999", ec="#666", z=1)                           # table
    ax.text(-20, -6, "table / metal plate", ha="center", va="top", fontsize=7.5, color="#666")
    rect(ax, -50, 52, 100, 4, fc=PRINT, label="lower deck", fs=7.5)                 # deck
    rect(ax, -80, 32.5 - 32.5, 26, 65, fc="#3a3a3a", ec="#111", z=2)               # wheel (y 54..80)
    ax.text(-67, 32.5, "wheel", color="white", ha="center", va="center", rotation=90, fontsize=8, zorder=3)
    rect(ax, -50, 14, 22.5, 37, fc="#f2c14e", ec="#8a6d00", label="TT\nmotor", fs=8)   # motor y 27.5..50
    rect(ax, -54, 32, 4, 1, fc="#555", ec="#555", z=3)                                # axle
    rect(ax, -27.5, 14, 4, 38, fc="#ffffff", ec="#c00", lw=1.6, z=4)                 # bracket wall
    rect(ax, -27.5, 48, 14, 4, fc="#ffffff", ec="#c00", lw=1.6, z=4)                 # flange 13.5..27.5 (page -27.5..-13.5)
    # countersunk bolt through deck + flange at y=18 -> page -18
    rect(ax, -18.8, 46, 1.6, 10, fc="#555", ec="#333", z=6)
    ax.add_patch(Polygon([(-21.3, 56), (-14.7, 56), (-17.2, 53.5), (-18.8, 53.5)], fc="#555", ec="#333", zorder=6))
    rect(ax, -20.8, 43.5, 5.6, 2.4, fc="#888", ec="#333", z=6)                       # nut
    # motor bolts through the wall slots
    for z in (26, 38):
        rect(ax, -52, z - 0.8, 28, 1.6, fc="#555", ec="#333", z=5)
        rect(ax, -24, z - 2.5, 2.4, 5, fc="#888", ec="#333", z=6)
    callout(ax, (-25.5, 22), (8, 20), "Bracket wall on the INNER side\nof the motor (2 M3 slots)", n=1)
    callout(ax, (-18, 55.5), (8, 70), "M3 x 10 countersunk from the TOP\n(head flush: the power bank sits on it)",
            n=2)
    callout(ax, (-18, 44.5), (8, 44), "Nut under the flange", n=3)
    callout(ax, (-24, 38), (8, 6), "Motor's own 2 long bolts\nthrough the slots + nuts", n=4, rad=-0.15)
    callout(ax, (-50, 45), (-85, 80), "Motor flush with the deck edge,\naxle at the OUTER end", n=5, ha="center")
    ax.set_xlim(-90, 75)
    ax.set_ylim(-10, 92)
    ax.text(-82, 90, "Front-left corner, seen from the FRONT (cut through the bracket)", fontsize=9,
            fontweight="bold")
    # key: which bracket where
    ax2 = fig.add_axes([0.64, 0.06, 0.35, 0.9])
    ax2.set_aspect("equal")
    ax2.axis("off")
    deck_outline(ax2, fc="#f7f7f7")
    motors(ax2, ls="-", fs=8)
    for name, (sx, sy) in MOT.items():
        wall_y = sy * (D["W"] / 2 - D["tt_w"] - 2)
        x_out = sx * (D["axle"] + D["tt_end"])
        x_in = x_out - sx * 37
        trect(ax2, (x_out + x_in) / 2, wall_y, 37, 4, fc="#c00", ec="#c00", z=5)
        lab = "A" if name in ("M1", "M3") else "B"
        px, py = T((x_out + x_in) / 2, sy * 12)
        ax2.text(px, py, lab, ha="center", va="center", fontsize=12, fontweight="bold", color="#c00", zorder=6)
    front_arrow(ax2, 104)
    ax2.text(0, -118, "Bracket A: M1 front-left + M3 rear-right\nBracket B: M4 front-right + M2 rear-left\n"
                      "(red = bracket wall, seen from above)", ha="center", va="top", fontsize=8)
    ax2.set_xlim(-62, 62)
    ax2.set_ylim(-140, 130)
    return save(fig, "motor_corner.png")


def fig_sensor_mount():
    """Front-left corner, cut at the sensor (x = 91), looking from the front: page x = robot y (outwards to the
    right), page y = z."""
    fig = plt.figure(figsize=(10.4, 4.8))
    ax = fig.add_axes([0, 0, 0.6, 1])
    ax.set_aspect("equal")
    ax.axis("off")
    rect(ax, 10, -3, 105, 3, fc="#999", ec="#666")
    ax.text(30, -5, "metal plate (table)", ha="center", va="top", fontsize=7.5, color="#555")
    rect(ax, 10, 52, 40, 4, fc=PRINT, label="lower deck", fs=7)
    rect(ax, 54, 0, 26, 65, fc="none", ec="#777", ls="--", lw=1.0, z=1)                     # wheel (behind)
    rect(ax, 54, 11.7, 26, 41.6, fc="#3a3a3a", ec="#111", z=1)                               # wheel cut at x 91
    ax.text(67, 32, "wheel", color="white", ha="center", va="center", rotation=90, fontsize=8, zorder=2)
    rect(ax, 30, 56, 53, 6, fc="#bdbdbd", ec="#333", z=3)                                     # pad
    rect(ax, 83, 34, 24, 28, fc="none", ec="#555", ls="--", lw=1.0, z=2)                    # drop wall (behind)
    for y0, y1 in ((83, 88.75), (101.25, 107)):
        rect(ax, y0, 34, y1 - y0, 8, fc="#bdbdbd", ec="#333", z=3)                           # tab, cut at hole
    for y in (34, 46):
        rect(ax, y - 0.8, 48, 1.6, 16, fc="#555", ec="#333", z=6)
        rect(ax, y - 2.8, 62, 5.6, 2, fc="#555", ec="#333", z=6)
        rect(ax, y - 2.8, 48.6, 5.6, 3.4, fc="#888", ec="#333", z=6)
    rect(ax, 89, 2, 12, 55, fc="#c0c6cc", ec="#333", z=4)                                     # sensor
    for z in range(4, 56, 3):
        ax.plot([89, 101], [z, z + 1.2], color="#8a9099", lw=0.6, zorder=5)
    rect(ax, 85.5, 42, 19, 4, fc="#888", ec="#333", z=6, label="nut", fs=6.5, tc="white")
    rect(ax, 85.5, 30, 19, 4, fc="#888", ec="#333", z=6, label="nut", fs=6.5, tc="white")
    rect(ax, 89, 0, 12, 2, fc="none", ec=HL, lw=1.0, ls=":", z=7)
    ax.plot([95, 95, 88, 70], [57, 66, 72, 76], color="#555", lw=2)
    ax.text(62, 77, "cable to the sense board", ha="center", fontsize=7.5)
    callout(ax, (40, 61), (28, 80), "Outrigger pad on the deck\ncorner: 2 x M3 x 16 + nuts", n=1, ha="center")
    callout(ax, (104, 46), (120, 70), "Top nut on the tab", n=2)
    callout(ax, (104, 32), (120, 46), "Bottom nut: turn to\nset the height", n=3)
    callout(ax, (101, 1), (120, 14), "2 mm gap (steel)\n1-1.5 mm if aluminium", n=4, fs=8)
    callout(ax, (80, 20), (120, 28), "15 mm outside the tyre", n=5, fs=8)
    ax.set_xlim(8, 162)
    ax.set_ylim(-10, 100)
    ax.text(10, 97, "Front-left corner, cut through P1, seen from the FRONT", fontsize=9, fontweight="bold")
    ax.text(10, 91.5, "(robot centre on the left)", fontsize=7.5, color="#555")
    ax2 = fig.add_axes([0.63, 0.05, 0.37, 0.9])
    ax2.axis("off")
    steps = ["1  Bolt each outrigger on top of its deck corner:\n    2 x M3 x 16, nuts under the deck. Prints A go\n"
             "    front-left + rear-right, prints B the other two.",
             "2  Screw the bottom nut onto the sensor, about\n    halfway up the thread.",
             "3  Push the sensor up through the tab hole from\n    BELOW, face pointing at the table.",
             "4  Screw the top nut on from above.",
             "5  Stand the robot on a flat steel sheet, slide a\n    2 mm drill shank under the sensor face, and\n"
             "    move the nuts until the face just touches it.",
             "6  Tighten both nuts by hand + 1/4 turn (plastic\n    tab: don't overtighten).",
             "7  The sensor's own LED should light over steel."]
    ax2.text(0, 1, "\n\n".join(steps), va="top", fontsize=8.4, linespacing=1.28)
    return save(fig, "sensor_mount.png")


def fig_p5_bumper():
    fig, ax = new(8.6, 3.9)
    # side view: page x = robot x, page y = z
    rect(ax, 20, -2, 100, 2, fc="#999", ec="#666")
    rect(ax, 20, 52, 80, 4, fc=PRINT, label="lower deck", fs=7.5)
    circ(ax, 66, 32.5, 65, fc="#3a3a3a", ec="#111", z=1)
    ax.text(66, 18, "front wheel", color="white", ha="center", fontsize=7.5, zorder=2)
    rect(ax, 81, 48, 14, 4, fc="white", ec="#c00", lw=1.5, z=4)                    # P5 bracket flange
    rect(ax, 93, 26, 4, 26, fc="white", ec="#c00", lw=1.5, z=4)                    # P5 bracket wall
    rect(ax, 47, 34, 55, 12, fc="#c0c6cc", ec="#333", z=5, label="P5 sensor (M12)", fs=7.5)
    rect(ax, 90, 32, 3, 16, fc="#888", ec="#333", z=6)
    rect(ax, 97, 32, 3, 16, fc="#888", ec="#333", z=6)
    rect(ax, 103, 20, 4, 36, fc="#f0b429", ec="#8a6d00", z=4)                      # bumper beam
    rect(ax, 102.0, 33.5, 3.8, 13, fc="white", ec="#8a6d00", z=5)                  # pocket (skin 1.2)
    rect(ax, 78, 52 - 4, 25, 4, fc="none", ec="#8a6d00", ls="--", z=3)            # bumper tab (other y)
    for x in (80, 90):
        rect(ax, x - 0.8, 44, 1.6, 14, fc="#555", ec="#333", z=7)
    callout(ax, (86, 50), (30, 82), "P5 bracket: 2 x M3 through the deck", n=1, ha="center")
    callout(ax, (60, 40), (30, 66), "Sensor points FORWARD, nut each side", n=2, ha="center")
    callout(ax, (103.5, 40), (135, 66), "Face 1 mm behind the 1.2 mm skin\n(do not touch the skin)", n=3)
    callout(ax, (90, 57), (135, 85), "Bumper: 4 x M3 x 16 through the\ndeck grid holes, nuts under the tabs", n=4)
    callout(ax, (105, 22), (135, 30), "Bumper beam 20 mm above table", n=5)
    ax.text(20, 96, "Front end, seen from the LEFT side", fontsize=9, fontweight="bold")
    ax.set_xlim(18, 200)
    ax.set_ylim(-6, 100)
    return save(fig, "p5_bumper.png")


def fig_stack():
    fig, ax = new(9.2, 5.0)
    # side view, page x = robot x (front right), page y = z
    rect(ax, -110, -3, 225, 3, fc="#999", ec="#666")
    for x in (66, -66):
        circ(ax, x, 32.5, 65, fc="#3a3a3a", ec="#111", z=1)
    rect(ax, -77, 14, 70, 37, fc="#f2c14e", ec="#8a6d00", z=2, alpha=0.9)
    rect(ax, 7, 14, 70, 37, fc="#f2c14e", ec="#8a6d00", z=2, alpha=0.9)
    rect(ax, -100, 52, 200, 4, fc=PRINT, z=3, label="lower deck  z 52-56", fs=7)
    rect(ax, -75.5, 56, 137, 28.6, fc=BOUGHT, ec="#335", z=3, label="power bank", fs=8)
    rect(ax, 30, 84.6, 50, 10, fc="#f3e9c6", ec="#9c8a4a", z=4, label="sense board", fs=7)
    rect(ax, 10, 84.6, 16, 8, fc="#e0e0e0", ec="#333", z=4, label="buses", fs=6.5)
    for sx in (1, -1):                                                                        # outrigger sensors
        rect(ax, sx * 91 - 6, 2, 12, 55, fc="#c0c6cc", ec="#333", z=0)
        rect(ax, min(sx * 79, sx * 107), 34, 28, 8, fc="#bdbdbd", ec="#555", z=0)
    for x in (-75, 60, 75):
        rect(ax, x - 3, 56, 6, 54, fc="#bbb", ec="#666", z=2)
    rect(ax, -100, 110, 200, 4, fc=PRINT, z=3, label="upper deck  z 110-114", fs=7)
    rect(ax, -80, 88, 60, 22, fc=BOUGHT, ec="#335", z=4, label="Buck2 6 V", fs=7.5)
    rect(ax, -10, 95, 25, 15, fc=BOUGHT, ec="#335", z=4, label="PCA9685", fs=7)
    rect(ax, -96, 119, 56, 20, fc="#2e7d32", ec="#1b5e20", z=4, label="Pi 5", fs=8, tc="white")
    rect(ax, -34, 119, 53, 30, fc="#1f3b8a", ec="#0b1d4a", z=4, label="UNO +\nHW-130", fs=8, tc="white")
    rect(ax, 21, 114, 78, 5, fc=PRINT, z=4)
    rect(ax, 52, 119, 20, 26.5, fc=PRINT, z=4)
    rect(ax, 52, 119 + 26.5 - 20, 20, 37, fc="#222", ec="#000", z=3, alpha=0.9)
    ax.text(62, 152, "base servo", ha="center", fontsize=7.5)
    rect(ax, 85, 61, 11, 20, fc=BOUGHT, ec="#335", z=4)
    rect(ax, 103, 20, 4, 36, fc="#f0b429", ec="#8a6d00", z=4)
    rect(ax, 66, 56, 18, 12, fc=BOUGHT, ec="#335", z=4)
    for x in (30.8, 93.2):
        rect(ax, x - 1, 104.6, 2, 5.4, fc="#555", ec="#333", z=6)
        rect(ax, x - 2.8, 106.8, 5.6, 3.2, fc="#888", ec="#333", z=6)
    callout(ax, (75, 104), (-60, 178), "6 standoffs, 54 mm (30 + 24)", n=1, ha="center")
    callout(ax, (55, 92), (125, 15), "Sense board + the two lever-\nconnector buses on the bank (C1)", n=2)
    callout(ax, (30.8, 106), (120, 135), "Arm bolts M4 x 14 + nuts", n=3)
    callout(ax, (-78, 99), (-225, 95), "Hung under the upper deck:\nBuck2 centre, Buck1 left,\n"
                                     "Buck3 right, PCA9685 across", n=4)
    callout(ax, (90.5, 71), (140, 70), "HC-SR04", n=5)
    callout(ax, (75, 62), (140, 45), "PD trigger", n=6)
    ax.text(-110, 190, "Side view from the LEFT (front on the right), mm", fontsize=9, fontweight="bold")
    ax.set_xlim(-230, 215)
    ax.set_ylim(-8, 196)
    return save(fig, "stack_side.png")


def fig_deck2():
    import math
    fig = plt.figure(figsize=(10, 7.6))
    for k, title in enumerate(("TOP of the upper deck", "UNDER the upper deck (seen from above, through it)")):
        ax = fig.add_axes([0.0 + k * 0.5, 0.0, 0.5, 0.95])
        ax.set_aspect("equal")
        ax.axis("off")
        deck_outline(ax)
        ax.text(0, 150, title, ha="center", fontsize=10, fontweight="bold")
        for x, y in D["so"]:
            circ(ax, *T(x, y), 6, fc="white", ec="#c00", lw=1.4, z=6)
        for sgn in (1, -1):
            trect(ax, -10, sgn * 40.5, 30, 6, fc="white", ec="#333", z=6)
        ax.add_patch(Circle(T(62, 0), 41, fc=PRINT if k == 0 else "none", ec="#333", lw=1.2, zorder=4,
                            ls="-" if k == 0 else ":"))
        for i in range(6):
            a = math.radians(30 + 60 * i)
            circ(ax, *T(62 + 36 * math.cos(a), 36 * math.sin(a)), 4.5 if k == 0 else 7,
                 fc="white" if k == 0 else "#888", z=6)
        circ(ax, *T(62, 0), 25, fc="white", z=5)
        front_arrow(ax, 112)
        if k == 0:
            trect(ax, D["pi_cx"], 0, 56, 85, fc="#2e7d32", ec="#1b5e20", z=4, alpha=0.85)
            ax.text(*T(D["pi_cx"] + 6, 8), "Raspberry Pi 5", ha="center", va="center", fontsize=9,
                    fontweight="bold", color="white", zorder=7)
            trect(ax, D["uno_x1"] - 26.5, 0, 53, 69, fc="#1f3b8a", ec="#0b1d4a", z=4, alpha=0.85)
            ax.text(*T(D["uno_x1"] - 26.5, 8), "UNO +\nHW-130", ha="center", va="center", fontsize=9,
                    fontweight="bold", color="white", zorder=7)
            ax.text(*T(62, 0), "cable\nhole", ha="center", va="center", fontsize=7, zorder=6)
            arrow(ax, T(D["pi_cx"], -30), T(D["pi_cx"], -62), color="#ffd54f", lw=2.4, ms=13)
            arrow(ax, T(D["uno_x1"] - 26.5, -25), T(D["uno_x1"] - 26.5, -56), color="#ffd54f", lw=2.4, ms=13)
            ax.text(*T(D["pi_cx"], -75), "USB/LAN\nend", ha="center", va="center", fontsize=7.5)
            ax.text(*T(D["uno_x1"] - 26.5, -72), "USB-B +\njack end", ha="center", va="center", fontsize=7.5)
            ax.text(*T(-112, 0), "Pi USB-C power + HDMI face the REAR edge", ha="center", fontsize=7.5)
            callout(ax, T(62, 36), (-140, 128), "Arm adapter, 6 x M4 (A10)", n=1, fs=8)
            callout(ax, T(-10, 40.5), (-140, 30), "Cable slot", n=2, fs=8)
            callout(ax, T(-75, 46), (-140, -100), "Standoff screws", n=3, fs=8)
        else:
            trect(ax, -50, 0, 60, 51, fc="#e8dcf5", ec=C6, lw=1.6, z=6, label="Buck2\n6.0 V\n(servos)", fs=8)
            trect(ax, -48.5, 36.5, 43, 21, fc="#ffe3c4", ec=C51, lw=1.6, z=6, label="Buck1\n5.1 V\n(Pi)", fs=7.5)
            trect(ax, -48.5, -36.5, 43, 21, fc="#ead9d3", ec=C74, lw=1.6, z=6, label="Buck3\n7.4 V\n(motors)",
                  fs=7.5)
            trect(ax, 2.5, 0, 25, 62, fc="#cfe8cf", ec=I2C, lw=1.6, z=6, label="PCA9685", fs=8)
            ax.text(*T(62, 0), "keep\nclear", ha="center", va="center", fontsize=7, zorder=6)
            trect(ax, 55, 0, 50, 70, fc="none", ec="#2e7d32", ls="--", lw=2.0, z=7)
            ax.text(*T(55, -24), "sense\nboard", ha="center", va="center", fontsize=8.5, fontweight="bold",
                    color="#2e7d32", zorder=8)
            callout(ax, T(55, 35), (-150, 40), "Green dashed: sense board on\nthe power bank BELOW, header\n"
                                              "J11 to the rear (C1)", n=6, fs=7.5)
            callout(ax, T(62, 36), (20, 135), "Arm nuts hang here (grey)", n=4, fs=8)
            callout(ax, T(-50, -20), (25, -118), "Hang each module from the M3 grid\n"
                                                "on 5 mm spacers, parts facing down", n=5, fs=7.5)
        side_labels(ax)
        ax.set_xlim(-150, 150)
        ax.set_ylim(-140, 160)
    return save(fig, "deck2_top.png")


# ---------------------------------------------------------------------------------------------------- electronics
PSB_X, PSB_Y = (157, 21.24), (134, 21.23)    # psb_top.png: px = 157 + 21.24 * x_mm, py = 134 + 21.23 * y_mm


def psb_px(x, y):
    return PSB_X[0] + PSB_X[1] * x, PSB_Y[0] + PSB_Y[1] * y


def fig_psb_map():
    img = plt.imread(os.path.join(CAD, "psb_top.png"))
    fig = plt.figure(figsize=(10, 8.4))
    ax = fig.add_axes([0.2, 0.17, 0.6, 0.66])
    ax.imshow(img)
    ax.set_xlim(110, 1460)
    ax.set_ylim(1200, 90)
    ax.axis("off")
    top = [("J3", 8.6, "BUCK1 IN (Pi)", C51), ("J4", 19.9, "BUCK2 IN (servos)", C6),
           ("J5", 31.2, "BUCK3 IN (motors)", C74), ("J2", 42.5, "ROCKER SWITCH", C20),
           ("J1", 53.8, "20 V IN from PD trigger", C20)]
    tx = [0.02, 0.22, 0.42, 0.62, 0.82]
    for (ref, x1, text, col), fx in zip(top, tx):
        cx = x1 - 2.54
        px, py = psb_px(cx, 3)
        if ref == "J2":
            sub = "either wire to either pin"
        elif ref == "J1":
            sub = "LEFT = GND (-)   RIGHT = + 20 V"
        else:
            sub = "LEFT = GND (-)   RIGHT = + 20 V"
        con = ConnectionPatch(xyA=(fx + 0.08, 0.93), coordsA=fig.transFigure, xyB=(px, py), coordsB=ax.transData,
                              arrowstyle="-|>", mutation_scale=14, color=col, lw=2.0, zorder=20)
        fig.add_artist(con)
        fig.text(fx + 0.08, 0.95, f"{ref}  {text}\n{sub}", ha="center", va="bottom", fontsize=8.2,
                 bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=col, lw=1.5))
    bot = [("J6", 2.6, "P1 front-left"), ("J7", 14.2, "P2 front-right"), ("J8", 25.8, "P3 rear-left"),
           ("J9", 37.4, "P4 rear-right"), ("J10", 49.0, "P5 column")]
    for (ref, x1, text), fx in zip(bot, tx):
        px, py = psb_px(x1 + 3.5, 46)
        con = ConnectionPatch(xyA=(fx + 0.08, 0.12), coordsA=fig.transFigure, xyB=(px, py), coordsB=ax.transData,
                              arrowstyle="-|>", mutation_scale=14, color=SIG, lw=2.0, zorder=20)
        fig.add_artist(con)
        fig.text(fx + 0.08, 0.10, f"{ref}  {text}\nBROWN | BLUE | BLACK", ha="center", va="top", fontsize=8.2,
                 bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=SIG, lw=1.5))
    # side callouts
    side = [((14.9, 14.5), (0.03, 0.62), "J11 to the UNO\n8-way Dupont lead\n(pin map: next page)", "#444"),
            ((42.55, 17), (0.83, 0.62), "F1 fuse holder\n5 A slow-blow (T5A)\n5 x 20 mm", C20),
            ((7.0, 22.6), (0.03, 0.40), "C1, C4  220 uF / 35 V\nstripe (-) away from\nthe '+' mark", "#444"),
            ((22.0, 21.0), (0.83, 0.45), "D6 green LED = 20 V on", "#2e7d32"),
            ((9.6, 32.0), (0.03, 0.25), "D1-D5 diodes: band\ntowards the 'K' mark", "#444"),
            ((50.2, 32.0), (0.83, 0.27), "H1, H2 mounting holes", "#444")]
    for (x, y), (fx, fy), text, col in side:
        px, py = psb_px(x, y)
        con = ConnectionPatch(xyA=(fx + (0.14 if fx < 0.5 else 0.0), fy), coordsA=fig.transFigure, xyB=(px, py),
                              coordsB=ax.transData, arrowstyle="-|>", mutation_scale=13, color=col, lw=1.6,
                              zorder=20)
        fig.add_artist(con)
        fig.text(fx + (0.0 if fx < 0.5 else 0.005), fy, text, ha="left", va="center", fontsize=8,
                 bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=col, lw=1.2))
    return save(fig, "psb_map.png")


def fig_j11():
    """J11 header zoom + where each pin lands on the UNO / HW-130."""
    img = plt.imread(os.path.join(CAD, "psb_top.png"))
    fig = plt.figure(figsize=(9.6, 4.6))
    ax = fig.add_axes([0.0, 0.25, 0.32, 0.7])
    ax.imshow(img)
    ax.set_xlim(110, 1460)
    ax.set_ylim(1200, 90)
    ax.axis("off")
    axz = fig.add_axes([0.36, 0.55, 0.62, 0.4])
    axz.imshow(img)
    x0, y0 = psb_px(4.2, 12.6)
    x1, y1 = psb_px(25.6, 18.2)
    axz.set_xlim(x0, x1)
    axz.set_ylim(y1, y0)
    axz.set_xticks([])
    axz.set_yticks([])
    zoom_lines(fig, ax, axz, (x0, y0, x1 - x0, y1 - y0))
    names = ["D2", "D9", "D10", "A3", "A4", "A2", "GND", "GND"]
    what = ["P1 FL", "P2 FR", "P3 RL", "P4 RR", "P5 col.", "20 V sense", "", "(spare)"]
    for i, (n, w) in enumerate(zip(names, what)):
        px, py = psb_px(6.0 + 2.54 * i, 14.5)
        axz.text(px, y0 + 6, f"{i + 1}", ha="center", va="top", fontsize=9, color=HL, fontweight="bold")
    ax3 = fig.add_axes([0.36, 0.0, 0.62, 0.52])
    ax3.axis("off")
    ax3.set_xlim(0, 8)
    ax3.set_ylim(0, 4)
    for i, (n, w) in enumerate(zip(names, what)):
        x = i + 0.5
        ax3.text(x, 3.75, f"pin {i + 1}", ha="center", fontsize=8.5, color=HL, fontweight="bold")
        arrow(ax3, (x, 3.55), (x, 2.55), color=GND if n == "GND" else SIG, lw=2.0, ms=12)
        ax3.text(x, 2.25, n, ha="center", va="center", fontsize=11, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.25", fc="#fff6d6", ec="#b08900"))
        ax3.text(x, 1.55, w, ha="center", va="center", fontsize=8)
    ax3.text(4, 0.6, "Arrows = Dupont wire from the PSB header pin to that UNO pin (on the HW-130 shield).\n"
                     "Pin 1 is the square pad, on the LEFT when the terminals point away from you.",
             ha="center", va="center", fontsize=8.5)
    fig.text(0.01, 0.2, "J11, on the front of the PSB\n(magnified on the right)", fontsize=8.5)
    return save(fig, "j11_map.png")


def _block(ax, x, y, w, h, title, fc, sub=None, tc="#111"):
    rbox(ax, x, y, w, h, title if not sub else f"{title}\n{sub}", fc, fs=8.3, tc=tc, bold=False)


def fig_power():
    """Power path of the prototype: no PSB. Fuse + switch in the + lead, two lever-connector buses."""
    fig, ax = new(10.5, 6.6)
    ax.set_xlim(0, 134)
    ax.set_ylim(-5, 72)
    _block(ax, 8, 60, 15, 10, "POWER BANK", BOUGHT, "Nobis 90 W\none USB-C port")
    _block(ax, 30, 60, 14, 10, "PD TRIGGER", BOUGHT, "set to 20 V")
    _block(ax, 48, 67, 13, 7, "FUSE 5 A", "#fff3c4", "in-line, slow")
    _block(ax, 64, 67, 11, 7, "SWITCH", BOUGHT, "rocker")
    rbox(ax, 78, 55, 8, 16, "+20 V\nBUS\n\nlever\nconn.", "#ffd9d9", ec=C20, fs=7.5)
    rbox(ax, 78, 29, 8, 16, "GND\nBUS\n\nlever\nconn.", "#e0e0e0", ec=GND, fs=7.5)
    _block(ax, 109, 62, 15, 7, "BUCK1  5.1 V", "#ffe3c4")
    _block(ax, 109, 50, 15, 7, "BUCK2  6.0 V", "#e8dcf5")
    _block(ax, 109, 38, 15, 7, "BUCK3  7.4 V", "#ead9d3")
    _block(ax, 127, 62, 8, 7, "Pi 5\nUSB-C", "#c8e6c9", None)
    _block(ax, 127, 50, 8, 7, "PCA\nV+", "#c8e6c9", None)
    _block(ax, 127, 38, 8, 7, "HW-130\nEXT", "#c8e6c9", None)
    _block(ax, 78, 8, 28, 11, "SENSE BOARD", "#d8efd9", "(perfboard, B1)\n5 diodes, divider, 470 uF")
    _block(ax, 118, 15, 26, 7, "5 x PROXIMITY  P1-P5", "#d6e6f5", None)
    _block(ax, 118, 3, 26, 8, "UNO", "#fff6d6", "D2 D9 D10 A3 A4 A2 GND")
    arrow(ax, (15.5, 60), (23, 60), color=GND, lw=3)
    ax.text(19.2, 54.5, "5 A USB-C\ncable (W1)", ha="center", va="top", fontsize=7)
    wire(ax, [(37, 62), (39, 62), (39, 67), (41.5, 67)], C20, lw=3)
    ax.text(36, 68.5, "W2", fontsize=7)
    wire(ax, [(54.5, 67), (58.5, 67)], C20, lw=3)
    ax.text(55, 69, "W4", fontsize=7)
    wire(ax, [(69.5, 67), (78, 67), (78, 63)], C20, lw=3)
    ax.text(71, 69, "W5", fontsize=7)
    wire(ax, [(37, 58), (40, 58), (40, 29), (74, 29)], GND, lw=3)
    ax.text(41, 31, "W3", fontsize=7)
    for (y_bus, y_b, xv, n) in ((60, 63.5, 85, "W6"), (55, 51.5, 87.5, "W8"), (50, 39.5, 90, "W10")):
        wire(ax, [(82, y_bus), (xv, y_bus), (xv, y_b), (101.5, y_b)], C20, lw=2.4)
        ax.text(xv - 0.6, y_b + 0.9, n, fontsize=6.5, ha="right")
    for (y_bus, y_b, xv, n) in ((34, 60.5, 98, "W7"), (29, 48.5, 95.5, "W9"), (24, 36.5, 93, "W11")):
        wire(ax, [(82, y_bus), (xv, y_bus), (xv, y_b), (101.5, y_b)], GND, lw=2.4)
    wire(ax, [(74, 52), (60, 52), (60, 10), (64, 10)], C20, lw=2.0)
    wire(ax, [(78, 21), (78, 13.5)], GND, lw=2.0)
    ax.text(52, 17, "W38 (+)", fontsize=7, color=C20)
    ax.text(79, 17, "W39 (-)", fontsize=7)
    wire(ax, [(92, 10), (105, 15)], SIG, lw=2.0)
    ax.text(93, 14.4, "W17-21", fontsize=7)
    wire(ax, [(92, 6), (105, 3)], SIG, lw=2.0)
    ax.text(95, 1.2, "W22", fontsize=7)
    wire(ax, [(116.5, 62), (123, 62)], C51, lw=3)
    wire(ax, [(116.5, 50), (123, 50)], C6, lw=3)
    wire(ax, [(116.5, 38), (123, 38)], C74, lw=3)
    ax.text(67, -4, "Red = +20 V, black = GND, orange 5.1 V, purple 6.0 V, brown 7.4 V, blue = signals",
            ha="center", fontsize=8.5)
    return save(fig, "power_overview.png")


PI_PINS = {1: "3V3", 2: "5V", 3: "GPIO2 SDA", 4: "5V", 5: "GPIO3 SCL", 6: "GND", 7: "GPIO4", 8: "GPIO14",
           9: "GND", 10: "GPIO15", 11: "GPIO17", 12: "GPIO18", 13: "GPIO27", 14: "GND", 15: "GPIO22",
           16: "GPIO23", 17: "3V3", 18: "GPIO24", 19: "GPIO10", 20: "GND", 21: "GPIO9", 22: "GPIO25",
           23: "GPIO11", 24: "GPIO8", 25: "GND", 26: "GPIO7", 27: "ID_SD", 28: "ID_SC", 29: "GPIO5", 30: "GND",
           31: "GPIO6", 32: "GPIO12", 33: "GPIO13", 34: "GND", 35: "GPIO19", 36: "GPIO16", 37: "GPIO26",
           38: "GPIO20", 39: "GND", 40: "GPIO21"}


def fig_pi():
    fig = plt.figure(figsize=(8, 5.6))
    ax = fig.add_axes([0.0, 0.62, 0.3, 0.36])
    ax.set_aspect("equal")
    ax.axis("off")
    rect(ax, 0, 0, 85, 56, fc="#2e7d32", ec="#1b5e20")
    rect(ax, 7, 50, 51, 5, fc="#111", ec="#111", z=3)
    rect(ax, 85 - 18, 3, 20, 51, fc="#bbb", ec="#555", z=3, label="USB +\nLAN", fs=7)
    rect(ax, 6, -2, 9, 4, fc="#bbb", ec="#555", z=3)
    ax.text(10.5, -5, "USB-C power", ha="left", va="top", fontsize=7)
    circ(ax, 8.5, 52.5, 3, fc=HL, ec=HL, z=5)
    ax.text(0, 61, "pin 1 end", fontsize=8, color=HL, fontweight="bold")
    ax.text(38, 25, "Raspberry Pi 5\n(top view)", ha="center", va="center", fontsize=8, color="white")
    ax.set_xlim(-4, 92)
    ax.set_ylim(-12, 66)
    axz = fig.add_axes([0.33, 0.62, 0.67, 0.36])
    axz.set_xlim(-0.7, 19.7)
    axz.set_ylim(-1.15, 2.35)
    axz.set_aspect("equal")
    axz.set_xticks([])
    axz.set_yticks([])
    zoom_lines(fig, ax, axz, (6, 49, 53, 7))
    used = {1: I2C, 3: I2C, 5: I2C, 9: GND, 20: GND, 22: "#1565c0", 24: "#2e7d32", 26: C20}
    for n in range(1, 41):
        x, y = (n - 1) // 2, (0 if n % 2 else 1.2)
        if n == 1:
            axz.add_patch(Rectangle((x - 0.44, y - 0.44), 0.88, 0.88, fc=used[1], ec="#111", lw=1.2, zorder=3))
        else:
            axz.add_patch(Circle((x, y), 0.44, fc=used.get(n, "#f0f0f0"), ec="#111" if n in used else "#888",
                                 lw=1.2 if n in used else 0.6, zorder=3))
        axz.text(x, y, str(n), ha="center", va="center", fontsize=7.5 if n in used else 6.5, zorder=4,
                 color="white" if n in used else "#666", fontweight="bold" if n in used else "normal")
    axz.text(-0.6, 1.88, "board-edge row: even pins", fontsize=7.5, color="#555")
    axz.text(-0.6, -0.78, "inner row: odd pins (pin 1 square)", fontsize=7.5, color="#555")
    ax3 = fig.add_axes([0.0, 0.0, 1.0, 0.58])
    ax3.axis("off")
    ax3.set_xlim(0, 100)
    ax3.set_ylim(-6, 46)
    rows = [(1, "3V3", "PCA9685  VCC", I2C, "logic power only"),
            (3, "GPIO2 SDA", "PCA9685  SDA", I2C, "I2C bus 1"),
            (5, "GPIO3 SCL", "PCA9685  SCL", I2C, "I2C bus 1"),
            (9, "GND", "PCA9685  GND", GND, ""),
            (26, "GPIO7", "330 R -> RGB red leg", C20, "rgb.pins.red = 7"),
            (24, "GPIO8", "330 R -> RGB green leg", "#2e7d32", "rgb.pins.green = 8"),
            (22, "GPIO25", "330 R -> RGB blue leg", "#1565c0", "rgb.pins.blue = 25"),
            (20, "GND", "RGB common (longest) leg", GND, "common cathode")]
    for i, (pin, name, to, col, note) in enumerate(rows):
        y = 42 - i * 5.4
        ax3.add_patch(Circle((4, y), 2.0, fc=col, ec="#111", zorder=3))
        ax3.text(4, y, str(pin), ha="center", va="center", color="white", fontsize=9, fontweight="bold", zorder=4)
        ax3.text(8, y, name, va="center", fontsize=9.5, family="DejaVu Sans Mono")
        arrow(ax3, (26, y), (38, y), color=col, lw=2.4, ms=13)
        ax3.text(40, y, to, va="center", fontsize=10, fontweight="bold")
        ax3.text(80, y, note, va="center", fontsize=8.5, color="#555")
    ax3.text(0, -3.5, "Never connect anything to pins 2 / 4 (5 V): the Pi is powered only through its USB-C port.",
             fontsize=9, color=C20)
    return save(fig, "pi_header.png")

def fig_pca():
    fig, ax = new(10, 5.4)
    ax.set_xlim(-40, 150)
    ax.set_ylim(-36, 66)
    rect(ax, 0, 0, 80, 30, fc="#1e5fa8", ec="#0b2f5a")
    ax.text(40, 26, "PCA9685 16-channel board (top view)", color="white", ha="center", va="center", fontsize=8)
    names = ["GND", "OE", "SCL", "SDA", "VCC", "V+"]
    cols = [GND, None, I2C, I2C, I2C, None]
    pins = ["Pi pin 9", "", "Pi pin 5", "Pi pin 3", "Pi pin 1", ""]
    for i, (n, c, pn) in enumerate(zip(names, cols, pins)):
        y = 24 - i * 3.8
        circ(ax, 3, y, 2.4, fc="#e7c55a", ec="#555", z=4)
        ax.text(5.5, y, n, color="white", va="center", fontsize=6.8, zorder=5)
        if c:
            wire(ax, [(3, y), (-16, y)], c, lw=2.4, z=3)
            ax.text(-17, y, pn, ha="right", va="center", fontsize=8.5, fontweight="bold")
        else:
            ax.text(-17, y, "(empty)", ha="right", va="center", fontsize=7.5, color="#777")
    # V+ terminal block (top middle)
    rect(ax, 34, 30, 12, 6, fc="#2e7d32", ec="#1b5e20", z=3)
    ax.text(37, 33, "+", color="white", ha="center", va="center", fontsize=10, fontweight="bold", zorder=4)
    ax.text(43, 33, "-", color="white", ha="center", va="center", fontsize=12, fontweight="bold", zorder=4)
    wire(ax, [(37, 36), (37, 58), (62, 58)], C6, lw=3)
    wire(ax, [(43, 36), (43, 51), (62, 51)], GND, lw=3)
    ax.text(64, 58, "Buck2 OUT +  (6.0 V)", va="center", fontsize=9, fontweight="bold", color=C6)
    ax.text(64, 51, "Buck2 OUT -", va="center", fontsize=9, fontweight="bold")
    rect(ax, 48, 40, 6, 9, fc="#333", ec="#000", z=4)
    ax.text(51, 44.5, "2200uF", rotation=90, color="white", ha="center", va="center", fontsize=5.5, zorder=5)
    callout(ax, (54, 44), (100, 42), "2200 uF / 16 V on the same terminal:\nlong leg to +, stripe to -", n=1,
            fs=8)
    # servo header block: 16 columns x 3 rows along the bottom edge
    for ch in range(16):
        x = 18 + ch * 3.8
        for r_, c in enumerate(("#e7c55a", "#d32f2f", "#111")):
            circ(ax, x, 14 - r_ * 3.6, 2.4, fc=c if ch < 4 else "#9e9e9e", ec="#333", z=4)
        ax.text(x, 18, str(ch), ha="center", va="bottom", fontsize=6.5, color="white", zorder=5,
                fontweight="bold" if ch < 4 else "normal")
    for r_, t in enumerate(("PWM", "V+", "GND")):
        ax.text(80.5, 14 - r_ * 3.6, t, va="center", fontsize=6.5, color="#111")
    ax.add_patch(Rectangle((15.5, 4.6), 16.2, 15.6, fc="none", ec=HL, lw=2.0, zorder=6))
    callout(ax, (24, 4.6), (-38, -10), "CH0 base, CH1 shoulder, CH2 elbow, CH3 gripper", n=2, fs=8.5)
    callout(ax, (31.7, 7), (100, 14), "Plug each servo with the BROWN wire\non the GND row (board edge),\n"
                                    "orange on the PWM row", n=3, fs=8.5)
    for i, (c, t) in enumerate((("#ff9800", "orange\nsignal"), ("#d32f2f", "red\n+"), ("#6d4c41", "brown\nGND"))):
        rect(ax, 100 + i * 8, -28, 7, 11, fc=c, ec="#333", z=3)
        ax.text(103.5 + i * 8, -30, t, ha="center", va="top", fontsize=7)
    ax.text(112, -14, "servo plug", fontsize=8, ha="center")
    ax.text(-38, -18, "Channel numbers are printed on the board.\nSome boards put channel 0 at the other end:\n"
                    "follow the print, not this drawing.", fontsize=7.8, color="#555", va="top")
    return save(fig, "pca9685.png")


def fig_hw130():
    fig, ax = new(10, 6.6)
    ax.set_xlim(-62, 160)
    ax.set_ylim(-50, 90)
    rect(ax, 0, 0, 100, 54, fc="#1d4f91", ec="#0b2747", lw=1.5)
    ax.text(50, 30, "HW-130 shield on the UNO\n(simplified: find each part\nby its printed label)",
            ha="center", va="center", color="white", fontsize=8.5)
    rect(ax, 0, 8, 9, 38, fc="#2e7d32", ec="#1b5e20", z=3)
    for i, t in enumerate(("M1", "M1", "GND", "M2", "M2")):
        ax.text(4.5, 42 - i * 8, t, color="white", ha="center", va="center", fontsize=6.5, zorder=4)
    rect(ax, 91, 8, 9, 38, fc="#2e7d32", ec="#1b5e20", z=3)
    for i, t in enumerate(("M4", "M4", "GND", "M3", "M3")):
        ax.text(95.5, 42 - i * 8, t, color="white", ha="center", va="center", fontsize=6.5, zorder=4)
    mot = [("M1 front-left", 38, -1), ("M2 rear-left", 14, -1), ("M4 front-right", 38, 1), ("M3 rear-right", 14, 1)]
    for t, y, sg in mot:
        x = 0 if sg < 0 else 100
        tx = -36 if sg < 0 else 136
        wire(ax, [(x, y), (tx + (13 if sg < 0 else -13), y)], "#6d4c41", lw=2.2)
        rbox(ax, tx, y, 26, 7, t, "#f2c14e", fs=8)
    ax.text(-36, 26, "the GND terminal\nin the middle\nstays empty", ha="center", va="center", fontsize=7,
            color="#555")
    # EXT_PWR + jumper
    rect(ax, 14, 0, 12, 7, fc="#2e7d32", ec="#1b5e20", z=3, label="EXT_PWR\n+M  GND", fs=5.5, tc="white")
    rect(ax, 29, 1, 6, 5, fc="#111", ec="#000", z=3)
    ax.plot([27, 37], [-1, 8], color=C20, lw=3, zorder=6)
    ax.plot([27, 37], [8, -1], color=C20, lw=3, zorder=6)
    callout(ax, (36, 3), (40, -14), "PWR jumper: PULL IT OFF", n=1, fs=9, tc=C20)
    wire(ax, [(17, 0), (17, -30), (-10, -30)], C74, lw=3)
    wire(ax, [(23, 0), (23, -36), (-10, -36)], GND, lw=3)
    ax.text(-12, -30, "Buck3 OUT + (7.4 V)", ha="right", va="center", fontsize=8.5, color=C74, fontweight="bold")
    ax.text(-12, -36, "Buck3 OUT -", ha="right", va="center", fontsize=8.5, fontweight="bold")
    # servo headers + D2 pad (top edge)
    for j, lab in enumerate(("SERVO_2", "SERVO_1")):
        x0 = 16 + j * 18
        for k, c in enumerate(("#111", "#d32f2f", "#e7c55a")):
            circ(ax, x0 + k * 3.2, 49, 2.4, fc=c, ec="#333", z=4)
        ax.text(x0 + 3.2, 44.5, lab, ha="center", va="top", fontsize=6, color="white", zorder=5)
        ax.text(x0 + 6.4, 52, "S", ha="center", va="bottom", fontsize=6.5, color="white", zorder=5)
    circ(ax, 72, 49, 2.4, fc="#e7c55a", ec="#333", z=4)
    ax.text(72, 52, "2", ha="center", va="bottom", fontsize=7, color="white", zorder=5)
    callout(ax, (22.4, 50.5), (-58, 71), "SERVO_2 signal pin S = D9  <- J11 pin 2 (P2)", n=2, fs=8.3)
    callout(ax, (40.4, 50.5), (-58, 82), "SERVO_1 signal pin S = D10 <- J11 pin 3 (P3)", n=3, fs=8.3)
    callout(ax, (72, 50.5), (78, 82), "Pad 2 = D2 <- J11 pin 1 (P1)", n=4, fs=8.3)
    ax.text(-58, -42, "Use ONLY the S pin of each SERVO header: never its +5V or - pins.", fontsize=7.8, color=C20)
    # analog block (A0-A5 with 5V and GND rows)
    for i, t in enumerate(("A0", "A1", "A2", "A3", "A4", "A5")):
        x = 50 + i * 6
        ax.text(x, 15.5, t, ha="center", fontsize=6.3, color="white", zorder=5)
        for r_, c in enumerate(("#e7c55a", "#d32f2f", "#111")):
            circ(ax, x, 12 - r_ * 4, 2.4, fc=c, ec="#333", z=4)
    for r_, t in enumerate(("signal", "5V", "GND")):
        ax.text(85, 12 - r_ * 4, t, va="center", fontsize=6, color="white", zorder=5)
    ax.add_patch(Rectangle((46.5, 1.5), 37, 17, fc="none", ec=HL, lw=2.0, zorder=6))
    ax3 = ["A0  <- HC-SR04 Trig", "A1  <- HC-SR04 Echo", "A2  <- J11 pin 6 (20 V sense)", "A3  <- J11 pin 4 (P4)",
           "A4  <- J11 pin 5 (P5)", "A5  spare", "5V row  -> HC-SR04 VCC", "GND row -> HC-SR04 GND, J11 pin 7"]
    ax.text(104, -6, "\n".join(ax3), fontsize=8.2, va="top", family="DejaVu Sans Mono",
            bbox=dict(boxstyle="round,pad=0.4", fc="white", ec=HL, lw=1.4))
    arrow(ax, (104, -8), (83.5, 6), color=HL, lw=1.8, ms=12)
    bubble(ax, 101, -4, 5)
    ax.text(-58, -47, "If the A0-A5 holes have no pins, solder in a 3 x 6 male header (or straight pins).",
            fontsize=7.8, color="#555")
    return save(fig, "hw130.png")


def fig_sensor_wiring():
    fig, ax = new(10, 4.8)
    ax.set_xlim(0, 120)
    ax.set_ylim(0, 56)
    rect(ax, 2, 22, 30, 10, fc="#c0c6cc", ec="#333", label="M12 proximity sensor", fs=8)
    rect(ax, 0, 23, 2, 8, fc="#ff8a80", ec="#333")
    for y, c, t in ((30, "#795548", "BROWN  +V"), (27, "#1565c0", "BLUE    0 V"), (24, "#111", "BLACK  signal")):
        wire(ax, [(32, y), (60, y)], c, lw=3)
        ax.text(36, y + 1.2, t, fontsize=7.5, color=c)
    rect(ax, 60, 21, 14, 12, fc="#d8efd9", ec="#1b5e20", z=3)
    for i, (y, t) in enumerate(((30, "+"), (27, "-"), (24, "S"))):
        circ(ax, 64, y, 2, fc="#ddd", ec="#333", z=4)
        ax.text(68.5, y, t, color="#111", fontsize=9, fontweight="bold", va="center", zorder=5)
    ax.text(67, 36, "sense board\nterminal P1..P5", ha="center", fontsize=8.5, fontweight="bold")
    ax.text(84, 31, "on the sense board:\none diode per sensor", ha="center", fontsize=7.5)
    wire(ax, [(74, 24), (80, 24)], "#111", lw=2)
    ax.add_patch(Polygon([(80, 24), (84, 26), (84, 22)], fc="#111", zorder=5))
    ax.plot([80, 80], [22, 26], color="#111", lw=2.6)
    ax.text(80, 19.6, "band", ha="center", fontsize=7)
    wire(ax, [(84, 24), (96, 24)], SIG, lw=2)
    rbox(ax, 107, 24, 22, 8, "header J11 -> UNO pin\n(INPUT_PULLUP)", "#fff6d6", fs=7.6)
    table = ["P1 front-left  -> J11 pin 1 -> D2", "P2 front-right -> J11 pin 2 -> D9",
             "P3 rear-left   -> J11 pin 3 -> D10", "P4 rear-right  -> J11 pin 4 -> A3",
             "P5 column      -> J11 pin 5 -> A4"]
    for i, t in enumerate(table):
        ax.text(2, 14 - i * 3.2, t, fontsize=8.5, family="DejaVu Sans Mono")
    ax.text(62, 14, "LOW at the UNO pin = metal under the sensor.\nA broken wire reads HIGH = 'edge' = robot "
                    "stops (safe).\nCable too short? Extend with 22 AWG, solder +\nheat-shrink, "
                    "keep the colours.", fontsize=8.3, va="top")
    ax.text(2, 40, "Sensor (5 x the same)", fontsize=9, fontweight="bold")
    ax.set_xlim(0, 120)
    ax.set_ylim(0, 44)
    return save(fig, "sensor_wiring.png")


def fig_ultrasonic():
    fig, ax = new(8, 3.2)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 40)
    rect(ax, 2, 8, 40, 20, fc="#1565c0", ec="#0b3c66")
    circ(ax, 12, 20, 12, fc="#ccc", ec="#555", z=3)
    circ(ax, 32, 20, 12, fc="#ccc", ec="#555", z=3)
    ax.text(22, 30, "HC-SR04 (back view, pins down)", ha="center", fontsize=8)
    pins = [("VCC", "5V row (shield)", "#d32f2f"), ("Trig", "A0", SIG), ("Echo", "A1", SIG), ("GND", "GND row", GND)]
    for i, (p, to, c) in enumerate(pins):
        x = 14 + i * 5.3
        rect(ax, x - 0.6, 4, 1.2, 4, fc="#e7c55a", ec="#555", z=3)
        ax.text(x, 2.5, p, ha="center", va="top", fontsize=7)
        wire(ax, [(x, 4), (x, -2 + 0), (x, -2)], c, lw=0)
        y = 32 - i * 7
        wire(ax, [(x, 8), (x, 8)], c)
        arrow(ax, (48, y), (62, y), color=c, lw=2, ms=12)
        ax.text(46, y, p, ha="right", va="center", fontsize=9, fontweight="bold", color=c)
        ax.text(64, y, to, va="center", fontsize=9.5, fontweight="bold")
    ax.text(64, 3, "4-wire female Dupont lead", fontsize=8, color="#555")
    return save(fig, "ultrasonic.png")


def fig_usb():
    fig, ax = new(10, 4.6)
    ax.set_xlim(0, 120)
    ax.set_ylim(0, 54)
    rect(ax, 4, 6, 40, 42, fc="#2e7d32", ec="#1b5e20")
    ax.text(14, 27, "Pi 5", color="white", fontsize=11, fontweight="bold", ha="center")
    rect(ax, 30, 28, 14, 18, fc="#bbb", ec="#555", z=3)
    rect(ax, 30, 8, 14, 18, fc="#bbb", ec="#555", z=3)
    ports = [(31, 38, "#1565c0", "USB3 blue, TOP", "Front camera (its USB/OTG port)"),
             (31, 30, "#1565c0", "USB3 blue, BOTTOM", "USB webcam (backup, optional)"),
             (31, 18, "#111", "USB2 black, TOP", "Wrist camera (its USB/OTG port)"),
             (31, 10, "#111", "USB2 black, BOTTOM", "Arduino UNO (USB-B)")]
    for x, y, c, name, to in ports:
        rect(ax, x, y - 2.5, 12, 5, fc=c, ec="#333", z=4)
        wire(ax, [(44, y), (60, y)], "#444", lw=2.2)
        arrow(ax, (60, y), (66, y), color="#444", lw=2.2, ms=12)
        ax.text(68, y, f"{to}", va="center", fontsize=9.2, fontweight="bold")
        ax.text(46, y + 1.6, name, fontsize=6.8, color="#333")
    ax.text(30, 50, "Colour decides USB2/USB3; the two stacks are side by side.", fontsize=8)
    rect(ax, 2, 1, 8, 4, fc="#bbb", ec="#555", z=3)
    arrow(ax, (25, 1.5), (10.5, 3), color=C51, lw=2.4, ms=12)
    ax.text(26, 1.5, "USB-C power-in  <-  Buck1 5.1 V (USB-C lead or pigtail)", va="center", fontsize=8.5,
            color=C51, fontweight="bold")
    return save(fig, "usb.png")


def fig_rgb():
    fig, ax = new(8, 3.2)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 36)
    circ(ax, 12, 26, 14, fc="#f5f5f5", ec="#777", z=3)
    ax.text(12, 26, "RGB\nLED", ha="center", va="center", fontsize=7.5, zorder=4)
    legs = [("R", 7, 12, C20, "330 R  ->  Pi pin 26 (GPIO7)"), ("K", 10.5, 6, GND, "Pi pin 20 (GND)  - longest leg"),
            ("G", 14, 12, "#2e7d32", "330 R  ->  Pi pin 24 (GPIO8)"), ("B", 17.5, 12, "#1565c0",
                                                                        "330 R  ->  Pi pin 22 (GPIO25)")]
    for i, (t, x, ybot, c, to) in enumerate(legs):
        wire(ax, [(x, 19), (x, ybot)], "#999", lw=2)
        ax.text(x, ybot - 2, t, ha="center", va="top", fontsize=8, fontweight="bold")
        y = 31 - i * 7
        arrow(ax, (26, y), (34, y), color=c, lw=2, ms=11)
        ax.text(23, y, t, ha="center", va="center", fontsize=9, fontweight="bold", color=c)
        ax.text(36, y, to, va="center", fontsize=9)
    ax.text(36, 3, "Common-cathode LED. Leg order R-K-G-B is the usual one: check yours with a\n"
                   "multimeter diode test (red probe on R/G/B, black on the long leg).", fontsize=7.8,
            color="#555")
    return save(fig, "rgb_led.png")


def fig_psb_solder():
    img = plt.imread(os.path.join(CAD, "psb_top.png"))
    fig = plt.figure(figsize=(10, 6.0))
    ax = fig.add_axes([0.0, 0.0, 0.58, 1.0])
    ax.imshow(img)
    ax.set_xlim(110, 1460)
    ax.set_ylim(1200, 90)
    ax.axis("off")
    order = [("R1 47k, R2 10k, R3 10k", (29.0, 32.4)), ("D1-D5 1N5817", (9.6, 32.0)),
             ("C2 100 nF", (27.5, 22.0)), ("J11 header", (14.9, 14.5)), ("D6 LED", (22.3, 21.0)),
             ("C1, C4 220 uF", (8.0, 22.6)), ("J6-J10 terminals", (26, 43.5)), ("J1-J5 terminals", (31, 6)),
             ("F1 fuse holder", (42.5, 17))]
    for i, (t, (x, y)) in enumerate(order):
        px, py = psb_px(x, y)
        bubble(ax, px, py, i + 1, fs=10)
    ax2 = fig.add_axes([0.6, 0.0, 0.4, 1.0])
    ax2.axis("off")
    txt = ["Solder the low parts first (numbers on the photo):", "",
           "1  R1 47k (yellow-violet-orange) = LEFT of the pair,\n    R2 10k = right of the pair, R3 10k = single one",
           "2  D1-D5: the silver BAND goes to the end",
           "    marked 'K' (square pad)",
           "3  C2 100 nF (either way round)",
           "4  J11 8-pin header, short pins into the board",
           "5  D6 LED: FLAT side / short leg on the square pad",
           "6  C1, C4: long leg (+) into the '+' marked hole,",
           "    the stripe (-) to the other hole",
           "7  Sensor terminals J6-J10: openings face the",
           "    near board edge",
           "8  Power terminals J1-J5: openings face the",
           "    top edge",
           "9  Fuse holder F1, then click in the 5 A fuse", "",
           "Then check with the meter (power OFF):",
           "-  J1 '+' to J1 '-': must NOT beep",
           "-  J3 '+' to J3 '-': no steady beep (a short chirp",
           "    while the capacitors charge is normal)",
           "-  J3 '+', J4 '+', J5 '+', sensor '+': all beep",
           "    to each other (same 20 V rail)",
           "-  J1 '+' to J3 '+': beeps only with the fuse in",
           "    and the J2 terminals bridged (switch ON)"]
    ax2.text(0, 0.98, "\n".join(txt), va="top", fontsize=8.7, linespacing=1.32, family="DejaVu Sans")
    return save(fig, "psb_solder.png")


def fig_sense_board():
    """Hand-wired perfboard that replaces the PSB in the prototype. Layout guide, not to scale."""
    fig = plt.figure(figsize=(8.0, 5.6))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_aspect("equal")
    ax.axis("off")
    rect(ax, 0, 0, 104, 64, fc="#f3e9c6", ec="#9c8a4a", lw=1.5, z=0)
    for gx in range(3, 104, 4):
        for gy in range(3, 64, 4):
            ax.plot(gx, gy, ".", color="#c8b77a", ms=1.6, zorder=0)
    red, blk = 58, 52
    wire(ax, [(9, red), (86, red)], C20, lw=3.2, z=3)
    wire(ax, [(9, blk), (100, blk), (100, 8), (95, 8)], GND, lw=3.2, z=3)
    ax.text(30, red + 2, "+20 V rail (bare tinned wire)", fontsize=7.5, color=C20)
    ax.text(30, blk - 3.4, "GND rail", fontsize=7.5, color=GND)
    rect(ax, 1, 49, 6, 12, fc="#2e7d32", ec="#1b5e20", z=4)                         # feed terminal
    for y, c in ((red, C20), (blk, GND)):
        circ(ax, 4, y, 2.2, fc="#ddd", z=5)
        wire(ax, [(4, y), (9, y)], c, lw=3.2, z=3)
    ax.text(4, 63, "IN", ha="center", fontsize=7.5, fontweight="bold")
    circ(ax, 15, (red + blk) / 2, 5.4, fc="#283593", ec="#111", z=5)                 # 470 uF
    ax.text(15, (red + blk) / 2, "470u", color="white", ha="center", va="center", fontsize=5.8, zorder=6)
    for y in (red, blk):
        circ(ax, 15, y, 1.2, fc="#111", ec="#111", z=6)
    xs = [10 + 15 * i for i in range(5)]
    hdr_x, pin_y = 88, [44 - 3.2 * k for k in range(8)]
    for i, x0 in enumerate(xs):
        rect(ax, x0 - 2.5, 1, 12, 8, fc="#2e7d32", ec="#1b5e20", z=4)
        for k, (dx, t, c) in enumerate(((0, "+", C20), (3.5, "-", GND), (7, "S", SIG))):
            circ(ax, x0 + dx, 5, 2.0, fc="#ddd", z=5)
            ax.text(x0 + dx, 10.6, t, ha="center", fontsize=7, fontweight="bold", zorder=6)
        ax.text(x0 + 3.5, -2.2, f"P{i + 1}", ha="center", va="top", fontsize=8.5, fontweight="bold")
        wire(ax, [(x0, 6), (x0, red)], C20, lw=1.5, z=2)
        wire(ax, [(x0 + 3.5, 6), (x0 + 3.5, blk)], GND, lw=1.5, z=2)
        circ(ax, x0, red, 1.2, fc="#111", ec="#111", z=6)
        circ(ax, x0 + 3.5, blk, 1.2, fc="#111", ec="#111", z=6)
        sx = x0 + 7                                                                   # diode, band at the bottom
        wire(ax, [(sx, 6), (sx, 15)], "#111", lw=1.5, z=3)
        rect(ax, sx - 1.3, 15, 2.6, 7, fc="#222", ec="#111", z=5)
        rect(ax, sx - 1.3, 15, 2.6, 1.4, fc="#ddd", ec="#111", z=6)
        wire(ax, [(sx, 22), (sx, pin_y[i]), (hdr_x, pin_y[i])], SIG, lw=1.5, z=3)
    # header J11
    rect(ax, hdr_x - 2, pin_y[-1] - 2, 4, pin_y[0] - pin_y[-1] + 4, fc="#222", ec="#111", z=5)
    for k, y in enumerate(pin_y):
        circ(ax, hdr_x, y, 1.6, fc="#e0c060", ec="#7a6000", z=6)
        ax.text(hdr_x - 3.4, y + 0.9, str(k + 1), ha="right", fontsize=6.5, zorder=7)
    ax.text(hdr_x, pin_y[0] + 4.4, "J11", ha="center", fontsize=8, fontweight="bold")
    # divider: R1 from +20 V to node, R2 + 100 nF node to GND; node -> pin 6; pin 7 -> GND
    nx = 95
    wire(ax, [(86, red), (nx, red), (nx, 47)], C20, lw=1.5, z=3)
    rect(ax, nx - 1.3, 36, 2.6, 11, fc="#e6c98a", ec="#7a5c1a", z=5, label="R1", fs=5.5, rot=90)
    wire(ax, [(nx, 36), (nx, pin_y[5])], SIG, lw=1.5, z=3)
    wire(ax, [(nx, pin_y[5]), (hdr_x, pin_y[5])], SIG, lw=1.5, z=3)
    circ(ax, nx, pin_y[5], 1.2, fc="#111", ec="#111", z=6)
    rect(ax, nx - 1.3, 14, 2.6, 11, fc="#e6c98a", ec="#7a5c1a", z=5, label="R2", fs=5.5, rot=90)
    wire(ax, [(nx, pin_y[5]), (nx, 25)], SIG, lw=1.5, z=3)
    wire(ax, [(nx, 14), (nx, 8)], GND, lw=1.5, z=3)
    wire(ax, [(nx, 29), (98, 29)], SIG, lw=1.2, z=3)
    rect(ax, 97.2, 25.5, 1.6, 3.5, fc="#f9a825", ec="#7a5c1a", z=5)
    wire(ax, [(98, 25.5), (98, 20), (100, 20)], GND, lw=1.2, z=3)
    ax.text(101.5, 31, "100n", fontsize=6, rotation=90, va="bottom")
    wire(ax, [(hdr_x, pin_y[6]), (91.5, pin_y[6]), (91.5, 8), (95, 8)], GND, lw=1.5, z=3)
    for x, y in ((100, 20), (95, 8)):
        circ(ax, x, y, 1.2, fc="#111", ec="#111", z=6)
    ax.set_xlim(-3, 108)
    ax.set_ylim(-7, 68)
    ax.text(0, 66.5, "Sense board, parts side (layout guide, not to scale). Dots = soldered joints; crossings without a dot do NOT touch", fontsize=8.5, fontweight="bold")
    return save(fig, "sense_board.png")


ALL = [fig_cover_labels, fig_orientation, fig_deck1, fig_motor_corner, fig_sensor_mount, fig_p5_bumper,
       fig_stack, fig_deck2, fig_psb_map, fig_j11, fig_power, fig_pi, fig_pca, fig_hw130, fig_sensor_wiring,
       fig_ultrasonic, fig_usb, fig_rgb, fig_psb_solder, fig_sense_board]

if __name__ == "__main__":
    for f in ALL:
        print(f())
