"""Quick picture manual: put the FEF-AI 4SD robot together on an open chassis (before the printed parts arrive).

    .venv/bin/python docs/manual/quick/build_quick_manual.py

Writes quick_assembly.html next to this file and prints it to FEF-AI_4SD_Quick_Assembly.pdf with headless Chrome.
Positions (mm, chassis centre, +x forward, +y left, z up) come from the Fusion "robot" model as exported to
data/sim/robot_geometry.json; wiring from docs/HARDWARE_BUILD.md §4, §5, §10 and config.json (servo channels).
"""
import datetime
import html
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT_HTML = HERE / "quick_assembly.html"
OUT_PDF = HERE / "FEF-AI_4SD_Quick_Assembly.pdf"
CHROME = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"

# colours
C = {
    "deck": "#eef0f3", "deck_edge": "#9aa3ad", "power": "#f4a340", "compute": "#4a90d9", "motor": "#8a8f98",
    "sensor": "#3fae6a", "weight": "#4b4f57", "arm": "#9b6bd6", "wheel": "#2d2f33", "cam": "#e05d8c",
    "v20": "#d32f2f", "gnd": "#1a1a1a", "sig": "#1e6fd9", "v5": "#ef6c00", "v6": "#c2185b", "v7": "#8e24aa",
    "ink": "#1a1a1a", "grey": "#6b7280", "go": "#16a34a", "warn": "#dc2626", "dash": "#b6bcc4",
}


def e(t):
    return html.escape(str(t))


# ----------------------------------------------------------------------------------------------- svg helpers
class TopView:
    """Robot top view: front to the right, left side at the top of the page."""

    def __init__(self, w, h, scale, ox, oy):
        self.w, self.h, self.s, self.ox, self.oy = w, h, scale, ox, oy
        self.parts = []

    def P(self, x, y):
        return self.ox + x * self.s, self.oy - y * self.s

    def rect(self, x0, x1, y0, y1, fill, stroke="#333", sw=1.2, dash=None, rx=3, op=1.0, label=None, fs=12,
             lc="#fff"):
        ax, ay = self.P(x0, y1)
        bx, by = self.P(x1, y0)
        d = f' stroke-dasharray="{dash}"' if dash else ""
        s = (f'<rect x="{ax:.1f}" y="{ay:.1f}" width="{bx - ax:.1f}" height="{by - ay:.1f}" rx="{rx}" '
             f'fill="{fill}" fill-opacity="{op}" stroke="{stroke}" stroke-width="{sw}"{d}/>')
        if label:
            cx, cy = (ax + bx) / 2, (ay + by) / 2
            lines = label.split("\n")
            for i, ln in enumerate(lines):
                yy = cy + (i - (len(lines) - 1) / 2) * (fs + 2) + fs * 0.35
                s += (f'<text x="{cx:.1f}" y="{yy:.1f}" font-size="{fs}" font-weight="700" fill="{lc}" '
                      f'text-anchor="middle">{e(ln)}</text>')
        self.parts.append(s)
        return self

    def circle(self, x, y, r_mm, fill, stroke="#333", label=None, fs=10, lc="#fff"):
        cx, cy = self.P(x, y)
        s = f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_mm * self.s:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="1.2"/>'
        if label:
            s += (f'<text x="{cx:.1f}" y="{cy + fs * 0.35:.1f}" font-size="{fs}" font-weight="700" fill="{lc}" '
                  f'text-anchor="middle">{e(label)}</text>')
        self.parts.append(s)
        return self

    def callout(self, target, tx, ty, text, color=None, anchor="start", fs=13):
        """Label box at page point (tx, ty) (anchor = which side of the box tx is), arrow from the box edge to the
        target: a robot point (x, y) or a robot rect (x0, x1, y0, y1), where the arrow stops at the rect's edge."""
        color = color or C["ink"]
        bx, by, bw, bh = box_rect(tx, ty, text, anchor, fs)
        bc = (bx + bw / 2, by + bh / 2)
        if len(target) == 4:
            x0, x1, y0, y1 = target
            ax, ay = self.P(x0, y1)
            cx2, cy2 = self.P(x1, y0)
            tc = ((ax + cx2) / 2, (ay + cy2) / 2)
            end = clip(tc, bc, (ax, ay, cx2 - ax, cy2 - ay), pad=1)
        else:
            tc = self.P(*target)
            d = max(1e-6, ((bc[0] - tc[0]) ** 2 + (bc[1] - tc[1]) ** 2) ** 0.5)
            end = (tc[0] + (bc[0] - tc[0]) * 24 / d, tc[1] + (bc[1] - tc[1]) * 24 / d)   # stop short of small parts
        start = clip(bc, tc, (bx, by, bw, bh), pad=0)
        self.parts.append(arrow(start[0], start[1], end[0], end[1], color))
        self.parts.append(label_box(tx, ty, text, color, anchor, fs))
        return self

    def raw(self, s):
        self.parts.append(s)
        return self

    def svg(self):
        return (f'<svg viewBox="0 0 {self.w} {self.h}" width="100%" xmlns="http://www.w3.org/2000/svg" '
                f'font-family="Helvetica, Arial, sans-serif">{DEFS}{"".join(self.parts)}</svg>')


DEFS = "<defs>" + "".join(
    f'<marker id="ah{k}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
    f'<path d="M0,0 L10,5 L0,10 z" fill="{v}"/></marker>'
    for k, v in C.items() if k in ("ink", "go", "warn", "v20", "gnd", "sig", "v5", "v6", "v7", "grey", "power",
                                   "compute", "sensor", "arm", "cam", "motor")) + "</defs>"


def _mk(color):
    for k, v in C.items():
        if v == color:
            return k
    return "ink"


def arrow(x0, y0, x1, y1, color=None, sw=2.0, dash=None, both=False):
    color = color or C["ink"]
    k = _mk(color)
    d = f' stroke-dasharray="{dash}"' if dash else ""
    st = f' marker-start="url(#ah{k})"' if both else ""
    return (f'<line x1="{x0:.1f}" y1="{y0:.1f}" x2="{x1:.1f}" y2="{y1:.1f}" stroke="{color}" stroke-width="{sw}"'
            f'{d}{st} marker-end="url(#ah{k})"/>')


def box_rect(x, y, text, anchor="start", fs=13):
    lines = text.split("\n")
    w = max(len(ln) for ln in lines) * fs * 0.56 + 14
    h = len(lines) * (fs + 3) + 8
    bx = x - (w if anchor == "end" else w / 2 if anchor == "middle" else 0)
    return bx, y - h / 2, w, h


def clip(inside, toward, rect, pad=0):
    """Point where the segment inside -> toward leaves rect (x, y, w, h)."""
    (x0, y0), (x1, y1) = inside, toward
    rx, ry, rw, rh = rect
    dx, dy = x1 - x0, y1 - y0
    t = 1.0
    if dx:
        t = min(t, ((rx + rw + pad - x0) if dx > 0 else (rx - pad - x0)) / dx)
    if dy:
        t = min(t, ((ry + rh + pad - y0) if dy > 0 else (ry - pad - y0)) / dy)
    t = max(0.0, t)
    return x0 + dx * t, y0 + dy * t


def label_box(x, y, text, color, anchor="start", fs=13):
    lines = text.split("\n")
    bx, by, w, h = box_rect(x, y, text, anchor, fs)
    s = (f'<rect x="{bx:.1f}" y="{by:.1f}" width="{w:.1f}" height="{h:.1f}" rx="6" fill="#fff" stroke="{color}" '
         f'stroke-width="1.8"/>')
    for i, ln in enumerate(lines):
        bold = "700" if i == 0 else "400"
        s += (f'<text x="{bx + 7:.1f}" y="{by + 4 + (i + 1) * (fs + 3) - 4:.1f}" font-size="{fs}" font-weight="{bold}" '
              f'fill="{C["ink"] if i else color}">{e(ln)}</text>')
    return s


def text(x, y, t, fs=13, color=None, weight="400", anchor="start"):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{fs}" font-weight="{weight}" fill="{color or C["ink"]}" '
            f'text-anchor="{anchor}">{e(t)}</text>')


def box(x, y, w, h, fill, label=None, fs=13, lc="#fff", stroke="#333", rx=6, sub=None, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    s = f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="1.4"{d}/>'
    if label:
        lines = label.split("\n")
        tot = len(lines) + (1 if sub else 0)
        for i, ln in enumerate(lines):
            yy = y + h / 2 + (i - (tot - 1) / 2) * (fs + 3) + fs * 0.35
            s += f'<text x="{x + w / 2}" y="{yy:.1f}" font-size="{fs}" font-weight="700" fill="{lc}" text-anchor="middle">{e(ln)}</text>'
        if sub:
            yy = y + h / 2 + (len(lines) - (tot - 1) / 2) * (fs + 3) + fs * 0.35
            s += f'<text x="{x + w / 2}" y="{yy:.1f}" font-size="{fs - 2}" fill="{lc}" text-anchor="middle">{e(sub)}</text>'
    return s


def wire(points, color, sw=3.0, label=None, lpos=0.5, dash=None, end_arrow=True):
    pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    d = f' stroke-dasharray="{dash}"' if dash else ""
    me = f' marker-end="url(#ah{_mk(color)})"' if end_arrow else ""
    s = f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="{sw}" stroke-linejoin="round"{d}{me}/>'
    if label:
        i = min(len(points) - 2, int(lpos * (len(points) - 1)))
        (x0, y0), (x1, y1) = points[i], points[i + 1]
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        w = len(label) * 7.0 + 10
        s += f'<rect x="{mx - w / 2:.1f}" y="{my - 10:.1f}" width="{w:.1f}" height="18" rx="4" fill="#fff" stroke="{color}" stroke-width="1.2"/>'
        s += f'<text x="{mx:.1f}" y="{my + 3.5:.1f}" font-size="12" font-weight="700" fill="{color}" text-anchor="middle">{e(label)}</text>'
    return s


def svg(w, h, body):
    return (f'<svg viewBox="0 0 {w} {h}" width="100%" xmlns="http://www.w3.org/2000/svg" '
            f'font-family="Helvetica, Arial, sans-serif">{DEFS}{body}</svg>')


def front_arrow(tv, y_page=None):
    x = tv.w / 2
    return (text(x - 70, 26, "REAR", 15, C["grey"], "700", "end") + arrow(x - 60, 21, x + 60, 21, C["go"], 4)
            + text(x + 70, 26, "FRONT", 17, C["go"], "700"))


def legend(items, x=10, y=12):
    s, cx = "", x
    for col, name in items:
        s += f'<rect x="{cx}" y="{y - 10}" width="14" height="14" rx="3" fill="{col}" stroke="#333" stroke-width="0.8"/>'
        s += text(cx + 19, y + 1, name, 12, C["grey"])
        cx += 30 + len(name) * 6.6
    return s


# ----------------------------------------------------------------------------------------------- the robot
DECK = (-100, 100, -50, 50)
MOTORS = {"M1 FL": (7, 77, 28, 50), "M2 RL": (-77, -7, 28, 50), "M3 RR": (-77, -7, -50, -28),
          "M4 FR": (7, 77, -50, -28)}
WHEELS = [(34, 98, 54, 80), (-98, -34, 54, 80), (-98, -34, -80, -54), (34, 98, -80, -54)]
STANDOFFS = [(75, 46), (75, -46), (-75, 46), (-75, -46), (60, 46), (60, -46)]


def deck(tv, dashed=False, name=None):
    tv.rect(*DECK, C["deck"], C["deck_edge"], 1.6, dash="6 4" if dashed else None, rx=6)
    if name:
        tv.raw(text(tv.w / 2, 50, name, 14, C["grey"], "700", "middle"))


def wheels(tv, op=1.0):
    for wb in WHEELS:
        tv.rect(*wb, C["wheel"], "#000", op=op, rx=8)


# ----------------------------------------------------------------------------------------------- pages
pages = []


def page(num, title, bullets, figure, note=None, warn=None):
    b = "".join(f"<li>{x}</li>" for x in bullets)
    n = f'<div class="note">{note}</div>' if note else ""
    w = f'<div class="warn">⚠ {warn}</div>' if warn else ""
    badge = f'<div class="badge">{num}</div>' if num is not None else ""
    pages.append(f'''<section class="page"><header>{badge}<h1>{e(title)}</h1></header>
<div class="body"><div class="fig">{figure}</div><aside><ul>{b}</ul>{w}{n}</aside></div>
<footer>FEF-AI 4SD · open-chassis quick build · {DATE}</footer></section>''')


DATE = datetime.date.today().isoformat()

# --- cover: the layer stack (side view, exploded)
def cover():
    W, H = 900, 520
    s = ""
    gx, gy, k = 210, 470, 1.55            # side view: x -> page x, z -> page y (up)

    def X(x):
        return gx + (x + 160) * k

    def Z(z, lift=0):
        return gy - z * k - lift

    layers = [  # (name, z0, z1, x0, x1, colour, lift)
        ("Wheels + motors", 0, 52, -98, 98, C["motor"], 0),
        ("Deck 1", 52, 56, -100, 100, C["deck_edge"], 40),
        ("Power bank + power block + weight", 56, 85, -99, 84, C["power"], 40),
        ("Bucks + PCA9685 (hang under deck 2)", 88, 110, -80, 15, C["v6"], 80),
        ("Deck 2", 110, 119, -100, 100, C["deck_edge"], 80),
        ("Pi 5 · UNO · arm base", 119, 162, -96, 99, C["compute"], 120),
    ]
    for name, z0, z1, x0, x1, col, lift in layers:
        s += f'<rect x="{X(x0):.1f}" y="{Z(z1, lift):.1f}" width="{(x1 - x0) * k:.1f}" height="{(z1 - z0) * k:.1f}" rx="4" fill="{col}" stroke="#333" stroke-width="1"/>'
    # wheels as circles
    for cx in (-66, 66):
        s += f'<circle cx="{X(cx):.1f}" cy="{Z(32.5):.1f}" r="{32.5 * k:.1f}" fill="{C["wheel"]}" opacity="0.85"/>'
    # standoffs
    for sx in (-75, 60, 75):
        s += f'<rect x="{X(sx) - 3:.1f}" y="{Z(110, 80):.1f}" width="6" height="{(110 - 56) * k + 40:.1f}" fill="#c9a227" stroke="#7a6212"/>'
    # labels with arrows
    labs = [("1  Motors + wheels", 30, 0), ("2  Plate 1 parts", 70, 40), ("3  Under plate 2", 100, 80),
            ("4  Plate 2 top", 140, 120)]
    for t, z, lift in labs:
        y = Z(z, lift)
        s += arrow(X(108) + 120, y, X(104), y, C["go"], 2.5)
        s += text(X(108) + 128, y + 5, t, 17, C["go"], "700")
    s += text(X(-30), Z(0) + 32, "← REAR", 14, C["grey"], "700", "middle")
    s += text(X(80), Z(0) + 32, "FRONT →", 14, C["go"], "700", "middle")
    s += text(X(66), Z(150, 120) - 40, "arm goes here — LAST", 13, C["arm"], "700", "middle")
    s += arrow(X(66), Z(150, 120) - 24, X(66), Z(162, 120) + 2, C["arm"], 2.5)
    s += text(X(-160) - 70, Z(100, 80) + 4, "M3 standoffs", 13, C["grey"], "700")
    s += arrow(X(-160) + 15, Z(100, 80), X(-78), Z(100, 80), C["grey"], 1.5)
    return svg(W, H, s)


pages.append(f'''<section class="page cover"><div class="ctitle">FEF-AI 4SD Robot</div>
<div class="csub">Open-chassis quick build — pictures first, few words</div>
<div class="fig">{cover()}</div>
<div class="keys">
<span><b style="background:{C['v20']}"></b>+20 V</span><span><b style="background:{C['gnd']}"></b>GND</span>
<span><b style="background:{C['v5']}"></b>5.1 V</span><span><b style="background:{C['v6']}"></b>6 V</span>
<span><b style="background:{C['v7']}"></b>7.4 V</span><span><b style="background:{C['sig']}"></b>signal</span>
<span><b style="background:{C['go']}"></b>goes here / direction</span><span><b style="background:{C['warn']}"></b>stop and check</span>
</div>
<div class="cnote">Build bottom → top. All views are <b>from above, front to the right</b>, left side at the top.
Two flat plates ≈ 200 × 100 mm (kit, acrylic or plywood) stand in for the printed decks; keep the same layout and everything
moves straight across later. Sizes in mm.</div>
<footer>FEF-AI 4SD · open-chassis quick build · {DATE}</footer></section>''')


# --- parts check
def parts():
    W, H = 900, 520
    groups = [
        ("Chassis", C["motor"], ["4 × TT gear motor + wheel 65 mm", "2 × plate ≈ 200 × 100 mm", "6 × M3 standoff 54 mm",
                                  "M3 screws, nuts, zip ties", "≈ 1.9 kg steel (stand-in weight)"]),
        ("Power", C["power"], ["Nobis 90 W power bank", "USB-C cable 5 A (e-marked)", "PD trigger, fixed 20 V",
                               "Fuse holder + 5 A slow-blow", "Rocker switch ≥ 5 A", "2 × 5-way lever connector",
                               "Buck 5.1 V / 5 A (USB-C out)", "Buck 6.0 V / ≥ 8 A", "Buck 7.4 V / ≥ 5 A",
                               "470 µF/35 V · 2200 µF/16 V"]),
        ("Brains", C["compute"], ["Raspberry Pi 5", "Arduino UNO + HW-130 shield", "PCA9685 servo board",
                                  "RGB LED + 3 × 330 Ω"]),
        ("Sensing", C["sensor"], ["5 × M12 inductive sensor (NPN NO)", "5 × 1N5817 (or 1N4148) diode",
                                  "HC-SR04 ultrasonic", "47 kΩ + 10 kΩ resistor", "Perfboard ≈ 70 × 50 (sense board)",
                                  "2 × ESP32-S3-CAM (front, wrist)"]),
        ("Arm (bench test only)", C["arm"], ["Base servo (MG996R)", "Shoulder 35 kg·cm, elbow 25 kg·cm",
                                             "Wrist + gripper MG90S", "2 × Actuonix L16 linear servo"]),
    ]
    s, col_x, y0 = "", [10, 310, 610], 20
    pos = [(0, 0), (1, 0), (2, 0), (2, 1), (0, 1)]
    ys = {0: y0, 1: y0, 2: y0}
    for (title, col, items), (c, _) in zip(groups, pos):
        x, y = col_x[c], ys[c]
        h = 34 + len(items) * 24
        s += f'<rect x="{x}" y="{y}" width="280" height="{h}" rx="8" fill="#fff" stroke="{col}" stroke-width="2"/>'
        s += f'<rect x="{x}" y="{y}" width="280" height="28" rx="8" fill="{col}"/>'
        s += text(x + 12, y + 19, title, 15, "#fff", "700")
        for i, it in enumerate(items):
            yy = y + 50 + i * 24
            s += f'<rect x="{x + 12}" y="{yy - 12}" width="14" height="14" rx="2" fill="#fff" stroke="#333" stroke-width="1.2"/>'
            s += text(x + 34, yy, it, 13)
        ys[c] = y + h + 14
    s += text(10, ys[0] + 8, "Tools: multimeter · small screwdrivers · wire strippers · soldering iron", 13, C["grey"], "700")
    return svg(W, max(ys.values()) + 20, s)


page(None, "Check you have everything", ["Tick each box.", "Missing PD trigger or bucks? Stop here — nothing runs without them."],
     parts())

# --- step 1: motors + wheels
tv = TopView(1000, 600, 2.9, 500, 320)
deck(tv, dashed=True, name="plate 1 is ABOVE the motors (dashed)")
wheels(tv)
for name, r in MOTORS.items():
    tv.rect(*r, C["motor"], label=name, fs=14)
tv.callout(MOTORS["M1 FL"], 990, 90, "M1  front-left\nlead → shield M1", C["sig"], "end")
tv.callout(MOTORS["M2 RL"], 10, 90, "M2  rear-left\nlead → shield M2", C["sig"])
tv.callout(MOTORS["M3 RR"], 10, 550, "M3  rear-right\nlead → shield M3", C["sig"])
tv.callout(MOTORS["M4 FR"], 990, 550, "M4  front-right\nlead → shield M4", C["sig"], "end")
tv.callout(WHEELS[0], 990, 210, "Wheel on the\nOUTER shaft", C["grey"], "end", 12)
tv.raw(front_arrow(tv))
page(1, "Motors + wheels",
     ["4 TT motors <b>under</b> plate 1, flush with the side edges.",
      "Shafts point <b>out</b>, bodies inward.",
      "Tape a label on each lead: <b>M1 … M4</b>.",
      "Wheels on. Spin each by hand: no rubbing."],
     tv.svg(), note="Axles ≈ 66 mm ahead of / behind the centre.")

# --- step 2: deck 1 top
tv = TopView(1000, 600, 2.9, 500, 320)
deck(tv, name="plate 1, top side")
wheels(tv, 0.2)
BANK, PBLK, WGT, US = (-76, 62, -35, 35), (66, 84, -15, 15), (-99, -77, -48, 48), (85, 96, -22, 22)
tv.rect(*BANK, C["power"], label="POWER BANK", fs=15)
tv.rect(*PBLK, C["v20"], label="P", fs=12)
tv.rect(*WGT, C["weight"], label="W", fs=12)
tv.rect(*US, C["sensor"], label="U", fs=11)
for sx, sy in STANDOFFS:
    tv.circle(sx, sy, 4, "#c9a227", "#7a6212")
tv.callout(PBLK, 990, 110, "P  Power block\nPD trigger → fuse → switch\n+20 V bus · GND bus", C["v20"], "end")
tv.callout(US, 990, 520, "U  HC-SR04 on the front edge\neyes forward, 6–8 cm up", C["sensor"], "end")
tv.callout(WGT, 10, 110, "W  Steel ≈ 1.2 kg\nback edge, strap down", C["weight"])
tv.callout(BANK, 10, 520, "Bank flat, centred\nUSB-C ports → front", C["power"])
tv.callout((75, -46), 600, 570, "6 × M3 standoff, 54 mm", "#7a6212", "middle", 12)
tv.raw(front_arrow(tv))
page(2, "Plate 1: bank, power block, weight",
     ["Plate 1 on the motors.", "Bank in the middle.", "Power block at the front.",
      "Steel at the back.", "Standoffs in the 6 gold spots."],
     tv.svg(), warn="Do NOT plug the bank in yet.")

# --- step 3: under deck 2
tv = TopView(1000, 600, 2.9, 500, 320)
deck(tv, dashed=True, name="plate 2 UNDERSIDE (seen from above, through the plate)")
B1, B2, B3, PCA, SB = (-70, -27, 26, 47), (-80, -20, -26, 26), (-70, -27, -47, -26), (-10, 15, -31, 31), (22, 72, -35, 35)
tv.rect(*B1, C["v5"], label="1", fs=13)
tv.rect(*B2, C["v6"], label="2", fs=13)
tv.rect(*B3, C["v7"], label="3", fs=13)
tv.rect(*PCA, C["compute"], label="PCA", fs=12)
tv.rect(*SB, "#fff", C["sensor"], 2, dash="6 3", label="SENSE", fs=12, lc=C["sensor"])
for sx, sy in STANDOFFS:
    tv.circle(sx, sy, 4, "#c9a227", "#7a6212")
tv.callout(B1, 10, 90, "Buck 1  →  5.1 V\nfeeds the Pi", C["v5"])
tv.callout(B2, 10, 320, "Buck 2  →  6.0 V\nfeeds the servos", C["v6"])
tv.callout(B3, 10, 550, "Buck 3  →  7.4 V\nfeeds the motors", C["v7"])
tv.callout(PCA, 990, 90, "PCA9685 servo board\nturned across, pins → front", C["compute"], "end")
tv.callout(SB, 990, 550, "Sense board (suggested spot)\n5 sensor terminals + divider", C["sensor"], "end")
tv.raw(front_arrow(tv))
page(3, "Under plate 2: bucks + servo board",
     ["Screw these to the <b>underside</b> of plate 2.", "Bucks at the back, PCA9685 in the middle.",
      "Write each buck's voltage on it.", "Leave room for wires to drop to plate 1."],
     tv.svg(), warn="Set each buck's voltage BEFORE it touches anything (step 7).")

# --- step 4: deck 2 top
tv = TopView(1000, 600, 2.9, 500, 320)
deck(tv, name="plate 2, top side")
PI, UNO, ARM, CAM = (-96, -40, -42, 42), (-34, 19, -34, 34), (21, 99, -41, 41), (95, 103, -6, 6)
tv.rect(*PI, C["compute"], label="Pi 5", fs=15)
tv.rect(*UNO, "#2b7bb9", label="UNO", fs=14)
tv.rect(*ARM, "#fff", C["arm"], 2, dash="6 3", label="ARM\n(later)", fs=13, lc=C["arm"])
tv.rect(*CAM, C["cam"])
tv.circle(88, 34, 4, "#fff", C["warn"])
tv.callout(PI, 10, 90, "Pi 5 at the back\nUSB ports to the side", C["compute"])
tv.callout(UNO, 430, 560, "UNO + motor shield\nin the middle", "#2b7bb9", "middle")
tv.callout(CAM, 990, 320, "Front camera\nfront edge, tilt 20° down\n(suggested)", C["cam"], "end")
tv.callout((88, 34), 990, 90, "RGB LED\nfront corner", C["warn"], "end")
tv.callout(ARM, 990, 550, "Arm base: keep clear\nfits in the last step", C["arm"], "end")
tv.raw(front_arrow(tv))
page(4, "Plate 2 top: Pi, UNO, camera",
     ["Plate 2 onto the standoffs.", "Pi at the back, UNO in the middle.",
      "Front camera at the front edge, tilted down.", "Front strip stays clear for the arm."],
     tv.svg())

# --- step 5: sensors
tv = TopView(1000, 600, 2.45, 500, 320)
deck(tv, dashed=True)
wheels(tv, 0.3)
corners = {"P1": (91, 95), "P2": (91, -95), "P3": (-91, 95), "P4": (-91, -95)}
for n, (x, y) in corners.items():
    tv.circle(x, y, 8, C["sensor"], label=n, fs=11)
P5 = (47, 102, -6, 6)
tv.rect(*P5, C["sensor"], label="P5", fs=11)
tv.callout(corners["P1"], 990, 60, "P1  front-left\npoints DOWN", C["sensor"], "end")
tv.callout(corners["P2"], 990, 570, "P2  front-right\npoints DOWN", C["sensor"], "end")
tv.callout(corners["P3"], 10, 60, "P3  rear-left\npoints DOWN", C["sensor"])
tv.callout(corners["P4"], 10, 570, "P4  rear-right\npoints DOWN", C["sensor"])
tv.callout(P5, 990, 320, "P5  front centre\npoints FORWARD, low", C["sensor"], "end")
ix, iy = 10, 225
ins = (f'<rect x="{ix}" y="{iy}" width="200" height="150" rx="8" fill="#fff" stroke="{C["grey"]}" stroke-width="1"/>'
       + text(ix + 10, iy + 20, "side view", 12, C["grey"], "700")
       + f'<rect x="{ix + 70}" y="{iy + 30}" width="26" height="70" rx="3" fill="{C["sensor"]}" stroke="#333"/>'
       + f'<rect x="{ix + 15}" y="{iy + 122}" width="170" height="10" fill="#9aa3ad"/>'
       + text(ix + 20, iy + 145, "steel plate / table", 11, C["grey"])
       + arrow(ix + 120, iy + 101, ix + 120, iy + 121, C["warn"], 2, both=True)
       + text(ix + 128, iy + 116, "2–3 mm", 14, C["warn"], "700"))
tv.raw(ins)
tv.raw(front_arrow(tv))
page(5, "Sensors",
     ["P1–P4: one per corner, <b>outside the wheels</b>, face down.",
      "P5: front middle, face forward.",
      "Clamp or zip-tie to an L-bracket for now.",
      "Steel: face 2–3 mm above it. Aluminium: 1–1.5 mm."],
     tv.svg(), note="Wires: brown = +20 V, blue = GND, black = signal (step 10).")

# --- step 6: power wiring
def power():
    W, H = 900, 520
    s = ""
    s += box(10, 215, 110, 70, C["power"], "POWER\nBANK", 14)
    s += box(160, 215, 100, 70, "#555", "PD\nTRIGGER", 13, sub="20 V")
    s += box(295, 225, 70, 50, "#777", "FUSE", 13, sub="5 A slow")
    s += box(395, 225, 80, 50, "#777", "SWITCH", 13)
    s += box(510, 160, 46, 180, C["v20"], "+20\nV\nBUS", 13)
    s += box(510, 360, 46, 90, C["gnd"], "GND\nBUS", 12)
    s += wire([(120, 250), (160, 250)], C["ink"], 3, "USB-C 5 A")
    s += wire([(260, 250), (295, 250)], C["v20"], 3)
    s += wire([(365, 250), (395, 250)], C["v20"], 3)
    s += wire([(475, 250), (510, 250)], C["v20"], 3)
    s += wire([(210, 285), (210, 405), (510, 405)], C["gnd"], 3, "PD −")
    # outputs
    outs = [(30, "BUCK 1 · 5.1 V", C["v5"], "Pi 5 USB-C power-in"),
            (110, "BUCK 2 · 6.0 V", C["v6"], "PCA9685 V+  (+ 2200 µF)"),
            (190, "BUCK 3 · 7.4 V", C["v7"], "HW-130 EXT_PWR  (PWR jumper OFF)"),
            (270, "SENSE BOARD", C["sensor"], "P1–P5 brown / blue  ·  47k/10k → A2")]
    for y, name, col, load in outs:
        s += wire([(556, 250), (590, 250), (590, y + 25), (620, y + 25)], C["v20"], 2.5)
        s += box(620, y, 120, 50, col, name, 12)
        s += wire([(740, y + 25), (770, y + 25)], col, 3)
        s += text(774, y + 20, load.split("  ")[0], 13, C["ink"], "700")
        if "  " in load:
            s += text(774, y + 37, load.split("  ", 1)[1].strip(), 11, C["grey"])
    s += f'<rect x="600" y="340" width="290" height="110" rx="8" fill="#fff5f5" stroke="{C["warn"]}" stroke-width="2"/>'
    s += text(612, 362, "BEFORE connecting any load:", 13, C["warn"], "700")
    for i, t in enumerate(["1  Power the bucks alone.", "2  Turn each trimmer to its voltage.",
                           "3  Then: Pi → PCA9685 → motors,", "    one rail at a time."]):
        s += text(612, 384 + i * 18, t, 13)
    s += text(10, 470, "All grounds join at the GND bus: PD −, every buck IN −, sense board, UNO GND.", 13, C["grey"], "700")
    s += text(10, 490, "One bank port only, nothing else plugged in. Never charge the bank while running.", 13, C["grey"])
    return svg(W, H, s)


page(6, "Power wiring", ["Follow the arrows left → right.", "18 AWG for the bus and bucks.",
                         "Bucks take IN from the +20 V bus and GND bus."], power(),
     warn="Old 20k/10k divider on 20 V = dead UNO. Use 47k / 10k.")

# --- step 9: set the bucks
def meter():
    W, H = 900, 520
    s = ""
    vals = [("BUCK 1", "5.1 V", C["v5"], "Pi"), ("BUCK 2", "6.0 V", C["v6"], "servos"), ("BUCK 3", "7.4 V", C["v7"], "motors")]
    for i, (n, v, col, f) in enumerate(vals):
        x = 40 + i * 290
        s += box(x, 60, 200, 90, col, n, 18, sub="IN ← 20 V bus")
        s += f'<circle cx="{x + 170}" cy="{82}" r="9" fill="#ffd54f" stroke="#333"/>'
        s += text(x + 170, 108, "trimmer", 11, "#fff", "400", "middle")
        s += arrow(x + 100, 150, x + 100, 220, C["ink"], 2.5)
        s += f'<rect x="{x + 30}" y="220" width="140" height="110" rx="10" fill="#333"/>'
        s += f'<rect x="{x + 45}" y="235" width="110" height="45" rx="4" fill="#cfe8cf"/>'
        s += text(x + 100, 268, v, 26, "#103010", "700", "middle")
        s += text(x + 100, 310, "no load!", 13, "#ffb4b4", "700", "middle")
        s += text(x + 100, 360, f"for the {f}", 15, col, "700", "middle")
    s += f'<rect x="40" y="400" width="780" height="70" rx="10" fill="#f0fdf4" stroke="{C["go"]}" stroke-width="2"/>'
    s += text(60, 428, "Then connect, one at a time, checking the voltage each time:", 14, C["go"], "700")
    s += text(60, 452, "① Pi (wait for boot)   →   ② PCA9685 V+   →   ③ motor shield EXT_PWR", 15, C["ink"], "700")
    return svg(W, H, s)


page(7, "Set the bucks (first power-up)", ["Bank → trigger → switch ON, loads unplugged.",
                                           "Meter on each buck output, turn the trimmer.", "Mark the trimmer with paint or tape."],
     meter(), warn="Voltage wrong? Switch OFF before touching anything.")

# --- step 7: Pi wiring
def pi():
    W, H = 900, 520
    s = ""
    hx, hy, p = 80, 60, 22     # header: 2 columns x 20 rows, pin 1 top-left
    s += f'<rect x="{hx - 14}" y="{hy - 30}" width="{p * 2 + 28}" height="{p * 20 + 44}" rx="8" fill="{C["compute"]}" opacity="0.15" stroke="{C["compute"]}"/>'
    s += text(hx + p / 2, hy - 12, "Pi 5 header", 13, C["compute"], "700", "middle")
    used = {1: ("3V3", C["v20"]), 3: ("SDA", C["sig"]), 5: ("SCL", C["sig"]), 9: ("GND", C["gnd"]),
            20: ("GND", C["gnd"]), 22: ("GPIO25", C["sig"]), 24: ("GPIO8", C["sig"]), 26: ("GPIO7", C["sig"])}
    for n in range(1, 41):
        r, c = (n - 1) // 2, (n - 1) % 2
        x, y = hx + c * p, hy + r * p
        col = used.get(n, (None, "#d0d5db"))[1]
        s += f'<circle cx="{x}" cy="{y}" r="8" fill="{col}" stroke="#333" stroke-width="0.8"/>'
        if n in used:
            s += text(x + (-14 if c == 0 else 14), y + 4, f"{n}", 11, C["ink"], "700", "end" if c == 0 else "start")
    # PCA9685
    s += box(330, 40, 150, 150, C["compute"], "PCA9685", 15)
    rows = [(1, "VCC", C["v20"], 60), (3, "SDA", C["sig"], 90), (5, "SCL", C["sig"], 120), (9, "GND", C["gnd"], 150)]
    for n, name, col, y in rows:
        r, c = (n - 1) // 2, (n - 1) % 2
        x0, y0 = hx + c * p, hy + r * p
        s += wire([(x0 + 10, y0), (250, y0), (250, y), (330, y)], col, 2.5, f"pin {n} → {name}", 0.6)
    # LED
    s += box(330, 270, 150, 110, "#fff", None, stroke=C["warn"])
    s += text(405, 292, "RGB LED", 14, C["warn"], "700", "middle")
    s += text(405, 310, "common cathode", 11, C["grey"], "400", "middle")
    leds = [(26, "R", "#e53935", 330), (24, "G", "#43a047", 345), (22, "B", "#1e88e5", 360), (20, "−", C["gnd"], 375)]
    for n, nm, col, y in leds:
        r, c = (n - 1) // 2, (n - 1) % 2
        x0, y0 = hx + c * p, hy + r * p
        s += wire([(x0 + 10, y0), (230 + (26 - n) * 4, y0), (230 + (26 - n) * 4, y), (330, y)], col, 2.2)
        s += text(338, y + 4, nm + (" via 330 Ω" if nm != "−" else " (long leg)"), 12, col, "700")
    # USB ports
    ux, uy = 560, 40
    s += text(ux, uy, "Pi USB ports (seen from the port end)", 13, C["compute"], "700")
    ports = [("USB3 top (blue)", "Front camera", C["cam"]), ("USB2 top (black)", "Wrist camera", C["cam"]),
             ("USB3 bottom (blue)", "Spare webcam", C["grey"]), ("USB2 bottom (black)", "Arduino UNO", "#2b7bb9")]
    for i, (pt, dev, col) in enumerate(ports):
        y = uy + 30 + i * 62
        fill = "#1565c0" if "blue" in pt else "#222"
        s += f'<rect x="{ux}" y="{y}" width="70" height="40" rx="4" fill="{fill}"/>'
        s += text(ux + 35, y + 25, "USB", 12, "#fff", "700", "middle")
        s += arrow(ux + 74, y + 20, ux + 140, y + 20, col, 2.5)
        s += text(ux + 146, y + 17, dev, 14, col, "700")
        s += text(ux + 146, y + 33, pt, 11, C["grey"])
    s += box(560, 310, 300, 70, C["v5"], "Pi USB-C power-in  ←  Buck 1 (5.1 V)", 13)
    s += text(560, 405, "Add  usb_max_current_enable=1  to /boot/firmware/config.txt", 12, C["grey"])
    return svg(W, H, s)


page(8, "Pi 5 wiring", ["4 wires to the PCA9685 (pins 1, 3, 5, 9).", "LED on pins 20–26, 330 Ω on each colour.",
                        "USB: cameras on top, UNO bottom-right."], pi())

# --- step 8: UNO / shield
def uno():
    W, H = 900, 520
    s = ""
    s += box(300, 120, 260, 270, "#2b7bb9", None)
    s += text(430, 172, "UNO + HW-130 shield", 15, "#fff", "700", "middle")
    s += text(430, 190, "(names are printed on the board)", 11, "#dbe9f6", "400", "middle")
    # motor terminals left/right
    for i, (t, dev) in enumerate([("M1", "front-left motor"), ("M2", "rear-left motor")]):
        y = 200 + i * 50
        s += box(300, y, 50, 34, "#fff", t, 13, C["ink"])
        s += wire([(300, y + 17), (170, y + 17)], C["motor"], 3)
        s += text(165, y + 22, dev, 13, C["ink"], "700", "end")
    for i, (t, dev) in enumerate([("M4", "front-right motor"), ("M3", "rear-right motor")]):
        y = 200 + i * 50
        s += box(510, y, 50, 34, "#fff", t, 13, C["ink"])
        s += wire([(560, y + 17), (690, y + 17)], C["motor"], 3)
        s += text(695, y + 22, dev, 13, C["ink"], "700")
    s += box(320, 320, 100, 34, "#fff", "EXT_PWR", 12, C["v7"], stroke=C["v7"])
    s += wire([(370, 450), (370, 356)], C["v7"], 3)
    s += text(370, 470, "Buck 3 · 7.4 V", 13, C["v7"], "700", "middle")
    s += f'<rect x="445" y="315" width="100" height="44" rx="4" fill="#fff" stroke="{C["warn"]}" stroke-width="2" stroke-dasharray="4 2"/>'
    s += text(495, 333, "PWR jumper", 12, C["warn"], "700", "middle")
    s += text(495, 351, "✕ REMOVE", 13, C["warn"], "700", "middle")
    # pins along the top
    pins = [("A0", "HC-SR04 TRIG", C["sig"]), ("A1", "HC-SR04 ECHO", C["sig"]), ("A2", "divider 47k/10k", C["v20"]),
            ("A3", "P4 rear-right", C["sensor"]), ("A4", "P5 front", C["sensor"]), ("D2", "P1 front-left", C["sensor"]),
            ("D9", "P2 front-right", C["sensor"]), ("D10", "P3 rear-left", C["sensor"])]
    for i, (pin, dev, col) in enumerate(pins):
        x = 312 + i * 31
        s += box(x, 124, 28, 22, "#fff", pin, 10, C["ink"], rx=3)
        tx = 40 + i * 106
        s += wire([(x + 14, 124), (x + 14, 95), (tx + 45, 60)], col, 2.2, end_arrow=False)
        s += box(tx, 22, 98, 38, "#fff", None, stroke=col)
        s += text(tx + 49, 38, pin, 12, col, "700", "middle")
        s += text(tx + 49, 53, dev, 10, C["ink"], "400", "middle")
    s += box(20, 430, 260, 50, "#fff", None, stroke=C["sig"])
    s += text(32, 450, "HC-SR04: VCC → 5V, GND → GND", 13, C["sig"], "700")
    s += text(32, 468, "on the UNO header", 12, C["grey"])
    s += box(570, 430, 320, 50, "#fff", None, stroke=C["sensor"])
    s += text(582, 450, "Sensors go through a diode each (step 10)", 13, C["sensor"], "700")
    s += text(582, 468, "SERVO header middle (+5 V) pins: leave empty", 12, C["grey"])
    return svg(W, H, s)


page(9, "Arduino + motor shield", ["Motors: M1–M4 as labelled in step 1.", "Pull off the PWR jumper.",
                                   "Sensor and sonar pins along the top.", "UNO USB-B → Pi (bottom black USB)."], uno(),
     note="If a wheel turns backwards later, swap that motor's two wires.")

# --- step 10: sensor detail
def sensor():
    W, H = 900, 520
    s = ""
    s += f'<rect x="40" y="170" width="70" height="140" rx="6" fill="{C["sensor"]}" stroke="#333"/>'
    s += text(75, 160, "M12 sensor", 13, C["sensor"], "700", "middle")
    for i, (col, nm) in enumerate([("#8d5524", "brown"), ("#1e40af", "blue"), ("#111", "black")]):
        y = 200 + i * 40
        s += f'<line x1="110" y1="{y}" x2="300" y2="{y}" stroke="{col}" stroke-width="5"/>'
        s += text(120, y - 7, nm, 12, col, "700")
    s += box(300, 170, 150, 70, "#fff", None, stroke=C["sensor"])
    s += text(375, 192, "SENSE BOARD", 13, C["sensor"], "700", "middle")
    s += text(320, 212, "+  → +20 V", 13, C["v20"], "700")
    s += text(320, 230, "−  → GND", 13, C["ink"], "700")
    # diode
    s += f'<line x1="300" y1="280" x2="420" y2="280" stroke="#111" stroke-width="5"/>'
    s += f'<polygon points="470,262 470,298 440,280" fill="#ddd" stroke="#111" stroke-width="2"/>'
    s += f'<line x1="438" y1="260" x2="438" y2="300" stroke="#111" stroke-width="4"/>'
    s += f'<line x1="420" y1="280" x2="440" y2="280" stroke="#111" stroke-width="3"/>'
    s += f'<line x1="470" y1="280" x2="600" y2="280" stroke="{C["sig"]}" stroke-width="4"/>'
    s += text(432, 322, "band (cathode)", 12, C["warn"], "700", "middle")
    s += text(432, 337, "→ black wire", 12, C["ink"], "400", "middle")
    s += arrow(432, 310, 438, 302, C["warn"], 1.5)
    s += box(600, 250, 120, 60, "#2b7bb9", "UNO pin", 14)
    s += text(530, 270, "anode", 12, C["sig"], "700", "middle")
    # table
    rows = [("P1", "front-left, down", "D2"), ("P2", "front-right, down", "D9"), ("P3", "rear-left, down", "D10"),
            ("P4", "rear-right, down", "A3"), ("P5", "front, forward", "A4")]
    tx, ty = 560, 360
    s += text(tx, ty - 8, "Which pin", 14, C["sensor"], "700")
    for i, (p, where, pin) in enumerate(rows):
        y = ty + i * 26
        s += f'<rect x="{tx}" y="{y}" width="300" height="24" fill="{"#f3f4f6" if i % 2 else "#fff"}"/>'
        s += text(tx + 8, y + 17, p, 13, C["sensor"], "700")
        s += text(tx + 50, y + 17, where, 13)
        s += text(tx + 250, y + 17, pin, 13, C["sig"], "700")
    s += f'<rect x="40" y="370" width="460" height="110" rx="8" fill="#f8fafc" stroke="{C["grey"]}"/>'
    s += text(55, 395, "Bench test each sensor before mounting:", 13, C["ink"], "700")
    s += text(55, 420, "Steel 2 mm away  →  UNO pin must read < 1.3 V", 13, C["ink"])
    s += text(55, 444, "No steel  →  pin reads ≈ 5 V", 13, C["ink"])
    s += text(55, 468, "Too high with 1N4148? Use a 1N5817 Schottky.", 12, C["grey"])
    return svg(W, H, s)


page(10, "Wire each sensor (× 5)", ["Brown → +20 V, blue → GND on the sense board.",
                                    "Black → diode band side.", "Other diode end → the UNO pin in the table."],
     sensor(), note="A loose wire reads as \"no metal\" = edge = the robot stops. That is the safe way round.")

# --- step 11: servos
def servos():
    W, H = 900, 520
    s = ""
    s += box(60, 60, 220, 400, C["compute"], None)
    s += text(170, 90, "PCA9685", 18, "#fff", "700", "middle")
    s += text(170, 110, "channel: G V S", 12, "#dbe9f6", "400", "middle")
    ch = [("0", "Base (turntable)", "MG996R"), ("1", "Shoulder", "35 kg·cm"), ("2", "Elbow", "25 kg·cm"),
          ("3", "Gripper", "MG90S"), ("4", "Wrist", "MG90S"), ("5", "Forearm slide", "L16-140 linear"),
          ("6", "Upper-arm slide", "L16-100 linear")]
    for i, (n, name, kind) in enumerate(ch):
        y = 135 + i * 45
        for j, col in enumerate(["#5d4037", "#d32f2f", "#ff9800"]):
            s += f'<rect x="{230 + j * 14}" y="{y}" width="12" height="22" fill="{col}" stroke="#222"/>'
        s += text(215, y + 16, f"CH{n}", 14, "#fff", "700", "end")
        s += wire([(275, y + 11), (420, y + 11)], C["arm"], 3)
        s += text(428, y + 10, name, 15, C["arm"], "700")
        s += text(428, y + 26, kind, 12, C["grey"])
    s += f'<rect x="640" y="130" width="230" height="140" rx="8" fill="#fff" stroke="#333"/>'
    s += text(655, 155, "Plug the right way round", 13, C["ink"], "700")
    for i, (col, t) in enumerate([("#5d4037", "brown = GND (edge)"), ("#d32f2f", "red = V+"), ("#ff9800", "orange = signal")]):
        s += f'<rect x="655" y="{170 + i * 28}" width="16" height="20" fill="{col}"/>'
        s += text(680, 185 + i * 28, t, 13)
    s += f'<rect x="640" y="290" width="230" height="110" rx="8" fill="#fff5f5" stroke="{C["warn"]}" stroke-width="2"/>'
    s += text(652, 314, "The long arm tips the robot!", 13, C["warn"], "700")
    s += text(652, 338, "Test servos on the bench.", 13)
    s += text(652, 360, "Mount the arm only with", 13)
    s += text(652, 380, "≥ 6 ballast plates fitted.", 13, C["ink"], "700")
    return svg(W, H, s)


page(11, "Arm servos → PCA9685", ["One servo per channel, 0 to 6.", "Brown wire to the board edge.",
                                  "Linear servos use the same 3-pin plug."], servos(),
     note="V+ on the PCA9685 comes from Buck 2 (6 V) with the 2200 µF capacitor at the terminal.")

# --- step 12: final checks
def final():
    W, H = 900, 520
    s = ""
    checks = [("Wheels spin free", "lift the robot, nothing rubs"), ("Every buck re-measured", "5.1 / 6.0 / 7.4 V"),
              ("PWR jumper OFF", "on the motor shield"), ("All grounds joined", "one GND bus"),
              ("Sensors read right", "steel → LOW, air → HIGH"), ("Cameras seen", "Pi lists 2 video devices"),
              ("Weight at the back", "before the arm goes on"), ("Bank: one port only", "nothing else plugged in")]
    for i, (a, b) in enumerate(checks):
        c, r = i % 2, i // 2
        x, y = 40 + c * 430, 40 + r * 110
        s += f'<rect x="{x}" y="{y}" width="400" height="90" rx="10" fill="#fff" stroke="{C["go"]}" stroke-width="2"/>'
        s += f'<rect x="{x + 18}" y="{y + 25}" width="38" height="38" rx="6" fill="#fff" stroke="#333" stroke-width="2"/>'
        s += text(x + 72, y + 42, a, 17, C["ink"], "700")
        s += text(x + 72, y + 66, b, 14, C["grey"])
    return svg(W, H, s)


page(12, "Final check", ["Tick all eight.", "Then start the app: <b>python run.py</b>.",
                         "Lift the wheels off the table for the first motor test."], final(),
     note="When the printed decks arrive, move each part to the same spot on the new deck.")

# ----------------------------------------------------------------------------------------------- html
CSS = """
@page { size: A4 landscape; margin: 0; }
* { box-sizing: border-box; }
body { margin: 0; font-family: Helvetica, Arial, sans-serif; color: #1a1a1a; }
.page { width: 297mm; height: 210mm; padding: 9mm 11mm 7mm; page-break-after: always; position: relative;
        display: flex; flex-direction: column; overflow: hidden; }
header { display: flex; align-items: center; gap: 12px; margin-bottom: 4mm; }
.badge { width: 46px; height: 46px; border-radius: 50%; background: #16a34a; color: #fff; font-size: 26px;
         font-weight: 800; display: flex; align-items: center; justify-content: center; flex: none; }
h1 { font-size: 26px; margin: 0; }
.body { display: flex; gap: 6mm; flex: 1; min-height: 0; }
.fig { flex: 1; min-width: 0; display: flex; align-items: center; }
.fig svg { max-height: 165mm; }
aside { width: 62mm; flex: none; font-size: 14.5px; line-height: 1.45; }
aside ul { margin: 0; padding-left: 18px; }
aside li { margin-bottom: 7px; }
.warn { margin-top: 10px; padding: 8px 10px; border: 2px solid #dc2626; border-radius: 8px; color: #b91c1c;
        font-weight: 700; font-size: 13.5px; background: #fff5f5; }
.note { margin-top: 10px; padding: 8px 10px; border-left: 4px solid #9aa3ad; color: #4b5563; font-size: 12.5px;
        background: #f8fafc; }
footer { position: absolute; bottom: 4mm; right: 11mm; font-size: 10px; color: #9aa3ad; }
.cover { align-items: center; }
.ctitle { font-size: 40px; font-weight: 800; margin-top: 4mm; }
.csub { font-size: 18px; color: #6b7280; margin-bottom: 2mm; }
.cover .fig { width: 78%; }
.keys { display: flex; flex-wrap: wrap; gap: 14px; justify-content: center; font-size: 13px; margin-top: 2mm; }
.keys b { display: inline-block; width: 22px; height: 6px; border-radius: 3px; margin-right: 6px; vertical-align: middle; }
.cnote { max-width: 220mm; text-align: center; font-size: 13px; color: #4b5563; margin-top: 3mm; line-height: 1.5; }
"""

OUT_HTML.write_text(f"<!doctype html><html><head><meta charset='utf-8'><title>FEF-AI 4SD quick build</title>"
                    f"<style>{CSS}</style></head><body>{''.join(pages)}</body></html>", encoding="utf-8")
subprocess.run([CHROME, "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                f"--print-to-pdf={OUT_PDF}", OUT_HTML.as_uri()], check=True, capture_output=True)
print(f"wrote {OUT_PDF} ({len(pages)} pages)")
