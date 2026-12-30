"""Draws docs/diagrams/wiring_pictorial.svg from the wiring tables in docs/HARDWARE_BUILD.md section 10.

Run: python3 docs/diagrams/build_wiring_pictorial.py
Solid wire = connected and tested on the robot. Dashed wire = not connected yet.
"""
from pathlib import Path
from xml.sax.saxutils import escape

W, H = 3900, 3420
RED, BLK, BLU, BRN, ORG, YEL, GRN, PUR, GRY, WHT = (
    "#d62828", "#1d1d1f", "#1f6fd6", "#8a5a34", "#f08a12", "#e3b90a", "#2b9a4b", "#8443c4", "#7b8794", "#ffffff")
boards, wires, top = [], [], []


def rect(x, y, w, h, fill, r=8, stroke="#333", sw=2, layer=boards, extra=""):
    layer.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" {extra}/>')


def circ(x, y, r, fill, stroke="#333", sw=2, layer=boards):
    layer.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')


def text(x, y, s, size=22, fill="#1b1f24", anchor="start", bold=False, rot=0, layer=top):
    t = f' transform="rotate({rot} {x} {y})"' if rot else ""
    b = ' font-weight="700"' if bold else ""
    layer.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" text-anchor="{anchor}"{b}{t}>{escape(s)}</text>')


def wire(pts, color, done=False, w=6):
    d = "M" + " L".join(f"{x} {y}" for x, y in pts)
    dash = "" if done else f' stroke-dasharray="{w*3} {w*1.6}"'
    wires.append(f'<path d="{d}" fill="none" stroke="#f6f7f9" stroke-width="{w+7}" stroke-linejoin="round"/>')
    wires.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{w}" stroke-linejoin="round"{dash}/>')


def trace(pts, color="#5b4a2a", w=3):
    d = "M" + " L".join(f"{x} {y}" for x, y in pts)
    boards.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{w}"/>')


def pin(x, y, r=7, fill="#e9c46a", layer=boards):
    circ(x, y, r, fill, "#5c4a12", 2, layer)


def screw(x, y, r=10, layer=boards):
    circ(x, y, r, "#cfd6dd", "#444", 2, layer)
    layer.append(f'<path d="M{x-r*.6} {y-r*.6} L{x+r*.6} {y+r*.6}" stroke="#444" stroke-width="3"/>')


def badge(x, y, kind):
    label, col, w = {"done": ("CONNECTED", "#1f8a43", 150), "part": ("PARTLY CONNECTED", "#c77700", 226),
                     "wait": ("WAITING FOR PARTS", "#b3261e", 232), "power": ("WAITING FOR POWER", "#b3261e", 238),
                     "later": ("LATER", "#66707a", 92)}[kind]
    rect(x, y, w, 32, col, 16, col, 0, top)
    text(x + w / 2, y + 23, label, 19, "#fff", "middle", True)


# ------------------------------------------------------------------ title
text(60, 76, "FEF-AI 4SD Robot: picture wiring diagram", 52, bold=True)
text(60, 118, "Final wiring with the power bank. Pins from docs/HARDWARE_BUILD.md section 10. Board positions are simplified and not to scale.", 25, "#4a525b")

# ------------------------------------------------------------------ power column
rect(60, 230, 335, 190, "#2d3139", 22)
rect(300, 380, 66, 28, "#9aa4ae", 12)
text(90, 285, "POWER BANK", 30, "#fff", bold=True); text(90, 320, "Nobis N2961, 90 W", 23, "#d7dce1")
text(90, 356, "use USB-C port C1 only", 20, "#d7dce1")
rect(130, 530, 220, 110, "#1f5f3a")
rect(210, 520, 70, 26, "#9aa4ae", 10)
text(240, 582, "USB-C PD TRIGGER", 20, "#fff", "middle", True); text(240, 607, "set to 20 V", 19, "#dff5e6", "middle")
screw(170, 628); screw(260, 628)
text(148, 666, "−", 28, anchor="end", bold=True); text(284, 666, "+", 28, bold=True)
wire([(333, 405), (333, 470), (245, 470), (245, 522)], GRY, w=11)
text(70, 462, "USB-C cable, 5 A", 20)
badge(60, 190, "wait")
rect(222, 740, 76, 64, "#eef2f5", 14); rect(234, 760, 52, 24, "#fff", 8)
trace([(238, 772), (282, 772)], "#555")
text(306, 766, "FUSE", 22, bold=True); text(306, 790, "5 A slow", 19)
rect(214, 880, 92, 84, "#22262c", 10); rect(230, 896, 60, 52, "#d62828", 6)
text(260, 930, "I / O", 20, "#fff", "middle", True)
text(320, 916, "MAIN", 22, bold=True); text(320, 942, "SWITCH", 22, bold=True)
wire([(260, 630), (260, 742)], RED); wire([(260, 804), (260, 880)], RED); wire([(260, 964), (260, 1122)], RED)
wire([(170, 630), (170, 700), (90, 700), (90, 1585), (152, 1585)], BLK)
for y0, name, c in ((1120, "+20 V", "#f5c9c4"), (1480, "GND", "#cfd3d8")):
    rect(150, y0, 180, 215, c, 14)
    text(222, y0 + 100, name, 32, anchor="middle", bold=True); text(222, y0 + 130, "connector", 20, anchor="middle")
    for k in range(4):
        rect(296, y0 + 18 + 50 * k, 34, 26, "#f08a12", 5)
# buck converters
for y0, n, a, b in ((210, "BUCK 2: ARM", "6.0 V, 8 A", "to servo board V+"), (1160, "BUCK 1: PI", "5.1 V, 5 A", "USB-C output"),
                    (2310, "BUCK 3: MOTORS", "7.4 V, 5 A", "to EXT_PWR")):
    rect(640, y0, 270, 190, "#214f8f")
    text(775, y0 + 70, n, 24, "#fff", "middle", True); text(775, y0 + 102, a, 24, "#fff", "middle", True); text(775, y0 + 132, b, 19, "#d6e4f7", "middle")
    screw(660, y0 + 40); screw(660, y0 + 150)
    text(678, y0 + 34, "IN+", 17, "#fff"); text(678, y0 + 172, "IN−", 17, "#fff")
    if n != "BUCK 1: PI":
        screw(890, y0 + 40); screw(890, y0 + 150)
        text(872, y0 + 34, "OUT+", 17, "#fff", "end"); text(872, y0 + 172, "OUT−", 17, "#fff", "end")
    else:
        rect(884, y0 + 80, 40, 30, "#9aa4ae", 12)
    badge(658, y0 - 42, "wait")
wire([(330, 1151), (430, 1151), (430, 250), (660, 250)], RED)
wire([(330, 1201), (660, 1201)], RED)
wire([(330, 1251), (520, 1251), (520, 2350), (660, 2350)], RED)
wire([(330, 1301), (400, 1301), (400, 3190), (2372, 3190)], RED)
wire([(330, 1511), (460, 1511), (460, 360), (660, 360)], BLK)
wire([(330, 1561), (490, 1561), (490, 1310), (660, 1310)], BLK)
wire([(330, 1611), (550, 1611), (550, 2460), (660, 2460)], BLK)
wire([(330, 1661), (370, 1661), (370, 3222), (2372, 3222)], BLK)
text(620, 3176, "+20 V to the sensor board", 20, RED); text(620, 3254, "GND to the sensor board", 20)

# ------------------------------------------------------------------ PCA9685
PX, PY = 1400, 260
rect(PX, PY, 660, 300, "#123f86")
text(PX + 420, PY + 122, "SERVO BOARD", 30, "#fff", "middle", True); text(PX + 420, PY + 152, "PCA9685, address 0x40", 21, "#d6e4f7", "middle")
rect(PX + 235, PY - 12, 92, 48, "#2f9d74", 4); screw(PX + 260, PY + 12); screw(PX + 302, PY + 12)
text(PX + 260, PY + 58, "V+", 18, "#fff", "middle", True); text(PX + 302, PY + 58, "GND", 18, "#fff", "middle", True)
hdr = {}
for k, n in enumerate(("GND", "OE", "SCL", "SDA", "VCC", "V+")):
    y = PY + 52 + 36 * k; hdr[n] = y; pin(PX + 16, y); text(PX + 34, y + 7, n, 19, "#fff", bold=n not in ("OE", "V+"))
text(PX + 78, hdr["OE"] + 7, "empty", 16, "#a9c3ea"); text(PX + 78, hdr["V+"] + 7, "empty", 16, "#a9c3ea")
chx = []
for k in range(16):
    x = PX + 158 + 30 * k + (k // 4) * 10; chx.append(x)
    for j, c in enumerate(("#f2d024", "#d62828", "#222")):
        rect(x - 9, PY + 212 + 26 * j, 18, 20, c, 3, "#111", 1); circ(x, PY + 222 + 26 * j, 4, "#eee", "#999", 1)
    text(x, PY + 203, str(k), 16, "#fff", "middle", k < 4)
badge(1840, 210, "done")
wire([(890, 250), (960, 250), (960, 170), (1660, 170), (1660, 266)], RED)
wire([(890, 360), (990, 360), (990, 200), (1702, 200), (1702, 266)], BLK)
circ(1180, 305, 42, "#30343b"); text(1180, 313, "C2", 24, "#fff", "middle", True)
wire([(1160, 268), (1160, 170)], RED, w=4); wire([(1200, 268), (1200, 200)], BLK, w=4)
text(1234, 296, "2200 µF", 20); text(1234, 320, "16 V", 20)

# servos: nearest = CH3
for i, (ch, name) in enumerate(((3, "GRIPPER"), (2, "ELBOW"), (1, "SHOULDER"), (0, "BASE"))):
    sx = 2230 + 330 * i
    rect(sx, 260, 240, 130, "#2b2f36", 10); circ(sx + 60, 312, 34, "#f4f4f4"); rect(sx + 50, 300, 90, 24, "#f4f4f4", 12)
    text(sx + 226, 356, name, 22, "#fff", "end", True); text(sx + 226, 380, f"channel {ch}", 18, "#cfd6dd", "end")
    x0, yy = chx[ch], 610 + 24 * i + 14 * i
    ex = sx + 120
    for j, c in enumerate((ORG, RED, BRN)):   # signal, V+, GND
        o = (j - 1) * 10
        wire([(x0 + o, 548), (x0 + o, yy - o), (ex + o, yy - o), (ex + o, 390)], c, w=5)
    rect(x0 - 14, 466, 28, 84, "#17191d", 4, "#000", 2, top)
text(2230, 236, "ARM SERVOS (MG996R)", 28, bold=True); badge(2570, 210, "power")
text(3590, 300, "Plug colours:", 20, bold=True)
for j, (c, s) in enumerate(((ORG, "orange = signal"), (RED, "red = V+"), (BRN, "brown = GND"))):
    circ(3600, 322 + 26 * j, 7, c, layer=top); text(3616, 329 + 26 * j, s, 19)

# ------------------------------------------------------------------ Raspberry Pi 5
RX, RY = 1500, 980
rect(RX, RY, 850, 560, "#1c7a43", 18)
for cx, cy in ((35, 35), (615, 35), (35, 525), (615, 525)): circ(RX + cx, RY + cy, 13, "#f6f7f9", "#d9b44a", 5)
rect(RX + 58, RY + 14, 520, 62, "#17191d", 4)
px = lambda n: RX + 76 + 25.4 * ((n - 1) // 2)
py = lambda n: RY + (30 if n % 2 == 0 else 58)
used = {1, 3, 5, 6, 20, 22, 24, 26}
for n in range(1, 41): pin(px(n), py(n), 7, "#ffe08a" if n in used else "#7d7352")
for n, s in ((1, "1  3V3"), (3, "3  SDA"), (5, "5 SCL, 6 GND"), (20, "20 GND"), (22, "22 blue"), (24, "24 green"), (26, "26 red")):
    text(px(n) + 6, RY + 88, s, 18, "#fff", bold=True, rot=90)
rect(RX + 330, RY + 240, 150, 150, "#b9c1c9", 6); text(RX + 405, RY + 322, "CPU", 24, "#444", "middle", True)
text(RX + 405, RY + 440, "RASPBERRY PI 5", 34, "#fff", "middle", True)
rect(RX + 75, RY + 520, 86, 48, "#b9c1c9", 12); text(RX + 118, RY + 505, "USB-C power", 19, "#fff", "middle", True)
for hx in (215, 345): rect(RX + hx, RY + 530, 66, 34, "#b9c1c9", 5); text(RX + hx + 33, RY + 518, "HDMI", 16, "#fff", "middle")
for y, c, s in ((60, "#222", "USB 2 (black)"), (240, "#1f6fd6", "USB 3 (blue)")):
    rect(RX + 700, RY + y, 170, 140, "#c4cbd2", 6)
    for q in (0, 1): rect(RX + 836, RY + y + 14 + 62 * q, 34, 50, c, 3)
    text(RX + 766, RY + y + 66, s.split(" (")[0], 22, "#222", "middle", True); text(RX + 766, RY + y + 92, "(" + s.split("(")[1], 19, "#222", "middle")
rect(RX + 680, RY + 415, 190, 120, "#c4cbd2", 6); text(RX + 770, RY + 482, "Ethernet", 22, "#222", "middle", True)
badge(1960, 936, "done")
# I2C to servo board
def i2c(n, dx, yh, xl, name, c):
    wire([(px(n), py(n)), (px(n) + dx, py(n) - (13 if dx else 0)), (px(n) + dx, yh), (xl, yh), (xl, hdr[name]), (PX + 16, hdr[name])], c, True)
i2c(1, -12.7, 880, 1240, "VCC", RED); i2c(3, -12.7, 856, 1270, "SDA", BRN)
i2c(5, -12.7, 832, 1300, "SCL", PUR); i2c(6, 0, 808, 1330, "GND", BLK)
text(1050, 822, "Your four wires:", 21, bold=True)
for j, (c, s) in enumerate(((RED, "red: 3V3 to VCC"), (BRN, "brown: SDA"), (PUR, "purple: SCL"), (BLK, "black: GND"))):
    circ(1058, 846 + 27 * j, 7, c, layer=top); text(1074, 853 + 27 * j, s, 20)
# status LED
circ(2790, 842, 40, "#f3f6ff", "#8c96a3", 3); text(2790, 850, "RGB", 21, anchor="middle", bold=True)
text(2850, 836, "STATUS LED", 24, bold=True); text(2850, 862, "3 × 330 Ω resistors", 19); badge(3020, 812, "later")
for n, y, c, lab in ((26, 812, RED, 1), (24, 832, GRN, 1), (22, 852, BLU, 1), (20, 872, BLK, 0)):
    wire([(px(n), py(n)), (px(n), y), (2756, y)], c, w=5)
    if lab: rect(2570, y - 8, 60, 16, "#e8d2a6", 6, "#7a6331", 2, top)
# buck 1 to Pi
wire([(924, 1255), (1400, 1255), (1400, 1600), (1618, 1600), (1618, 1562)], GRY, w=11)
text(960, 1240, "USB-C cable, 5.1 V", 20)
text(960, 1290, "Today: the Pi uses its own", 19, "#4a525b"); text(960, 1314, "USB-C power adapter", 19, "#4a525b")
# cameras
def cam(y, name, sub, dev, big):
    w = 300 if big else 262
    rect(2900, y, w, 130, "#1d1f23"); rect(2888, y + 46, 34, 40, "#c4cbd2", 8)
    rect(2900 + w - 104, y + 26, 78, 78, "#3a3f47", 6); circ(2900 + w - 65, y + 65, 28, "#0c0d0f", "#8892a0", 4); circ(2900 + w - 65, y + 65, 11, "#27496d")
    text(2934, y + 60, "ESP32-S3", 20, "#fff", bold=True); text(2934, y + 84, "CAM", 20, "#fff", bold=True)
    text(3230, y + 40, name, 28, bold=True); text(3230, y + 70, sub, 21); text(3230, y + 96, dev, 21, "#4a525b"); badge(3230, y + 108, "done")
cam(1080, "FRONT CAMERA", "GOOUUU board, USB/OTG socket", "/dev/cam-front", True)
cam(1290, "WRIST CAMERA", "small Heemol board", "/dev/cam-wrist", False)
wire([(2370, 1259), (2560, 1259), (2560, 1146), (2890, 1146)], GRY, True, 11)
wire([(2370, 1321), (2560, 1321), (2560, 1356), (2890, 1356)], GRY, True, 11)
text(2600, 1130, "USB cable", 20); text(2600, 1400, "USB cable", 20)
text(2600, 1450, "Keep each camera in the blue port it uses now.", 20, "#4a525b"); text(2600, 1476, "Its name depends on the port.", 20, "#4a525b")

# ------------------------------------------------------------------ UNO + HW-130
SX, SY = 1560, 1800
rect(SX - 40, SY + 20, 800, 560, "#0f6a70", 12)
rect(SX - 70, SY + 46, 110, 90, "#c4cbd2", 6)
rect(SX, SY, 780, 600, "#1b4f9c", 12)
rect(SX - 70, SY + 46, 70, 90, "#c4cbd2", 6); text(SX - 35, SY + 98, "USB", 20, "#222", "middle", True)
text(SX + 385, SY + 235, "MOTOR BOARD HW-130", 32, "#fff", "middle", True); text(SX + 385, SY + 267, "plugged on top of the ARDUINO UNO", 21, "#d6e4f7", "middle")
for k in range(3):
    rect(SX + 180 + 150 * k, SY + 300, 110, 48, "#17191d", 4); text(SX + 235 + 150 * k, SY + 331, ("L293D", "74HC595", "L293D")[k], 18, "#ddd", "middle")
badge(SX + 310, SY + 372, "done")
# servo headers (- + S)
for r_, n in ((36, "D10"), (72, "D9")):
    for j, c in enumerate(("#222", "#444", "#ffe08a")): rect(SX + 42 + 26 * j, SY + r_ - 11, 22, 22, "#17191d", 2, "#000", 1); pin(SX + 53 + 26 * j, SY + r_, 6, c)
    text(SX + 40, SY + r_ + 6, n, 17, "#fff", "end", True)
for j, s in enumerate("−+S"): text(SX + 53 + 26 * j, SY + 104, s, 18, "#fff", "middle", True)
# digital pads
dig = {}
for k, n in enumerate(("AREF", "GND", "13", "12", "11", "10", "9", "8", "7", "6", "5", "4", "3", "2", "1", "0")):
    x = SX + 210 + 32 * k + (18 if k > 7 else 0); dig[n] = x
    circ(x, SY + 34, 9, "#ffe08a" if n == "2" else "#1b4f9c", "#fff", 3)
    text(x + 6, SY + 54, n, 16, "#fff", bold=n == "2", rot=90)
# motor terminals
ty = [SY + 155 + 38 * k for k in range(5)]
for x0, names in ((SX + 4, ("M1", "M1", "GND", "M2", "M2")), (SX + 734, ("M4", "M4", "GND", "M3", "M3"))):
    rect(x0, SY + 132, 42, 198, "#3a8be0", 4)
    for y, n in zip(ty, names):
        screw(x0 + 21, y)
        text(x0 + (52 if x0 < 1700 else -10), y + 7, n, 18, "#fff", "start" if x0 < 1700 else "end", True)
# EXT_PWR, PWR
rect(SX + 78, SY + 550, 92, 46, "#3a8be0", 4); screw(SX + 102, SY + 573); screw(SX + 146, SY + 573)
text(SX + 102, SY + 542, "+M", 18, "#fff", "middle", True); text(SX + 146, SY + 542, "GND", 18, "#fff", "middle", True); text(SX + 124, SY + 518, "EXT_PWR", 19, "#fff", "middle", True)
pin(SX + 236, SY + 560); pin(SX + 262, SY + 560); text(SX + 249, SY + 538, "PWR", 18, "#fff", "middle", True); text(SX + 249, SY + 590, "NO JUMPER", 17, "#ffd166", "middle", True)
# analog block
ax = [SX + 500 + 44 * k for k in range(6)]
rows = {"+5": SY + 480, "GND": SY + 514, "A": SY + 548}
for n, y in rows.items():
    for k, x in enumerate(ax): pin(x, y, 7, "#ffe08a" if (n == "A" and k < 5) or (n != "A" and k == 0) or (n == "GND" and k == 1) else "#7d7352")
    text(ax[5] + 14, y + 6, {"+5": "+5", "GND": "Gnd", "A": "A"}[n], 16, "#fff", bold=True)
for k, x in enumerate(ax): text(x, SY + 462, f"A{k}", 18, "#fff", "middle", True)
# UNO USB cable
wire([(2370, 1067), (2440, 1067), (2440, 1660), (1440, 1660), (1440, 1891), (1492, 1891)], GRY, True, 11)
text(1700, 1645, "USB cable to the Arduino (data + 5 V), black port", 20)
# EXT_PWR from buck 3
wire([(890, 2350), (1130, 2350), (1130, 2440), (SX + 102, 2440), (SX + 102, SY + 573)], RED)
wire([(890, 2460), (SX + 146, 2460), (SX + 146, SY + 573)], BLK)
# motors
def motor(x, y, name, sub, left):
    rect(x + (0 if left else 40), y, 190, 84, "#f2c40f", 10); rect(x + (150 if left else 20), y + 12, 56, 60, "#aab3bc", 8)
    rect(x + 44 if left else x + 100, y - 34, 86, 34, "#222", 10)
    text(x + (74 if left else 156), y + 38, name, 26, "#222", "middle", True); text(x + (74 if left else 156), y + 64, sub, 17, "#222", "middle")
motor(1050, 1830, "M1", "front left", True); motor(1050, 2130, "M2", "rear left", True)
motor(2790, 1830, "M4", "front right", False); motor(2790, 2130, "M3", "rear right", False)
for (x, y0, t0, s) in ((1256, 1830, 0, 1), (1256, 2130, 3, 1), (2810, 1830, 0, -1), (2810, 2130, 3, -1)):
    tx = SX + 25 if s == 1 else SX + 755
    a, b = ty[t0], ty[t0 + 1]
    vx = x + s * 70
    o = 14 if t0 == 0 else -14
    wire([(x, y0 + 28), (vx + s * o, y0 + 28), (vx + s * o, a), (tx, a)], RED, w=5)
    wire([(x, y0 + 56), (vx - s * o, y0 + 56), (vx - s * o, b), (tx, b)], BLK, w=5)
badge(1050, 1932, "part"); badge(2810, 1932, "part")
text(1050, 2246, "If a wheel turns backwards, swap its two wires", 19, "#4a525b"); text(1050, 2270, "or set it in software. Red/black can go either way.", 19, "#4a525b")

# ------------------------------------------------------------------ ultrasonic
UX, UY = 1600, 2690
rect(UX, UY, 440, 180, "#1665b8")
for cx in (95, 345): circ(UX + cx, UY + 100, 66, "#c4cbd2", "#555", 4); circ(UX + cx, UY + 100, 50, "#3b4048", "#777", 3)
text(UX + 220, UY + 92, "HC-SR04", 21, "#fff", "middle", True); text(UX + 220, UY + 118, "distance", 18, "#fff", "middle")
dest = {n: UX + 160 + 40 * k for k, n in enumerate(("Gnd", "Echo", "Trig", "Vcc"))}
for n, x in dest.items(): pin(x, UY + 12); text(x, UY + 42, n, 16, "#fff", "middle", True)
src = {"Vcc": (ax[0], rows["+5"], -30, 2572, ORG, YEL), "Gnd": (ax[0], rows["GND"], -15, 2500, BLK, BRN),
       "Trig": (ax[0], rows["A"], 0, 2548, BRN, ORG), "Echo": (ax[1], rows["A"], 0, 2524, RED, RED)}
for n, (x, y, dx, yh, c1, c2) in src.items():
    d = dest[n]
    wire([(x, y), (x + dx, y), (x + dx, yh), (d, yh), (d, 2612)], c1, True, 5); wire([(d, 2636), (d, UY + 12)], c2, True, 5)
    rect(d - 10, 2600, 20, 46, "#17191d", 3, "#000", 1, top)
text(UX + 140, 2630, "joint", 20, anchor="end"); badge(UX, UY + 194, "done")
text(UX + 166, UY + 217, "pins shown upside down, as seen from the front", 18, "#4a525b")

# ------------------------------------------------------------------ sense board
BX, BY = 2350, 2640
rect(BX, BY, 640, 640, "#e6d3a3", 10, "#8d7a45", 3)
text(BX + 330, BY + 78, "SENSOR BOARD", 25, "#4b3d17", bold=True); text(BX + 330, BY + 102, "(perfboard, you build it)", 18, "#4b3d17")
badge(BX + 372, BY + 596, "wait")
jx = {p: BX + 298 - 36 * (p - 1) for p in range(1, 9)}
rect(jx[8] - 18, BY + 8, 36 * 8, 34, "#17191d", 4)
for p, x in jx.items(): pin(x, BY + 25); text(x + 15, BY + 31, str(p), 15, "#fff", "middle", True)
railP, railN, tX = BX + 540, BX + 565, BX + 606
trace([(BX + 24, 3190), (railP, 3190), (railP, BY + 130)], RED, 4); trace([(BX + 24, 3222), (railN, 3222), (railN, BY + 152)], BLK, 4)
sy = []
for i in range(5):
    g = BY + 130 + 62 * i; sy.append(g)
    rect(tX - 16, g - 9, 50, 62, "#3a8be0", 4)
    for j, s in enumerate(("+", "−", "S")): screw(tX + 14, g + 22 * j, 8); text(tX - 4, g + 6 + 22 * j, s, 16, "#fff", "middle", True)
    trace([(railP, g), (tX + 6, g)], RED, 3); trace([(railN, g + 22), (tX + 6, g + 22)], BLK, 3)
    s = g + 44
    trace([(tX + 6, s), (jx[i + 1], s), (jx[i + 1], BY + 25)], "#2b7a3d", 3)
    dx = BX + 420
    rect(dx, s - 10, 62, 20, "#2a2d33", 5, "#000", 1); rect(dx + 46, s - 10, 8, 20, "#e8eaed", 0, "#e8eaed", 0)
    text(dx - 10, s - 6, f"P{i+1}", 16, "#4b3d17", "end", True)
trace([(jx[7], BY + 25), (jx[7], 3222)], BLK, 3); trace([(jx[6], BY + 25), (jx[6], 3122), (BX + 262, 3122)], PUR, 3)
trace([(jx[6], 3122), (jx[6], 3190)], RED, 3)
for x in (BX + 190, BX + 262): trace([(x, 3122), (x, 3222)], "#444", 3)
rect(jx[6] - 9, 3132, 18, 44, "#d9b98a", 6); rect(BX + 181, 3132, 18, 44, "#d9b98a", 6); rect(BX + 249, 3144, 26, 18, "#f0a030", 8)
text(jx[6] + 14, 3161, "47k", 16, "#4b3d17", bold=True); text(BX + 204, 3161, "10k", 16, "#4b3d17", bold=True); text(BX + 280, 3160, "100 nF", 16, "#4b3d17", bold=True)
trace([(BX + 390, 3150), (BX + 390, 3190)], RED, 3); trace([(BX + 412, 3150), (BX + 412, 3222)], BLK, 3)
circ(BX + 401, 3138, 24, "#30343b"); text(BX + 401, 3144, "C1", 18, "#fff", "middle", True); text(BX + 430, 3144, "470 µF 35 V", 16, "#4b3d17", bold=True)
rect(BX + 2, 3172, 40, 68, "#3a8be0", 4); screw(BX + 22, 3190); screw(BX + 22, 3222); text(BX + 48, 3181, "+", 18, bold=True); text(BX + 48, 3246, "−", 18, bold=True)
# arduino -> J11
g = rows["GND"]
wire([(ax[1], g), (ax[1] + 22, g), (ax[1] + 22, 2600), (jx[7], 2600), (jx[7], BY + 25)], BLK, w=5)
wire([(ax[2], rows["A"]), (ax[2], 2578), (jx[6], 2578), (jx[6], BY + 25)], PUR, w=5)
wire([(ax[3], rows["A"]), (ax[3], 2534), (jx[4], 2534), (jx[4], BY + 25)], BLU, w=5)
wire([(ax[4], rows["A"]), (ax[4], 2556), (jx[5], 2556), (jx[5], BY + 25)], YEL, w=5)
wire([(SX + 105, SY + 36), (SX + 105, 1776), (jx[3], 1776), (jx[3], BY + 25)], ORG, w=5)
wire([(SX + 105, SY + 72), (SX + 128, SY + 72), (SX + 128, 1752), (jx[2], 1752), (jx[2], BY + 25)], WHT and "#c9559b", w=5)
wire([(dig["2"], SY + 34), (dig["2"], 1728), (jx[1], 1728), (jx[1], BY + 25)], GRN, w=5)
text(2690, 2330, "Sensor board header", 21, bold=True)
for j, (c, s) in enumerate(((GRN, "1  D2, front left (solder to pad 2)"), ("#c9559b", "2  D9, front right"), (ORG, "3  D10, rear left"), (BLU, "4  A3, rear right"),
                            (YEL, "5  A4, front contact"), (PUR, "6  A2, supply check"), (BLK, "7  GND"), (WHT, "8  GND, spare"))):
    circ(2698, 2353 + 27 * j, 7, c, layer=top); text(2714, 2360 + 27 * j, s, 20)

# ------------------------------------------------------------------ proximity sensors
text(3250, 2590, "PROXIMITY SENSORS (6–36 V, NPN)", 26, bold=True); badge(3250, 3240, "wait")
for i, n in enumerate(("P1  front left", "P2  front right", "P3  rear left", "P4  rear right", "P5  front contact")):
    cy = 2684 + 113 * i
    rect(3290, cy - 30, 34, 60, "#22262c", 8); rect(3324, cy - 26, 230, 52, "#c4cbd2", 4)
    for q in range(10): boards.append(f'<path d="M{3340+20*q} {cy-26} v52" stroke="#98a2ad" stroke-width="3"/>')
    rect(3400, cy - 36, 22, 72, "#e3e7ea", 3); rect(3554, cy - 26, 44, 52, "#1f7ae0", 8)
    text(3612, cy + 8, n, 23, bold=True)
    gy = sy[i]
    for j, c in enumerate((BRN, BLU, BLK)):
        vx = (3060 if i in (0, 4) else 3150) + (j if cy < gy + 22 else 2 - j) * 24
        ey = cy - 18 + 18 * j
        wire([(tX + 14, gy + 22 * j), (vx, gy + 22 * j), (vx, ey), (3292, ey)], c, w=5)
text(3250, 3220, "brown: +20 V,  blue: GND,  black: signal", 21)
text(3496, 3263, "Diode stripe faces the sensor.", 20, bold=True)

# ------------------------------------------------------------------ status panel
rect(3230, 1640, 610, 640, "#ffffff", 16, "#aab3bc", 3)
text(3260, 1690, "WHERE THE ROBOT IS TODAY", 28, bold=True)
rowsT = (("#1f8a43", "Pi and both cameras", "tested"), ("#1f8a43", "Servo board to Pi", "tested, arm unplugged"), ("#1f8a43", "Arduino and distance sensor", "tested"),
         ("#c77700", "Motors", "3 of 4 wired, turning not confirmed"), ("#b3261e", "Motor power", "Buck 3 replaces the old battery"),
         ("#b3261e", "Arm power", "needs the 6 V converter"), ("#b3261e", "Proximity sensors", "need diodes and 20 V"), ("#66707a", "Status LED", "not arrived"))
for k, (c, a, b) in enumerate(rowsT):
    y = 1742 + 66 * k
    circ(3272, y - 7, 11, c, c, layer=top); text(3298, y, a, 24, bold=True); text(3298, y + 26, b, 20, "#4a525b")

# ------------------------------------------------------------------ legend + notes
rect(620, 2660, 880, 400, "#ffffff", 16, "#aab3bc", 3)
text(650, 2706, "HOW TO READ THIS", 26, bold=True)
wire([(650, 2744), (760, 2744)], BLU, True); text(780, 2751, "Solid wire: connected and tested", 21)
wire([(650, 2780), (760, 2780)], BLU); text(780, 2787, "Dashed wire: not connected yet, or not confirmed", 21)
text(650, 2822, "Wires that cross are not joined. Follow the pin names, not the colours.", 21)
text(650, 2868, "BEFORE CONNECTING POWER", 26, "#b3261e", bold=True)
for k, s in enumerate(("1. Remove the old battery wires and the old resistor divider on A2.", "2. Set each buck converter's output with a multimeter, nothing attached.",
                       "3. Connect one part at a time: Pi, then servo board, then motors.", "4. Never connect a sensor's black wire straight to the Arduino.",
                       "5. Never power the Pi from its pins and its USB-C port together.")):
    text(650, 2904 + 31 * k, s, 21)
text(60, 3330, "Motors: the plan uses four yellow motors. The robot still has two metal motors at the back, to be replaced by the two spare yellow ones. Which output each motor uses today is not confirmed.", 23, "#4a525b")
text(60, 3366, "Servo board ground: Pi pin 6 is used here, as on your robot (the older drawings show pin 9; both are ground). Always follow the labels printed on your own boards.", 23, "#4a525b")

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Helvetica, Arial, sans-serif">'
       f'<title>FEF-AI 4SD robot picture wiring diagram</title><rect width="{W}" height="{H}" fill="#f6f7f9"/>' + "\n".join(boards + wires + top) + "</svg>\n")
Path(__file__).with_name("wiring_pictorial.svg").write_text(svg, encoding="utf-8")
