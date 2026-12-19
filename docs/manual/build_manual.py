"""Build docs/manual/FEF-AI_4SD_Assembly_Manual.pdf (figures from figures.py, layout with reportlab).

    python3 -m venv /tmp/mvenv && /tmp/mvenv/bin/pip install reportlab matplotlib pillow
    /tmp/mvenv/bin/python docs/manual/build_manual.py

Sources of truth: docs/HARDWARE_BUILD.md (§4, §5, §10, §11, §14, §15), cad/fusion/robot_layout.py (positions),
electronics/robot/robot.kicad_pcb (PSB pins). If one of those changes, re-run this script.
"""
import datetime
import os
import sys

import matplotlib
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table,
                                TableStyle)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import figures  # noqa: E402

FIG = os.path.join(HERE, "fig")
OUT = os.path.join(HERE, "FEF-AI_4SD_Assembly_Manual.pdf")
VERSION = "v1.0"
DATE = datetime.date.today().isoformat()

ttf = os.path.join(os.path.dirname(matplotlib.__file__), "mpl-data", "fonts", "ttf")
pdfmetrics.registerFont(TTFont("DV", os.path.join(ttf, "DejaVuSans.ttf")))
pdfmetrics.registerFont(TTFont("DVB", os.path.join(ttf, "DejaVuSans-Bold.ttf")))
pdfmetrics.registerFont(TTFont("DVM", os.path.join(ttf, "DejaVuSansMono.ttf")))
pdfmetrics.registerFontFamily("DV", normal="DV", bold="DVB", italic="DV", boldItalic="DVB")

ACCENT = colors.HexColor("#c2185b")
INK = colors.HexColor("#1a1a1a")
GREY = colors.HexColor("#666666")
W = A4[0] - 30 * mm

S = {
    "body": ParagraphStyle("body", fontName="DV", fontSize=9.2, leading=12.6, textColor=INK, spaceAfter=3),
    "small": ParagraphStyle("small", fontName="DV", fontSize=8, leading=10.5, textColor=GREY),
    "cap": ParagraphStyle("cap", fontName="DV", fontSize=8, leading=10, textColor=GREY, alignment=TA_CENTER,
                          spaceBefore=2, spaceAfter=8),
    "h1": ParagraphStyle("h1", fontName="DVB", fontSize=17, leading=21, textColor=colors.white),
    "h2": ParagraphStyle("h2", fontName="DVB", fontSize=12.5, leading=16, textColor=ACCENT, spaceBefore=8,
                         spaceAfter=4, keepWithNext=1),
    "step": ParagraphStyle("step", fontName="DV", fontSize=9.2, leading=12.6, textColor=INK, leftIndent=0),
    "cell": ParagraphStyle("cell", fontName="DV", fontSize=8.1, leading=10.2, textColor=INK),
    "cellb": ParagraphStyle("cellb", fontName="DVB", fontSize=8.1, leading=10.2, textColor=INK),
    "mono": ParagraphStyle("mono", fontName="DVM", fontSize=8.3, leading=11, textColor=INK, backColor=None),
    "title": ParagraphStyle("title", fontName="DVB", fontSize=26, leading=31, textColor=INK, alignment=TA_CENTER),
    "sub": ParagraphStyle("sub", fontName="DV", fontSize=12, leading=16, textColor=GREY, alignment=TA_CENTER),
}


def P(t, st="body"):
    return Paragraph(t, S[st])


def code(t):
    return f'<font name="DVM" size="8.3" color="#0d47a1">{t}</font>'


def H1(text, color="#c2185b"):
    t = Table([[P(text, "h1")]], colWidths=[W])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.HexColor(color)),
                           ("LEFTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 6),
                           ("BOTTOMPADDING", (0, 0), (-1, -1), 7)]))
    return [t, Spacer(1, 6)]


def H2(text):
    return P(text, "h2")


def box(text, kind="warn"):
    col = {"warn": ("#fdecea", "#d32f2f", "WARNING"), "tip": ("#e8f5e9", "#2e7d32", "TIP"),
           "note": ("#e3f2fd", "#1565c0", "NOTE"), "open": ("#fff8e1", "#f9a825", "NOT FINAL YET")}[kind]
    t = Table([[P(f'<font name="DVB" color="{col[1]}">{col[2]}</font>  {text}', "body")]], colWidths=[W])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.HexColor(col[0])),
                           ("LINEBEFORE", (0, 0), (0, -1), 4, colors.HexColor(col[1])),
                           ("LEFTPADDING", (0, 0), (-1, -1), 8), ("RIGHTPADDING", (0, 0), (-1, -1), 8),
                           ("TOPPADDING", (0, 0), (-1, -1), 5), ("BOTTOMPADDING", (0, 0), (-1, -1), 4)]))
    return KeepTogether([t, Spacer(1, 6)])


def steps(items, start=1):
    rows = []
    for i, t in enumerate(items):
        n = start + i
        badge = Table([[P(f'<font name="DVB" color="white">{n}</font>', "cell")]], colWidths=[6 * mm],
                      rowHeights=[6 * mm])
        badge.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), ACCENT), ("ALIGN", (0, 0), (-1, -1), "CENTER"),
                                   ("VALIGN", (0, 0), (-1, -1), "MIDDLE"), ("LEFTPADDING", (0, 0), (-1, -1), 0),
                                   ("RIGHTPADDING", (0, 0), (-1, -1), 0), ("TOPPADDING", (0, 0), (-1, -1), 0),
                                   ("BOTTOMPADDING", (0, 0), (-1, -1), 1)]))
        rows.append([badge, P(t, "step")])
    t = Table(rows, colWidths=[9 * mm, W - 9 * mm], splitByRow=1)
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("LEFTPADDING", (0, 0), (-1, -1), 0),
                           ("BOTTOMPADDING", (0, 0), (-1, -1), 4), ("TOPPADDING", (0, 0), (-1, -1), 1)]))
    return [t, Spacer(1, 4)]


def fig(name, caption=None, width=W, max_h=150 * mm):
    p = os.path.join(FIG, name) if not os.path.isabs(name) else name
    from PIL import Image as PImage
    w_px, h_px = PImage.open(p).size
    w = width
    h = w * h_px / w_px
    if h > max_h:
        h = max_h
        w = h * w_px / h_px
    out = [Image(p, width=w, height=h)]
    if caption:
        out.append(P(caption, "cap"))
    else:
        out.append(Spacer(1, 6))
    return [KeepTogether(out)]


def table(rows, widths, header=True, zebra=True, font="cell"):
    data = [[P(c, "cellb" if (header and r == 0) else font) if isinstance(c, str) else c for c in row]
            for r, row in enumerate(rows)]
    t = Table(data, colWidths=widths, repeatRows=1 if header else 0)
    st = [("GRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#bdbdbd")), ("VALIGN", (0, 0), (-1, -1), "TOP"),
          ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4),
          ("TOPPADDING", (0, 0), (-1, -1), 2.5), ("BOTTOMPADDING", (0, 0), (-1, -1), 2.5)]
    if header:
        st.append(("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#f3e5ec")))
    if zebra:
        for r in range(1 if header else 0, len(rows)):
            if r % 2 == 0:
                st.append(("BACKGROUND", (0, r), (-1, r), colors.HexColor("#fafafa")))
    t.setStyle(TableStyle(st))
    return [t, Spacer(1, 6)]


def check_table(rows, widths):
    return table([["", *rows[0]]] + [["\u2610", *r] for r in rows[1:]], [6 * mm] + widths)


def on_page(c, doc):
    c.saveState()
    c.setFont("DV", 7.5)
    c.setFillColor(GREY)
    c.drawString(15 * mm, 9 * mm, f"FEF-AI 4SD robot  -  Assembly manual {VERSION}  -  {DATE}")
    c.drawRightString(A4[0] - 15 * mm, 9 * mm, f"page {doc.page}")
    c.setStrokeColor(colors.HexColor("#e0e0e0"))
    c.line(15 * mm, 12 * mm, A4[0] - 15 * mm, 12 * mm)
    c.restoreState()


def on_first(c, doc):
    pass


# ----------------------------------------------------------------------------------------------------------- content
def cover():
    st = [Spacer(1, 18 * mm), P("FEF-AI 4SD", "title"), Spacer(1, 2 * mm),
          P("Vial-sorting robot  -  Assembly &amp; wiring manual", "sub"), Spacer(1, 8 * mm)]
    st += fig("overview_labeled.png", None)
    st += [Spacer(1, 4 * mm),
           P(f"Manual {VERSION}, {DATE}. Built from the project files: CAD layout v7, "
             "UNO firmware 2.1, wiring tables approved 2026-12-19 (HARDWARE_BUILD.md section 10).", "cap"),
           Spacer(1, 6 * mm)]
    rows = [["Part", "What you do", "Page area"],
            ["0", "Read first: what's final, safety, parts, tools, orientation", "start"],
            ["A", "Mechanical: print, motors, sensors, bumper, decks, arm", "A1-A11"],
            ["B", "Bench electronics: build the sense board and the power bus, set the bucks", "B1-B6"],
            ["C", "Wiring on the robot: every wire, pin by pin", "C1-C10"],
            ["D", "First power-up, software bring-up, calibration", "D1-D7"],
            ["E", "Troubleshooting and wire list", "E1-E2"],
            ["F", "Demo only: the custom PSB (not used in this build)", "F1-F4"]]
    st += table(rows, [15 * mm, 125 * mm, 40 * mm])
    st.append(PageBreak())
    return st


def part0():
    st = H1("0  Read this first")
    st.append(H2("0.1  What is final and what is not"))
    st.append(P("Everything in this manual comes from the design files. Some inputs are still assumptions or "
                "not designed yet. They are listed here once and flagged with a yellow box where they matter:"))
    st += table([["Item", "Status", "What it means for you"],
                 ["Printed part sizes", "Based on ASSUMED sizes of the motors, boards, servo, sensors",
                  "Print ONE motor bracket first and test-fit it (A1). Measure the parts in HARDWARE_BUILD.md "
                  "14.2 and send the numbers; the CAD re-runs in minutes"],
                 ["Still to buy", "USB-C PD trigger 20 V (O1), 3 buck converters (O5), 2 TT motors + wheels (O6), "
                                  "5 A e-marked USB-C cable, in-line fuse holder, 2 lever connectors",
                  "You can do all of Part A and most of Part C without them; power-up (D) needs them"],
                 ["PSB (custom power &amp; sensor board) + its holder", "Demo only, NOT part of this build",
                  "This build uses a hand-wired sense board (B1). Part F shows the PSB for the demo"],
                 ["Edge-sensor outriggers", "New in v7: P1-P4 moved outside the wheels. Wheel size ASSUMED",
                  "Check the 2.5 mm tyre gap with your real wheels (A3); robot is now 214 x 214 mm"],
                 ["Rocker switch, front camera", "No printed mounts yet",
                  "Temporary fixing given in C1 and C9"],
                 ["Camera firmware", "Compiles, not flashed (needs the USB data cables)",
                  "Cameras are wired in C9 and brought up in D5"]],
                [36 * mm, 66 * mm, 78 * mm])
    st.append(H2("0.2  Safety rules (read all of them)"))
    st += steps([
        "The power bank delivers <b>20 V at up to 4.5 A</b>. A short circuit melts wires. Keep the fuse in "
        "and never bypass it. Wire everything <b>with the bank unplugged</b>.",
        "Set every buck converter's output with a multimeter <b>before</b> anything is connected to it (B3). "
        "A buck straight from the box can put out 20 V and kill the Pi, the servos or the shield.",
        "<b>Pull off the HW-130 'PWR' jumper</b> before the motors get power (C4).",
        "The battery-sense divider is <b>47 k / 10 k</b>. The old 20 k / 10 k divider would put 6.7 V on A2 and "
        "damage the UNO.",
        "Power the Pi <b>only through its USB-C port</b>. Never connect anything to the Pi's 5 V pins (2 and 4).",
        "Use <b>one</b> USB-C port of the bank, nothing else plugged in, and don't charge the bank while the "
        "robot runs.",
        "Wheels lifted (robot on a box) for every motor test. Keep fingers away from the arm when it has power. "
        "The rocker switch is the emergency stop.",
        "Operate in the irradiator room only while the source is lowered into its shielded container."])
    st.append(H2("0.3  Parts checklist"))
    st += check_table([["Part", "Qty", "Goes where"],
                       ["Raspberry Pi 5 + micro-SD card (OS + project installed)", "1", "Top of the upper deck, rear"],
                       ["Arduino UNO + HW-130 (L293D) motor shield", "1+1", "Top of the upper deck, middle"],
                       ["PCA9685 16-channel servo board", "1", "Under the upper deck, across the middle"],
                       ["4-DOF MG996R arm kit (4 servos)", "1", "Arm adapter on the upper deck, front"],
                       ["TT gear motors + 65 mm wheels", "4+4", "Under the lower deck, one per corner"],
                       ["M12 NPN NO proximity sensors (FLUMARK) + their nuts", "5", "P1-P4 on the corner outriggers, P5 front"],
                       ["HC-SR04 ultrasonic sensor", "1", "Front wall of the lower deck"],
                       ["Nobis N2961 90 W power bank", "1", "Cradle on the lower deck"],
                       ["USB-C PD trigger board, fixed 20 V", "1", "Lower deck, in front of the bank"],
                       ["5 A e-marked USB-C cable (short)", "1", "Bank -> PD trigger"],
                       ["Buck 5.1 V / 5 A with USB-C output (Buck1)", "1", "Under the upper deck, left"],
                       ["Buck 6.0 V / 8 A or more (Buck2)", "1", "Under the upper deck, centre"],
                       ["Buck 7.4 V / 5 A or more (Buck3)", "1", "Under the upper deck, right"],
                       ["Sense board parts (B1): perfboard about 70 x 50 mm, 5 x 1N5817 (or 1N4148), "
                        "47 k + 10 k resistors, 100 nF, 470 uF / 35 V, 8-pin male header, 2-way + 5 x 3-way "
                        "screw terminals", "1 set", "On top of the power bank"],
                       ["Lever connectors 5-way (Wago 221-415 or similar) or 5-way screw terminal strips", "2",
                        "+20 V bus and GND bus, on the power bank"],
                       ["In-line fuse holder 5 x 20 mm + 5 A slow-blow (T5A) fuse", "1", "In the PD trigger + wire"],
                       ["Rocker switch, 5 A DC or more", "1", "Within reach, rear (C1)"],
                       ["2 x GOOUUU ESP32-S3-CAM (OV5640)", "2", "Front camera, wrist camera"],
                       ["RGB LED (common cathode) + 3 x 330 ohm", "1+3", "Status light, on the Pi"],
                       ["Capacitor 2200 uF / 16 V", "1", "PCA9685 V+ terminal"],
                       ["USB cables: 2 x USB-C<->USB-A data (cameras), 1 x USB-A<->USB-B (UNO)", "3", "To the Pi"],
                       ["Optional: USB webcam (backup)", "1", "Pi USB3 bottom"]],
                      [104 * mm, 14 * mm, 56 * mm])
    st.append(H2("0.4  Screws and small hardware"))
    st += table([["Use", "Hardware", "Qty"],
                 ["Motor brackets + P5 bracket to the lower deck", "M3 x 10 countersunk + nut", "10"],
                 ["Motors to brackets", "The 2 long bolts that come with each TT motor + nuts", "8"],
                 ["Bumper", "M3 x 16 + nut", "4"],
                 ["Standoffs (deck to deck)", "M3 male-female standoffs 30 mm + 24 mm stacked (= 54 mm), "
                                              "nut under the lower deck, M3 x 10 countersunk on top", "6 sets"],
                 ["Raspberry Pi 5", "M2.5 x 8 self-tapping", "4"],
                 ["UNO", "M3 x 8 self-tapping", "4"],
                 ["Base servo into the arm adapter", "M3 self-tapping (servo flange)", "4"],
                 ["Arm adapter to the upper deck", "<b>M4 x 14</b> + nut", "6"],
                 ["Corner outriggers to the lower deck", "M3 x 16 + nut", "8"],
                 ["Bucks + PCA9685 under the upper deck", "M3 x 12 + 5 mm spacer + nut", "about 16"],
                 ["Power bank", "Hook-and-loop strap 20 mm wide", "1"],
                 ["Sense board + the 2 buses on the bank", "Hook-and-loop squares (or foam tape)", "3"],
                 ["Sensors", "M12 nuts (supplied, 2 per sensor)", "10"],
                 ["Cables", "Zip ties 100 mm and 200 mm, heat-shrink, insulation tape", "plenty"]],
                [72 * mm, 88 * mm, 20 * mm])
    st.append(H2("0.5  Tools"))
    st.append(P("Soldering iron + solder, <b>multimeter with continuity beep</b>, wire stripper and cutter, small "
                "flat screwdriver (2.5 mm, for screw terminals), Phillips PH1 and PH2, spanner or pliers for the "
                "M12 nuts, a 2 mm drill bit (used as a height gauge), hot-glue gun, heat gun or lighter, "
                "masking tape + pen for wire labels, 3D printer with PETG."))
    st.append(H2("0.6  Names used in this manual"))
    st.append(P("<b>Front</b> is the bumper end. <b>Left</b> and <b>right</b> are as seen from behind the robot "
                "looking forward. Motors are M1-M4, sensors P1-P5 (the names the firmware and the HW-130 "
                "terminals use)."))
    st += fig("orientation.png", "Robot from above. Yellow dashed = TT motors under the lower deck; blue = "
                                 "proximity sensors.", max_h=150 * mm)
    st.append(box("Label every wire at both ends with masking tape as you fit it, using the wire IDs of "
                  "Appendix E2 (W1, W2 ...). It makes fault-finding later ten times faster.", "tip"))
    st.append(PageBreak())
    return st


def partA():
    st = H1("A  Mechanical assembly", "#37474f")
    st.append(H2("A1  Print the parts"))
    st += table([["File (cad/stl/)", "Qty", "Orientation on the bed", "Supports"],
                 ["deck1.stl  (lower deck)", "1", "Flat, bottom face down", "None"],
                 ["deck2.stl  (upper deck)", "1", "Flat, bottom face down", "None"],
                 ["motor_bracket_A_FL_RR.stl", "2", "On one end, L profile flat", "None"],
                 ["motor_bracket_B_FR_RL.stl", "2", "On one end, L profile flat", "None"],
                 ["p5_bracket.stl", "1", "On its side, L profile flat", "None"],
                 ["sensor_outrigger_A_FL_RR.stl", "2", "On its outer end face (the flat 107 mm end)", "None"],
                 ["sensor_outrigger_B_FR_RL.stl", "2", "Same (mirror image of A)", "None"],
                 ["bumper.stl", "1", "Upside down (deck face on the bed)", "None"],
                 ["arm_adapter.stl", "1", "Disc down", "None"],
                 ["camera_cradle.stl", "1", "Back down", "None"]],
                [58 * mm, 12 * mm, 80 * mm, 30 * mm])
    st.append(P("Recommended: PETG, 0.2 mm layers, 3 walls, 30 % infill. Everything fits a 220 mm bed."))
    st.append(box("Print <b>one motor bracket first</b> and hold it against a TT motor: the two slots must line up "
                  "with the motor's mounting holes. The slot positions are assumed (4 and 20 mm from the axle). "
                  "If they don't line up, stop and send the measurement before printing the rest.", "open"))
    st.append(H2("A2  Motor brackets and TT motors"))
    st += fig("deck1_top.png", "Lower deck from above (front at the top). Numbers refer to the steps.",
              max_h=128 * mm)
    st += fig("motor_corner.png", "Left: how a bracket holds a motor. Right: which bracket goes where.",
              max_h=95 * mm)
    st += steps([
        "Lay the lower deck upside down on a towel.",
        "Put each bracket on its corner (right-hand picture): bracket <b>A</b> at M1 front-left and M3 "
        "rear-right, bracket <b>B</b> at M4 front-right and M2 rear-left. The wall stands on the <b>inner</b> "
        "side of where the motor goes; the flange lies flat on the deck.",
        "Fix each bracket with 2 x M3 x 10 countersunk screws pushed in <b>from the top</b> of the deck "
        "(heads sink flush, the power bank sits on them) and a nut under the flange. 8 screws for the 4 brackets.",
        "Hold a TT motor against the outer face of the wall: axle at the <b>outer</b> (front or rear) end, "
        "motor body flush with the deck's side edge, wires pointing inwards.",
        "Push the motor's two long bolts through the motor and the two slots, nuts on the inside. Slide the motor "
        "up or down in the slots until the axle is level with the others, then tighten.",
        "Push the wheels on. Tag each motor's wires <b>M1 / M2 / M3 / M4</b> right now (orientation page) and run "
        "them up through the nearest motor-wire slot (5 on the deck picture)."])
    st.append(H2("A3  Edge sensors P1-P4"))
    st += fig("sensor_mount.png", None, max_h=85 * mm)
    st.append(P("P1 front-left, P2 front-right, P3 rear-left, P4 rear-right (1 on the deck picture). Each sensor "
                "sits on a printed corner outrigger, outside the wheel, so it reaches a table edge before the wheel "
                "does from any direction. Tag each cable P1-P4."))
    st.append(box("The outriggers pass 2.5 mm above/beside the tyre with the ASSUMED 65 x 26 mm wheels. Fit a "
                  "wheel and spin it by hand: if it rubs, stop and send the wheel size.", "open"))
    st.append(box("The 2 mm gap is for a <b>steel</b> plate. If the table turns out to be aluminium (open item O3), "
                  "the range drops to a third: set 1-1.5 mm instead.", "note"))
    st.append(H2("A4  Column sensor P5 and bumper"))
    st += fig("p5_bumper.png", None, max_h=72 * mm)
    st += steps([
        "Screw one M12 nut onto P5, push it through the P5 bracket hole so the face points <b>forward</b>, add the "
        "second nut. Don't tighten yet.",
        "Bolt the P5 bracket under the front of the lower deck with 2 x M3 x 10 countersunk from the top + nuts.",
        "Bolt the bumper under the deck: 4 x M3 x 16 down through the deck grid holes, nuts under the two tabs.",
        "Turn P5's nuts until its face sits <b>about 1 mm behind</b> the thin skin in the middle of the bumper "
        "(it must not touch it), then tighten. When the steel column touches the bumper, P5 sees it through "
        "the skin."], start=1)
    st.append(H2("A5  Ultrasonic sensor"))
    st.append(P("Push the HC-SR04's two silver transducers into the two round holes of the front wall from behind, "
                "pins pointing up/back. Fix with a dab of hot glue at the board corners (no glue on the "
                "transducers). Tag the 4-wire lead 'US'."))
    st.append(H2("A6  Power bank and PD trigger"))
    st += steps([
        "Thread the hook-and-loop strap through the 4 strap slots (4 on the deck picture).",
        "Lay the bank in the cradle with its <b>USB-C ports facing the front</b> (the cradle is open there).",
        "Fix the PD trigger board on the grid in front of the bank with foam tape or M3 spacers, its USB-C "
        "input towards the bank.",
        "Plug the <b>5 A e-marked</b> USB-C cable from bank port C1 (or C2) to the trigger. Nothing else goes "
        "into the bank, ever. Leave the bank switched off."])
    st.append(H2("A7  Standoffs"))
    st.append(P("Build 6 posts of 54 mm (30 mm + 24 mm male-female standoffs). Push each male end down through a "
                "standoff hole of the lower deck (2 on the deck picture) and fit a nut underneath."))
    st += fig("stack_side.png", "Side view of the finished stack. All heights in mm.", max_h=95 * mm)
    st.append(H2("A8  Under the upper deck: bucks and PCA9685"))
    st += fig("deck2_top.png", None, max_h=115 * mm)
    st.append(box("Set each buck's output voltage <b>on the bench first</b> (B3), then mount it. Turning the "
                  "trimmer once it hangs under the deck is awkward.", "warn"))
    st += steps([
        "Turn the upper deck upside down. Mount (right-hand picture): <b>Buck2</b> (6.0 V, the big one) in the "
        "centre rear, <b>Buck1</b> (5.1 V) on the left, <b>Buck3</b> (7.4 V) on the right, <b>PCA9685</b> "
        "across the middle with its servo headers easy to reach.",
        "Use M3 x 12 screws through the deck's grid holes, a 5 mm spacer, the module, a nut. Pick the grid holes "
        "that match each module.",
        "Keep the area under the arm (front) clear: six M4 nuts hang there."])
    st.append(H2("A9  Pi and UNO on top"))
    st += steps([
        "Raspberry Pi 5 on the 4 rear bosses with 4 x M2.5 x 8 self-tapping screws: USB/Ethernet end to the "
        "<b>right</b>, USB-C power and HDMI to the <b>rear</b> edge.",
        "UNO on the 4 middle bosses with 4 x M3 x 8 self-tapping screws: USB-B and barrel jack to the "
        "<b>right</b>. Plug the HW-130 shield on top."])
    st.append(box("The boss positions come from the standard Pi 5 and UNO R3 drawings. Lay each board on its bosses "
                  "before screwing: if a hole is off by more than 0.5 mm, tell me rather than forcing it.", "open"))
    st.append(H2("A10  Arm adapter, base servo, arm"))
    st += steps([
        "Stand the base servo upright in the adapter's pocket, output shaft on the centre line; its mounting flange "
        "rests on the tower. Fix the flange with 4 M3 self-tapping screws into the end walls.",
        "Feed the servo cable down through the pocket slot and the deck's 25 mm cable hole.",
        "Bolt the adapter to the upper deck with <b>6 x M4 x 14</b> + nuts underneath. The bolt must not stick out "
        "more than 2 mm below the nut (the sense board sits underneath).",
        "Build the rest of the arm on the base servo following the arm kit's own instructions, but <b>don't fit "
        "the servo horns' final screws</b> until the servos have been centred in D6.",
        "Zip-tie the camera cradle to the gripper's servo bracket (two short slots) and the wrist camera board "
        "into it (two long slots), USB-C end open."])
    st.append(box("The adapter assumes the arm's base is a standard MG996R. If the kit has its own base plate, "
                  "only the adapter changes; send me its hole pattern.", "open"))
    st.append(H2("A11  Close the stack (after Part C wiring under the upper deck)"))
    st.append(P("Route the cables that go up (motor wires, J11 lead from the sense board, camera cables) through "
                "the two cable slots, set the upper deck on the six posts, and screw it down with 6 x M3 x 10 "
                "countersunk screws."))
    st.append(PageBreak())
    return st


def partB():
    st = H1("B  Bench electronics", "#2e7d32")
    st.append(H2("B1  Build the sense board"))
    st.append(P("The sense board carries what the five sensors and the UNO need: the sensor terminals, one diode "
                "per sensor, the 20 V sense divider and a bulk capacitor. It is a hand-wired version of the "
                "custom PSB's sensor half (Part F), with the same header pin order."))
    st += fig("sense_board.png", None, max_h=110 * mm)
    st += steps([
        "Perfboard about 70 x 50 mm. Two bare tinned wires along the top edge: the <b>+20 V rail</b> and the "
        "<b>GND rail</b>. A 2-way screw terminal 'IN' at their left end (W38 / W39 come in here).",
        "<b>470 uF / 35 V</b> across the rails: long leg (+) to +20 V, the stripe to GND.",
        "Five 3-way terminals along the bottom edge, P1 ... P5: '+' to the +20 V rail, '-' to the GND rail. "
        "Use insulated wire: each '+' link crosses the GND rail.",
        "One diode per 'S': the <b>band</b> (cathode) towards the terminal, the other end to header <b>J11</b> "
        "pin 1 ... 5. 1N5817 is best, 1N4148 works.",
        "<b>R1 47 k</b> from +20 V to J11 pin 6; <b>R2 10 k</b> and <b>100 nF</b> from pin 6 to GND. Pin 7 to "
        "GND. Pin 8 stays free.",
        "Meter check, no power: +20 V rail to GND rail no steady beep; pin 6 to GND about 8.3 k; diode test from "
        "each 'S' to its header pin reads 0.2-0.6 V one way and nothing the other way."])
    st.append(box("Diode direction matters: the <b>band</b> goes towards the sensor terminal 'S'. Wrong way round, "
                  "the UNO pin never goes LOW and the robot sees an 'edge' everywhere (safe, but it won't move).",
                  "warn"))
    st.append(H2("B2  The power bus"))
    st += steps([
        "Cut the PD trigger's <b>+</b> wire (W2, 18 AWG red) and put the <b>in-line fuse holder</b> in it, close to "
        "the trigger. Fuse in.",
        "<b>W4</b>: fuse holder -> one switch contact. <b>W5</b>: other switch contact -> the <b>+20 V bus</b> "
        "(first lever connector, mark it red).",
        "<b>W3</b>: PD trigger <b>-</b> -> the <b>GND bus</b> (second lever connector, mark it black).",
        "Lever connectors: strip 11 mm, lift the lever, push the wire fully in, close the lever, tug to check. "
        "Each connector takes 5 wires: the +20 V bus gets W5, Buck1/2/3 IN+ and W38; the GND bus gets W3, "
        "Buck1/2/3 IN- and W39."])
    st.append(box("Insulate the fuse holder's and the switch's joints with heat-shrink. The fuse protects every "
                  "wire after it, so nothing may join the + wire between the trigger and the fuse.", "warn"))
    st.append(H2("B3  First power-up and setting the bucks"))
    st += steps([
        "Nothing else on the buses yet. Bank on, switch on. Measure between the +20 V bus and the GND bus: "
        "<b>19.5-20.5 V</b>. Nothing: see E1.",
        "Switch off. Buck1 IN+ / IN- (W6 / W7) into the buses. Switch on, turn Buck1's trimmer until its output "
        "reads <b>5.10-5.15 V</b> with nothing connected. Switch off.",
        "Same for Buck2 (W8 / W9): <b>6.0 V</b>. Same for Buck3 (W10 / W11): <b>7.4 V</b>.",
        "Sense board: W38 (+) and W39 (-), 20 AWG, from the buses into its 'IN' terminal. Switch on and measure "
        "J11 pin 6 to pin 7: about <b>3.5 V</b> (20 V x 10 / 57). Switch off.",
        "Mark each buck with its voltage on tape. Now mount them (A8)."])
    st.append(box("If your Buck1 has a fixed 5 V USB-C output with no trimmer, skip its adjustment but check it "
                  "reads at least 5.05 V; the Pi warns below 4.8 V under load.", "note"))
    st.append(H2("B4  Sensor bench test"))
    st += fig("sensor_wiring.png", None, max_h=70 * mm)
    st += steps(["Wire each sensor to its sense-board terminal (P1 ... P5): <b>brown</b> to '+', <b>blue</b> to '-', "
                 "<b>black</b> to 'S'.",
                 "Switch on and hold a piece of steel 2 mm in front of each sensor: its own LED lights. The UNO "
                 "check comes in D4."])
    st.append(H2("B5  RGB status LED"))
    st += fig("rgb_led.png", None, max_h=48 * mm)
    st.append(P("Solder a 330 ohm resistor into the red, green and blue legs, crimp or solder female Dupont ends, "
                "insulate with heat-shrink. The long (common) leg gets a plain Dupont lead."))
    st.append(H2("B6  2200 uF capacitor on the PCA9685"))
    st.append(P("It goes into the PCA9685's V+ screw terminal together with the Buck2 wires: <b>long leg into '+', "
                "the striped leg into '-'</b>. It stops the Pi from browning out when several servos start at "
                "once."))
    st.append(PageBreak())
    return st


def partC():
    st = H1("C  Wiring on the robot", "#1565c0")
    st.append(P("Work with the bank <b>unplugged</b>. Use red for every + and black for every GND. Wire IDs (W..) "
                "refer to the wire list in E2."))
    st += fig("power_overview.png", "The power path. Thick lines carry current: use 18 AWG unless noted.",
              max_h=100 * mm)
    st.append(H2("C1  Power bus and sense board on the robot"))
    st.append(P("The two lever connectors and the sense board lie on top of the power bank, front half, under the "
                "arm adapter. Fix each with a hook-and-loop square so the bank can still come out. Header J11 "
                "points to the rear. Nothing may stick up more than 17 mm from the bank: the arm's nuts are above."))
    st += steps([
        "<b>W2-W5</b>: fuse and switch, already done in B2. Fix the switch where you can reach it at the rear "
        "(hot glue or a zip tie to a rear standoff).",
        "<b>W6-W11</b>: buses -> Buck1/2/3 IN. Leave some slack: the bucks hang from the upper deck.",
        "<b>W38 / W39</b>: buses -> sense board 'IN', as in B3.",
        "<b>W17-W21</b>: sensor cables P1-P5 into the sense board terminals as in B4. Extend short cables with "
        "22 AWG, soldered and heat-shrunk.",
        "<b>W22</b>: J11 -> UNO, a female-female Dupont lead (7 wires) up through a cable slot (pin map in B1)."])
    st.append(H2("C2  Raspberry Pi GPIO"))
    st += fig("pi_header.png", "Pin 1 is the square pad at the end of the header away from the USB ports. "
                               "Only the coloured pins are used.", max_h=120 * mm)
    st.append(H2("C3  PCA9685 and the arm servos"))
    st += fig("pca9685.png", None, max_h=100 * mm)
    st += steps(["<b>W23</b>: 4 Dupont wires Pi pin 1 -> VCC, pin 3 -> SDA, pin 5 -> SCL, pin 9 -> GND.",
                 "<b>W13/W14</b>: Buck2 OUT + / - into the V+ terminal, with the 2200 uF capacitor (B6).",
                 "<b>W30-W33</b>: servo plugs into channels 0-3, brown wire on the GND row: CH0 base, CH1 shoulder, "
                 "CH2 elbow, CH3 gripper. Use servo extension leads where a cable is short."])
    st.append(H2("C4  HW-130 shield: motors, motor power, UNO inputs"))
    st += fig("hw130.png", None, max_h=110 * mm)
    st += steps([
        "<b>Pull off the PWR jumper</b> next to the EXT_PWR terminal and keep it in a bag.",
        "<b>W15/W16</b>: Buck3 OUT + to EXT_PWR '+M', OUT - to EXT_PWR 'GND' (20 AWG).",
        "<b>W26-W29</b>: each motor's two wires into its M terminal: M1 front-left, M2 rear-left, M3 rear-right, "
        "M4 front-right. Which wire goes left or right doesn't matter now: D3 fixes any motor that runs "
        "backwards.",
        "J11 lead: pin 1 -> pad 2 (D2), pin 2 -> SERVO_2 'S' (D9), pin 3 -> SERVO_1 'S' (D10), pin 4 -> A3, "
        "pin 5 -> A4, pin 6 -> A2, pin 7 -> GND. Pin 8 stays free."])
    st.append(box("If pad '2' has no pin, solder a single header pin into it. On some HW-130 boards the free "
                  "digital pins are only reachable on the UNO's own header under the shield: then use a stacking "
                  "header or solder the wire to the shield's pin 2 from below.", "note"))
    st.append(H2("C5  Ultrasonic sensor"))
    st += fig("ultrasonic.png", "W25: VCC -> shield 5 V row, Trig -> A0, Echo -> A1, GND -> GND row.",
              max_h=50 * mm)
    st.append(H2("C6  RGB LED"))
    st.append(P("<b>W24</b>: red-leg resistor -> Pi pin 26, green -> pin 24, blue -> pin 22, long leg -> pin 20 "
                "(picture in B5). Fix the LED where it can be seen, e.g. hot-glued at the rear edge of the upper "
                "deck."))
    st.append(H2("C7  Pi power"))
    st.append(P("<b>W12</b>: Buck1's USB-C output -> the Pi's USB-C power port (USB-C lead or a USB-C pigtail "
                "soldered to Buck1 OUT). Nothing on the Pi's 5 V pins."))
    st.append(H2("C8  USB data cables"))
    st += fig("usb.png", None, max_h=72 * mm)
    st += steps(["<b>W34</b>: UNO USB-B -> Pi USB2 (black) bottom port.",
                 "<b>W35</b>: front camera -> Pi USB3 (blue) top port. <b>W36</b>: wrist camera -> USB2 (black) "
                 "top port. <b>W37</b>: optional webcam -> USB3 bottom.",
                 "The ports matter: the software tells the identical cameras apart by port."])
    st.append(H2("C9  Cameras"))
    st.append(P("Each GOOUUU board has two USB-C sockets. The one marked <b>USB</b> (native ESP32-S3 USB) goes to the "
                "Pi; the one next to the CH340 chip (<b>COM / TTL</b>) is only for flashing from the Mac."))
    st.append(box("<b>Front camera mount isn't designed yet.</b> For now zip-tie the board to the two front-left "
                  "standoffs, lens facing forward and tilted about 20 degrees down at the table. The wrist "
                  "camera's USB cable runs along the arm: leave a loop at every joint and at the base so the arm "
                  "can turn its full range.", "open"))
    st.append(H2("C10  Final wiring check (bank still unplugged)"))
    st += check_table([["Check", "Expected"],
                       ["Meter on continuity: +20 V bus to GND bus", "No steady beep"],
                       ["Buck1, Buck2, Buck3 OUT + to OUT -", "No steady beep"],
                       ["HW-130 PWR jumper", "Removed"],
                       ["Divider resistors on the sense board", "R1 = 47 k (yellow-violet-orange), "
                        "R2 = 10 k (brown-black-orange)"],
                       ["Diodes on the sense board", "Band towards each 'S' terminal"],
                       ["Pi pins 2 and 4", "Nothing connected"],
                       ["Servo plugs", "Brown on the GND row, channels 0-3"],
                       ["Sensor wires", "Brown '+', blue '-', black 'S' on every terminal"],
                       ["Every wire", "Labelled at both ends, no bare copper outside a terminal"],
                       ["Fuse", "5 A slow-blow in the in-line holder"]],
                      [100 * mm, 74 * mm])
    st.append(PageBreak())
    return st


def partD():
    st = H1("D  First power-up and bring-up", "#6a1b9a")
    st.append(H2("D1  One rail at a time"))
    st += steps([
        "Pull Buck2's and Buck3's IN+ wires (W8, W10) out of the +20 V bus and tape the ends. Only Buck1 -> Pi "
        "is connected.",
        "Bank on, switch on: the Pi boots. In a terminal on the Pi: "
        f"{code('vcgencmd get_throttled')} must print {code('throttled=0x0')} (no under-voltage).",
        f"Install the Pi profile once: {code('./scripts/setup/install.sh --profile pi')} (sets "
        f"{code('usb_max_current_enable=1')}), then reboot.",
        "Switch off, push W8 back in (servo rail). Switch on: no servo should twitch hard. "
        f"{code('i2cdetect -y 1')} must show <b>40</b> (the PCA9685).",
        "Switch off, push W10 back in (motor rail)."])
    st.append(H2("D2  Flash and check the UNO"))
    st += steps([f"From the Pi: {code('./scripts/setup/setup_arduino.sh --flash')} (or upload "
                 f"{code('arduino/robot/robot.ino')} from the Arduino IDE).",
                 f"Open a serial monitor at 115200 baud, send {code('STATUS?')}: the reply contains "
                 f"{code('\"fw\":\"robot 2.1\"')}."])
    st.append(H2("D3  Motors (wheels lifted!)"))
    st += steps([f"In {code('config.json')} set {code('\"proximity\": {\"enabled\": false}')}: lifted wheels "
                 "read 'edge' everywhere and would block every move.",
                 f"Robot on a box, wheels free. Run {code('python tools/hardware/wiring_test.py --port /dev/ttyACM0')} "
                 "and follow its prompts.",
                 "A wheel that turns the wrong way: switch off and swap that motor's two wires in its M terminal."])
    st.append(H2("D4  Proximity sensors at the UNO"))
    st += steps(["Hold steel 2 mm under each sensor: measure its UNO pin (D2, D9, D10, A3, A4) against GND. It must "
                 "read <b>below 1.3 V</b> with metal, about 5 V without.",
                 f"{code('STATUS?')} shows the sensor's bit in {code('prox')}."])
    st.append(H2("D5  Cameras (after flashing them)"))
    st.append(P(f"Flash both boards following {code('esp32/uvc_cam/README.md')} (front first, the log must say "
                "'camera found'). Plug them into their Pi ports (C8), then: "
                f"{code('v4l2-ctl --list-devices')}, {code('./scripts/setup/setup_cameras.sh')}, and set "
                f"{code('cameras.front.source = \"/dev/cam-front\"')}, "
                f"{code('cameras.wrist.source = \"/dev/cam-wrist\"')}, {code('cameras.wrist.enabled = true')} in "
                f"{code('config.json')}."))
    st.append(H2("D6  Arm"))
    st += steps(["Arm free to move, hands away. Run "
                 f"{code('python tools/hardware/calibrate_arm.py')}; it moves the servos to the 'home' angles "
                 "of config.json (base 90, shoulder 110, elbow 150, gripper 60 degrees).",
                 "Fit the horns so that in this position the base faces straight forward and the arm is folded "
                 "up clear of the decks; screw the horns down. Exact angles don't matter: the poses are re-taught "
                 "in the next step.",
                 "Jog each joint (keys 1-4 select, a / d move) and save the poses it asks for (home, carry, "
                 "pick_ready, ...)."])
    st.append(H2("D7  First run on the table"))
    st += steps([f"Set {code('\"proximity\": {\"enabled\": true}')} again. On start the log shows "
                 f"{code('[safety] proximity sensors enabled: mask 31')}.",
                 "Drive slowly towards a table edge: the robot must stop with the front sensors still over the "
                 "plate. Drive gently into the column: it stops on CONTACT.",
                 "Check the bank's own charge display before every session; sessions of 1.5 h at most."])
    st.append(PageBreak())
    return st


def partE():
    st = H1("E  Troubleshooting and wire list", "#455a64")
    st.append(H2("E1  Troubleshooting"))
    st += table([["Symptom", "Check, in this order"],
                 ["No 20 V between the buses", "Fuse in and intact; switch on; PD trigger output 20 V (meter); "
                  "5 A e-marked cable; nothing else plugged into the bank; bank switched on"],
                 ["Pi shows a lightning bolt / throttled not 0x0", "Buck1 output under load (5.1-5.2 V); thin or long "
                  "USB-C lead; usb_max_current_enable set (D1)"],
                 ["Pi reboots when the arm moves", "2200 uF capacitor on V+ (B6); Buck2 really is a >= 8 A module; "
                  "Buck2 not connected to the Pi rail"],
                 ["i2cdetect shows no 40", "SDA/SCL swapped (pin 3 = SDA); VCC on pin 1 (3V3) not 5 V; GND pin 9"],
                 ["No motor turns", "PWR jumper removed AND Buck3 on EXT_PWR (+M / GND); 7.4 V at EXT_PWR; "
                  "proximity disabled for bench tests (D3)"],
                 ["One wheel turns backwards", "Swap that motor's two wires in its M terminal"],
                 ["A sensor always reads 'edge'", "Brown/blue/black on the right screws; its LED lights over steel; "
                  "face height (A3); J11 pin on the right UNO pin"],
                 ["UNO pin reads above 1.3 V with metal", "Diode orientation on the sense board (band towards 'S'); sensor height; "
                  "plate material (aluminium = closer)"],
                 ["Camera not listed by v4l2-ctl", "Cable in the board's USB (native) socket, not COM; a data cable, "
                  "not charge-only; the board was flashed"],
                 ["Power bank switches off", "Peak load: don't run arm and motors flat out together; 5 A cable; "
                  "bank charge"]],
                [55 * mm, 125 * mm])
    st.append(H2("E2  Wire list (label both ends)"))
    rows = [["ID", "From", "To", "Wire"],
            ["W1", "Power bank USB-C C1", "PD trigger USB-C in", "5 A e-marked USB-C"],
            ["W2", "PD trigger +", "In-line fuse holder", "18 AWG red"],
            ["W3", "PD trigger -", "GND bus", "18 AWG black"],
            ["W4", "In-line fuse holder", "Rocker switch contact 1", "18 AWG red"],
            ["W5", "Rocker switch contact 2", "+20 V bus", "18 AWG red"],
            ["W6 / W7", "+20 V bus / GND bus", "Buck1 IN+ / IN-", "18 AWG red / black"],
            ["W8 / W9", "+20 V bus / GND bus", "Buck2 IN+ / IN-", "18 AWG red / black"],
            ["W10 / W11", "+20 V bus / GND bus", "Buck3 IN+ / IN-", "18 AWG red / black"],
            ["W12", "Buck1 USB-C out", "Pi 5 USB-C power", "USB-C lead / pigtail"],
            ["W13 / W14", "Buck2 OUT+ / OUT-", "PCA9685 V+ terminal + / - (+2200 uF)", "18 AWG red / black"],
            ["W15 / W16", "Buck3 OUT+ / OUT-", "HW-130 EXT_PWR +M / GND", "20 AWG red / black"],
            ["W17-W21", "Sensors P1-P5 brown/blue/black", "Sense board P1-P5 + / - / S", "sensor cable (+22 AWG)"],
            ["W22", "Sense board J11 pins 1-7", "UNO D2, D9 (SERVO_2 S), D10 (SERVO_1 S), A3, A4, A2, GND", "Dupont F-F x 7"],
            ["W23", "Pi pins 1, 3, 5, 9", "PCA9685 VCC, SDA, SCL, GND", "Dupont F-F x 4"],
            ["W24", "Pi pins 26, 24, 22, 20", "RGB LED R, G, B (via 330 ohm), common", "Dupont F-F x 4"],
            ["W25", "HC-SR04 VCC, Trig, Echo, GND", "Shield 5V row, A0, A1, GND row", "Dupont F-F x 4"],
            ["W26-W29", "Motors M1-M4", "HW-130 M1-M4 terminals", "motor leads"],
            ["W30-W33", "Servos base, shoulder, elbow, gripper", "PCA9685 CH0-CH3", "servo leads"],
            ["W34", "UNO USB-B", "Pi USB2 black, bottom", "USB-A <-> USB-B"],
            ["W35", "Front camera USB (native)", "Pi USB3 blue, top", "USB-C <-> USB-A data"],
            ["W36", "Wrist camera USB (native)", "Pi USB2 black, top", "USB-C <-> USB-A data"],
            ["W37", "USB webcam (optional)", "Pi USB3 blue, bottom", "its own cable"],
            ["W38 / W39", "+20 V bus / GND bus", "Sense board IN + / -", "20 AWG red / black"]]
    st += table(rows, [17 * mm, 52 * mm, 76 * mm, 35 * mm])
    st.append(Spacer(1, 6))
    st.append(P("Design files: HARDWARE_BUILD.md (sections 4, 5, 10, 11, 14), cad/stl/ (print files).", "small"))
    st.append(PageBreak())
    return st


def partF():
    st = H1("F  Demo only: the custom PSB", "#00796b")
    st.append(box("<b>Not part of this build.</b> The prototype runs on the sense board and the lever-connector "
                  "buses of Part B. This part shows what a custom printed circuit board would replace, for the "
                  "demo. Nothing here needs to be built.", "note"))
    st.append(H2("F1  What the PSB replaces"))
    st += table([["In this build (loose parts)", "With the PSB"],
                 ["Hand-wired perfboard: every link soldered by hand", "All links in copper, labels on the board"],
                 ["Two lever connectors as +20 V and GND buses", "Screw terminals J1-J5 on one board"],
                 ["In-line fuse holder in the trigger's + wire", "Fuse holder F1 on the board"],
                 ["Switch wired between the fuse and the bus", "Switch plugs into J2"],
                 ["Board and buses held on the bank with hook-and-loop", "One printed holder (psb_holder.stl)"],
                 ["Faults: check each hand-made joint", "Faults: board tested once, then swap"]],
                [90 * mm, 90 * mm])
    st.append(P("Board files: electronics/robot/ (schematic PDF, KiCad board, gerbers zip, parts list "
                "psb_bom.csv). The printed holder is in its own Fusion file, 'PSB holder (demo)'."))
    st.append(H2("F2  The board's connections"))
    st += fig("psb_map.png", "PSB from the parts side. Top row = power (5.08 mm terminals), bottom row = sensors "
                             "(3.5 mm terminals).", max_h=140 * mm)
    st += fig("j11_map.png", "J11: same pin order as the sense board's J11, so the UNO side stays the same.",
              max_h=80 * mm)
    st.append(H2("F3  Soldering order"))
    st += fig("psb_solder.png", None, max_h=110 * mm)
    st.append(H2("F4  Swapping it in later"))
    st += table([["Loose build", "Goes to on the PSB"],
                 ["PD trigger + / - (W2 / W3)", "J1: right = +, left = -"],
                 ["Rocker switch (W4 / W5)", "J2"],
                 ["Buck1 / Buck2 / Buck3 IN (W6-W11)", "J3 / J4 / J5: right = +, left = -"],
                 ["Sensors P1-P5 (W17-W21)", "J6-J10: + / - / S"],
                 ["J11 Dupont lead to the UNO (W22)", "J11: unchanged"],
                 ["Sense board, both buses, in-line fuse holder, W38 / W39", "Not needed"]],
                [90 * mm, 90 * mm])
    return st


def glue(story):
    """Keep every section heading on the same page as the block that follows it."""
    out, i = [], 0
    while i < len(story):
        f = story[i]
        if isinstance(f, Paragraph) and f.style.name == "h2" and i + 1 < len(story):
            nxt = story[i + 1]
            out.append(KeepTogether([f] + (list(nxt._content) if isinstance(nxt, KeepTogether) else [nxt])))
            i += 2
            continue
        out.append(f)
        i += 1
    return out


def build():
    figures_only = "--no-figures" not in sys.argv
    if figures_only:
        for f in figures.ALL:
            f()
    doc = SimpleDocTemplate(OUT, pagesize=A4, leftMargin=15 * mm, rightMargin=15 * mm, topMargin=13 * mm,
                            bottomMargin=16 * mm, title="FEF-AI 4SD robot - Assembly manual",
                            author="FEF-AI 4SD project", subject="Assembly and wiring")
    story = cover() + part0() + partA() + partB() + partC() + partD() + partE() + partF()
    doc.build(glue(story), onFirstPage=on_first, onLaterPages=on_page)
    print("wrote", OUT)


if __name__ == "__main__":
    build()
