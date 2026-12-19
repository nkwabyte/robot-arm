"""Build the power & sensor board (PSB) from electronics/robot/robot.net, autoroute it with Freerouting, add copper
zones and save electronics/robot/robot.kicad_pcb.

Run with KiCad's Python (it has the pcbnew module):
  /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
      electronics/tools/build_pcb.py
Board: 59 x 48 mm, 2 layers, 1.6 mm. Mounted upright behind the power bank, parts facing the rear of the robot.
Coordinates below are board mm from the top-left corner; the top edge is the top of the board when mounted.
"""
import os
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import kisch  # noqa: E402

ROBOT = os.path.join(HERE, "..", "robot")
FPDIR = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints"
JAR = os.path.join(HERE, "freerouting", "freerouting-2.6.0.jar")
W, H = 59.0, 48.0
OX, OY = 100.0, 100.0                       # board origin on the KiCad page

# ref: (x, y, rotation deg). Top row: power terminals, wire entry up. Bottom row: sensor terminals, wire entry down.
SX = [2.6 + 11.6 * i for i in range(5)]     # sensor terminal pin 1 x
PLACE = {
    "J3": (8.6, 6, 180), "J4": (19.9, 6, 180), "J5": (31.2, 6, 180), "J2": (42.5, 6, 180), "J1": (53.8, 6, 180),
    "F1": (53.8, 17, 180),
    "J11": (6.0, 14.5, 90),
    "C1": (3.0, 22.6, 0), "C4": (12.6, 22.6, 0),
    "D6": (21.0, 21.0, 0), "C2": (27.5, 24.5, 90),
    "R1": (25.0, 37.5, 90), "R2": (29.0, 37.5, 90), "R3": (38.6, 37.5, 90),
    "H1": (15.4, 32.0, 0), "H2": (50.2, 32.0, 0),
}
for i in range(5):
    PLACE[f"J{6 + i}"] = (SX[i], 42.7, 0)
    PLACE[f"D{1 + i}"] = (SX[i] + 7.0, 37.0, 90)

# silkscreen designators that fit; everything else goes to F.Fab. Plus function labels next to the terminals.
REF_AT = {"F1": (38.0, 22.8), "J11": (14.9, 11.9), "H1": (15.4, 27.6), "H2": (50.2, 27.6)}
# front: one label per header pin, in the gap between J11 and the capacitors
LABELS = [(t, 6.0 + 2.54 * i, 17.0) for i, t in enumerate(("D2", "D9", "D10", "A3", "A4", "A2", "G", "G"))]
# back (mirrored): labels sit right under/over each terminal, so they line up whichever side you look from
TOP = (("J3", "BUCK1"), ("J4", "BUCK2"), ("J5", "BUCK3"), ("J2", "SWITCH"), ("J1", "20V IN"))
BACK = [(name, PLACE[j][0] - 2.54, 11.0) for j, name in TOP]                          # pair centre
BACK += [(t, PLACE[j][0] + dx, 9.0) for j, _ in TOP if j != "J2" for t, dx in (("+", 0.0), ("-", -5.08))]
BACK += [(f"P{i + 1} {n}", SX[i] + 3.5, 39.0) for i, n in enumerate(("FL", "FR", "RL", "RR", "COL"))]
BACK += [(t, SX[i] + 3.5 * k, 40.5) for i in range(5) for k, t in enumerate(("+", "-", "S"))]
BACK += [("J11 to UNO", 14.9, 16.8), ("FUSE 5A T 5x20", 42.5, 20.5), ("S = sensor black wire", 29.5, 34.6)]

POWER_NETS = ("/VIN_RAW", "/VFUSED", "/+20V", "/GND")


def mm(v):
    return pcbnew.FromMM(v)


def pt(x, y):
    return pcbnew.VECTOR2I(mm(OX + x), mm(OY + y))


def read_netlist():
    t = kisch.parse(open(os.path.join(ROBOT, "robot.net"), encoding="utf-8").read())
    comps = {}
    for c in kisch.find(kisch.find(t, "components")[0], "comp"):
        ref = kisch.sval(kisch.find(c, "ref")[0][1])
        comps[ref] = {"value": kisch.sval(kisch.find(c, "value")[0][1]),
                      "fp": kisch.sval(kisch.find(c, "footprint")[0][1]),
                      "uuid": kisch.sval(kisch.find(c, "tstamps")[0][1])}
    nets = {}
    for n in kisch.find(kisch.find(t, "nets")[0], "net"):
        name = kisch.sval(kisch.find(n, "name")[0][1])
        nets[name] = [(kisch.sval(kisch.find(x, "ref")[0][1]), kisch.sval(kisch.find(x, "pin")[0][1]))
                      for x in kisch.find(n, "node")]
    return comps, nets


def segment(board, a, b, layer=pcbnew.Edge_Cuts, width=0.1):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(a)
    s.SetEnd(b)
    s.SetLayer(layer)
    s.SetWidth(mm(width))
    board.Add(s)


def zone(board, net, layer, priority):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    ls = pcbnew.LSET()
    ls.AddLayer(layer)
    z.SetLayerSet(ls)
    z.SetNet(net)
    z.SetAssignedPriority(priority)
    z.SetLocalClearance(mm(0.4))
    z.SetMinThickness(mm(0.3))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(mm(0.5))
    z.SetThermalReliefSpokeWidth(mm(0.8))
    ol = z.Outline()
    ol.NewOutline()
    for x, y in ((0.3, 0.3), (W - 0.3, 0.3), (W - 0.3, H - 0.3), (0.3, H - 0.3)):
        ol.Append(mm(OX + x), mm(OY + y))
    board.Add(z)
    return z


def build():
    comps, nets = read_netlist()
    board = pcbnew.BOARD()
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    ns = ds.m_NetSettings
    default = ns.GetDefaultNetclass()
    default.SetTrackWidth(mm(0.4))
    default.SetClearance(mm(0.25))
    default.SetViaDiameter(mm(0.8))
    default.SetViaDrill(mm(0.4))
    power = pcbnew.NETCLASS("Power")
    power.SetTrackWidth(mm(1.5))
    power.SetClearance(mm(0.4))
    power.SetViaDiameter(mm(1.2))
    power.SetViaDrill(mm(0.6))
    ns.SetNetclass("Power", power)
    for n in POWER_NETS:
        ns.SetNetclassPatternAssignment(n, "Power")

    netitems = {}
    for name in nets:
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        netitems[name] = ni
    padnet = {(r, p): n for n, nodes in nets.items() for r, p in nodes}

    for ref, c in comps.items():
        lib, name = c["fp"].split(":", 1)
        fp = pcbnew.FootprintLoad(os.path.join(FPDIR, lib + ".pretty"), name)
        fp.SetReference(ref)
        fp.SetValue(c["value"])
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetPath(pcbnew.KIID_PATH("/" + c["uuid"]))
        x, y, rot = PLACE[ref]
        fp.SetPosition(pt(x, y))
        fp.SetOrientationDegrees(rot)
        if ref.startswith("H"):
            fp.SetExcludedFromBOM(False)                # match the schematic symbol
        rt = fp.Reference()
        rt.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
        rt.SetTextThickness(mm(0.12))
        if ref in REF_AT:
            rt.SetLayer(pcbnew.F_SilkS)
            rt.SetPosition(pt(*REF_AT[ref]))
            rt.SetTextAngleDegrees(0)
        else:
            rt.SetLayer(pcbnew.F_Fab)                    # crowded: keep the designator on the fab drawing only
        fp.Value().SetLayer(pcbnew.F_Fab)
        board.Add(fp)
        for pad in fp.Pads():
            n = padnet.get((ref, pad.GetNumber()))
            if n:
                pad.SetNet(netitems[n])

    corners = [(0, 0), (W, 0), (W, H), (0, H)]
    for i in range(4):
        segment(board, pt(*corners[i]), pt(*corners[(i + 1) % 4]))
    for txt, x, y in LABELS:
        lt = pcbnew.PCB_TEXT(board)
        lt.SetText(txt)
        lt.SetPosition(pt(x, y))
        lt.SetLayer(pcbnew.F_SilkS)
        lt.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
        lt.SetTextThickness(mm(0.12))
        board.Add(lt)
    for txt, x, y in BACK:
        lt = pcbnew.PCB_TEXT(board)
        lt.SetText(txt)
        lt.SetPosition(pt(x, y))
        lt.SetLayer(pcbnew.B_SilkS)
        lt.SetMirrored(True)
        lt.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
        lt.SetTextThickness(mm(0.12))
        board.Add(lt)
    t = pcbnew.PCB_TEXT(board)
    t.SetText("FEF-AI 4SD  PSB v1")
    t.SetPosition(pt(29.5, 30.0))
    t.SetLayer(pcbnew.B_SilkS)
    t.SetMirrored(True)
    t.SetTextSize(pcbnew.VECTOR2I(mm(1.5), mm(1.5)))
    board.Add(t)
    return board, netitems


def autoroute(board, path):
    dsn, ses = path.replace(".kicad_pcb", ".dsn"), path.replace(".kicad_pcb", ".ses")
    if not pcbnew.ExportSpecctraDSN(board, dsn):
        raise RuntimeError("DSN export failed")
    subprocess.run(["java", "-jar", JAR, "-de", dsn, "-do", ses, "-mp", "40", "--gui.enabled=false"],
                   check=True, timeout=900)
    if not pcbnew.ImportSpecctraSES(board, ses):
        raise RuntimeError("SES import failed")


if __name__ == "__main__":
    out = os.path.join(ROBOT, "robot.kicad_pcb")
    board, nets = build()
    board.BuildConnectivity()
    pcbnew.SaveBoard(out, board)
    if "--place-only" in sys.argv:
        print("placed", len(board.GetFootprints()), "footprints ->", out)
        sys.exit(0)
    autoroute(board, out)
    zone(board, nets["/GND"], pcbnew.B_Cu, 0)
    zone(board, nets["/+20V"], pcbnew.F_Cu, 1)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(out, board)
    print("routed + zones ->", out, "tracks:", len(board.GetTracks()))
