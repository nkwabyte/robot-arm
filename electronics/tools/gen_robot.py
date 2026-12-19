"""Generate electronics/robot/robot.kicad_sch: the whole FEF-AI 4SD robot, from docs/HARDWARE_BUILD.md §10.

Parts marked on_board=True (with footprints) form the power & sensor board (PSB); everything else is an off-board
module, connector or wire end, kept in the schematic so every connection of the robot is checked by ERC.
Run:  python3 electronics/tools/gen_robot.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from kisch import Schematic  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), "..", "robot")

TB2 = "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal"
TB3 = "TerminalBlock_Phoenix:TerminalBlock_Phoenix_PT-1,5-3-3.5-H_1x03_P3.50mm_Horizontal"   # sensors: mA only
FP = {
    "fuse": "Fuse:Fuseholder_Cylinder-5x20mm_Schurter_0031_8201_Horizontal_Open",
    "cp8": "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm",
    "c": "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm",
    "d": "Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal",
    "r": "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal",
    "led": "LED_THT:LED_D5.0mm",
    "hdr8": "Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical",
    "mh": "MountingHole:MountingHole_3.2mm_M3",
}

# sensor channel: (board terminal, diode, sensor ref, net to UNO, UNO pin, description)
SENSORS = [
    ("J6", "D1", "P1", "EDGE_FL", "D2", "front-left edge"),
    ("J7", "D2", "P2", "EDGE_FR", "D9", "front-right edge"),
    ("J8", "D3", "P3", "EDGE_RL", "D10", "rear-left edge"),
    ("J9", "D4", "P4", "EDGE_RR", "A3", "rear-right edge"),
    ("J10", "D5", "P5", "COL_CONTACT", "SDA/A4", "front column contact"),
]


def build():
    s = Schematic("robot", "FEF-AI 4SD robot - complete wiring (power & sensor board + modules)", paper="A1")
    T = s.text

    # ------------------------------------------------------------------ power path
    T("1. POWER: Nobis 90 W bank --USB-C 5 A e-marked--> PD trigger (20 V) --> PSB", 20, 25, 3, True)
    s.place("Connector_Generic:Conn_01x02", "U1", "PD trigger 20 V out (off-board)", 40, 45,
            {"1": "VIN_RAW", "2": "GND"})
    T("--- POWER & SENSOR BOARD (PSB): parts below this line with a footprint are on the board ---", 20, 62, 2.5, True)
    s.place("Connector:Screw_Terminal_01x02", "J1", "20V IN", 40, 75, {"1": "VIN_RAW", "2": "GND"}, TB2, True)
    s.place("Device:Fuse", "F1", "5 A slow-blow 5x20", 80, 75, {"1": "VIN_RAW", "2": "VFUSED"}, FP["fuse"], True)
    s.place("Connector:Screw_Terminal_01x02", "J2", "POWER SWITCH", 120, 75, {"1": "VFUSED", "2": "+20V"}, TB2, True)
    s.place("Switch:SW_SPST", "SW1", "Rocker >= 5 A DC (panel, off-board)", 160, 75, {"A": "VFUSED", "B": "+20V"})
    # 2 x 220 uF (8 x 11.5 mm) instead of one 470 uF 10 x 16: the board sits 16 mm in front of the rear edge
    s.place("Device:C_Polarized", "C1", "220uF 35V", 190, 75, {"1": "+20V", "2": "GND"}, FP["cp8"], True)
    s.place("Device:C_Polarized", "C4", "220uF 35V", 210, 75, {"1": "+20V", "2": "GND"}, FP["cp8"], True)
    s.place("Device:R", "R3", "10k", 230, 75, {"1": "+20V", "2": "LED_PWR_A"}, FP["r"], True)
    s.place("Device:LED", "D6", "green, power on", 260, 75, {"A": "LED_PWR_A", "K": "GND"}, FP["led"], True)
    s.place("power:PWR_FLAG", "#FLG01", "PWR_FLAG", 290, 70, {"1": "VIN_RAW"})
    s.place("power:PWR_FLAG", "#FLG02", "PWR_FLAG", 310, 70, {"1": "GND"})
    s.place("power:PWR_FLAG", "#FLG03", "PWR_FLAG", 330, 70, {"1": "+20V"})

    # buck outputs
    for i, (j, ref, val, out) in enumerate([("J3", "U2", "Buck1 5.1 V / 5 A (Pi 5)", "+5V1_PI"),
                                           ("J4", "U3", "Buck2 6.0 V / >= 8 A (servos)", "+6V_SERVO"),
                                           ("J5", "U4", "Buck3 7.4 V / >= 5 A (motors)", "+7V4_MOT")]):
        y = 105 + i * 22
        s.place("Connector:Screw_Terminal_01x02", j, f"to {val.split(' (')[0]}", 40, y, {"1": "+20V", "2": "GND"},
                TB2, True)
        s.place("Connector_Generic:Conn_01x04", ref, val + " IN+ IN- OUT+ OUT- (off-board)", 110, y,
                {"1": "+20V", "2": "GND", "3": out, "4": "GND"})

    # supply sense
    s.place("Device:R", "R1", "47k 1%", 200, 110, {"1": "+20V", "2": "VSENSE"}, FP["r"], True)
    s.place("Device:R", "R2", "10k 1%", 230, 110, {"1": "VSENSE", "2": "GND"}, FP["r"], True)
    s.place("Device:C", "C2", "100nF", 260, 110, {"1": "VSENSE", "2": "GND"}, FP["c"], True)
    T("Supply sense: 20 V x 10k/57k = 3.5 V at A2 (config divider_ratio 5.7)", 190, 128, 1.6)

    # sensors
    T("5 x inductive NPN NO sensors: brown +20V, blue GND, black -> diode cathode; anode -> UNO pin (INPUT_PULLUP)",
      20, 180, 2.0, True)
    for i, (j, d, p, net, pin, desc) in enumerate(SENSORS):
        y = 195 + i * 20
        k = f"{p}_BLK"
        s.place("Connector:Screw_Terminal_01x03", j, f"SENSOR {p}", 40, y, {"1": "+20V", "2": "GND", "3": k}, TB3, True)
        s.place("Diode:1N5817", d, "1N5817", 80, y, {"K": k, "A": net}, FP["d"], True)
        s.place("Connector_Generic:Conn_01x03", p, f"{p} {desc} BRN BLU BLK (off-board)", 130, y,
                {"1": "+20V", "2": "GND", "3": k})

    s.place("Connector_Generic:Conn_01x08", "J11", "TO UNO", 200, 215,
            {"1": "EDGE_FL", "2": "EDGE_FR", "3": "EDGE_RL", "4": "EDGE_RR", "5": "COL_CONTACT", "6": "VSENSE",
             "7": "GND", "8": "GND"}, FP["hdr8"], True)
    T("J11: 1 D2  2 D9  3 D10  4 A3  5 A4  6 A2  7-8 GND", 185, 240, 1.6)
    for i in range(2):
        s.place("Mechanical:MountingHole", f"H{i + 1}", "M3", 250 + i * 15, 200, {}, FP["mh"], True)

    # ------------------------------------------------------------------ controllers
    T("2. ARDUINO UNO + HW-130 motor shield (stacked) - USB-B to Pi USB2-B (/dev/ttyACM0)", 380, 25, 3, True)
    s.place("MCU_Module:Arduino_UNO_R3", "A1", "Arduino UNO R3", 440, 90, {
        "A0": "US_TRIG", "A1": "US_ECHO", "A2": "VSENSE", "A3": "EDGE_RR", "SDA/A4": "COL_CONTACT",
        "D2": "EDGE_FL", "D9": "EDGE_FR", "D10": "EDGE_RL",
        "D3": "SH_D3", "D4": "SH_D4", "D5": "SH_D5", "D6": "SH_D6", "D7": "SH_D7", "D8": "SH_D8",
        "D11": "SH_D11", "D12": "SH_D12", "+5V": "+5V_UNO", "GND": "GND"})
    s.place("Connector_Generic:Conn_01x10", "U5", "HW-130 logic side (stacked on UNO)", 530, 70, {
        "1": "SH_D3", "2": "SH_D4", "3": "SH_D5", "4": "SH_D6", "5": "SH_D7", "6": "SH_D8", "7": "SH_D11",
        "8": "SH_D12", "9": "+5V_UNO", "10": "GND"})
    s.place("Connector_Generic:Conn_01x10", "U6", "HW-130 terminals M1-M4, EXT_PWR (PWR jumper removed)", 530, 130, {
        "1": "M1_A", "2": "M1_B", "3": "M2_A", "4": "M2_B", "5": "M3_A", "6": "M3_B", "7": "M4_A", "8": "M4_B",
        "9": "+7V4_MOT", "10": "GND"})
    for i, (m, desc) in enumerate([("M1", "front-left"), ("M2", "rear-left"), ("M3", "rear-right"),
                                   ("M4", "front-right")]):
        s.place("Motor:Motor_DC", m, f"TT motor {desc}", 590 + i * 30, 130, {"+": f"{m}_A", "-": f"{m}_B"})
    s.place("Connector_Generic:Conn_01x04", "U7", "HC-SR04 VCC TRIG ECHO GND", 530, 185,
            {"1": "+5V_UNO", "2": "US_TRIG", "3": "US_ECHO", "4": "GND"})

    T("3. RASPBERRY PI 5 - power from Buck1 USB-C; USB: front cam USB3-A top, wrist cam USB2-A top, "
      "webcam USB3-A bottom, UNO USB2-A bottom", 380, 250, 2.4, True)
    pi_nets = {"3V3": "+3V3_PI", "SDA/GPIO2": "I2C_SDA", "SCL/GPIO3": "I2C_SCL", "GND": "GND",
               "~{CE1}/GPIO7": "LED_R_IN", "~{CE0}/GPIO8": "LED_G_IN", "GPIO25": "LED_B_IN"}
    s.place("Connector:Raspberry_Pi_2_3", "U8", "Raspberry Pi 5 (40-pin header)", 450, 330, pi_nets)
    s.place("Connector_Generic:Conn_01x02", "U9", "Pi 5 USB-C power in (off-board)", 400, 410,
            {"1": "+5V1_PI", "2": "GND"})
    s.place("power:PWR_FLAG", "#FLG04", "PWR_FLAG", 380, 280, {"1": "+3V3_PI"})
    for i, (r, n, led) in enumerate([("R4", "LED_R_IN", "LED_R"), ("R5", "LED_G_IN", "LED_G"),
                                     ("R6", "LED_B_IN", "LED_B")]):
        s.place("Device:R", r, "330", 540, 300 + i * 15, {"1": n, "2": led})
    s.place("Device:LED_RGBK", "D7", "RGB LED common cathode (status)", 580, 315,
            {"RA": "LED_R", "GA": "LED_G", "BA": "LED_B", "K": "GND"})

    # ------------------------------------------------------------------ servos
    T("4. ARM SERVOS: PCA9685 (I2C bus 1) + Buck2 6 V", 380, 440, 3, True)
    s.place("Connector_Generic:Conn_01x06", "U10", "PCA9685 logic header GND OE SCL SDA VCC V+", 420, 480,
            {"1": "GND", "3": "I2C_SCL", "4": "I2C_SDA", "5": "+3V3_PI", "6": "+6V_SERVO"})
    s.place("Connector_Generic:Conn_01x02", "U11", "PCA9685 V+ terminal", 420, 520, {"1": "+6V_SERVO", "2": "GND"})
    s.place("Device:C_Polarized", "C3", "2200uF 16V at V+ terminal (off-board)", 470, 520,
            {"1": "+6V_SERVO", "2": "GND"})
    s.place("Connector_Generic:Conn_01x04", "U12", "PCA9685 CH0-CH3 signal", 510, 480,
            {"1": "SERVO0", "2": "SERVO1", "3": "SERVO2", "4": "SERVO3"})
    for i, (m, desc) in enumerate([("M5", "base (CH0)"), ("M6", "shoulder (CH1)"), ("M7", "elbow (CH2)"),
                                   ("M8", "gripper (CH3)")]):
        s.place("Motor:Motor_Servo", m, f"MG996R {desc}", 570 + i * 40, 490,
                {"PWM": f"SERVO{i}", "+": "+6V_SERVO", "-": "GND"})
    return s


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    sch = build()
    sch.write(os.path.join(OUT, "robot.kicad_sch"))
    with open(os.path.join(OUT, "robot.kicad_pro"), "w") as f:
        f.write('{"meta": {"filename": "robot.kicad_pro", "version": 1}}\n')
    print("parts:", len(sch.parts), "on board:", sum(1 for p in sch.parts if p[4]), "nets:", len(sch.netpins))
