# FEF-AI 4SD Robot — Hardware Build Decisions & Specifications

> **Purpose:** Single reference for the physical rebuild of the robot: which parts are used, how they are
> powered, how big the robot may be, and every decision taken along the way. Update this file whenever a
> decision changes, and add a dated entry to the decision log at the bottom.
>
> **Related:** [`ARCHITECTURE.md`](ARCHITECTURE.md) (software & current system) · [`DOCUMENTATION.md`](DOCUMENTATION.md) (runbooks) · [`arduino/info.md`](../arduino/info.md) (UNO firmware & pins)
>
> **Build workflow:** one step at a time, each step agreed before work starts:
> 1. ✅ Component selection & power architecture (this document)
> 2. ✅ Full wiring diagram with final pin assignments — approved 2026-12-19 (§10, [`diagrams/wiring_diagram.svg`](diagrams/wiring_diagram.svg))
> 3. 🔍 Firmware / config changes for the new sensors and power supply — done, awaiting review (§11)
> 4. 🔧 Fusion 360 models (chassis, mounts, gripper), one part at a time — layout v1 + printable lower deck done (§14)
> 5. ⏳ Assembly, calibration, first test on the workbench

---

## 1. Operating Environment

| Item | Value | Source |
|---|---|---|
| Work surface | Metal plate with engraved 10 cm grid, **15 × 7 cells ≈ 150 × 70 cm** (sticker map ≈ 161 × 79 cm incl. margins) | `data/workbench_map.json` (`grid_pitch_cm: 10`, 15 cols × 7 rows) |
| Central column | Steel cylinder, **radius ≈ 22 cm**, standing at the top-centre edge of the grid | `workbench_map.json` → `cylinder.radius_cm = 22.09` |
| Target spots | 123 numbered spots: pink 1–11 (inner arc, against the column), blue 21–31 (outer arc), red 105/109/206/208, green/grey grid 100–714 | `workbench_map.json` |
| Spot spacing | Inner arc neighbours **≈ 5.7 cm** apart (e.g. spot 1 ↔ 2); pink/blue/red neighbours on the same ray only **≈ 3 cm** apart | computed from `x_cm / y_cm` |
| Vials | Glass, **≈ 6 cm tall, ≈ 2 cm diameter**, ~30–50 g | `config.json` → `vision.bottle_height_cm`, photos |
| Room | Irradiator room (radiation hazard signage, shielded source container below the plate, overhead hoist) | site photos |

> **Radiation note (assumption to confirm with the lab's radiation-safety officer):** the robot only operates
> while the source is lowered into its shielded container. CMOS camera sensors and electronics pick up
> speckle noise and degrade with dose near an exposed source.

---

## 2. Robot Size Envelope (drives the Fusion 360 design)

| Constraint | Target | Reason |
|---|---|---|
| Footprint | **≤ 20 × 16 cm** (turning circle ≤ 26 cm) | Manoeuvre between 10 cm grid rows and stay clear of the plate edges |
| Arm reach | **≥ 15 cm ahead of the front bumper at table height** | Lean over the outer ring (21–31) to reach the inner ring (1–11) against the column |
| Grasp direction | **Top-down** (vertical approach) | Neighbouring vials are only 3–6 cm away; a sideways approach would knock them |
| Gripper opening | **≤ 4 cm** jaw opening, slim fingers (≤ 1 cm) | Fits between neighbouring vials |
| Lift capacity | Vial + gripper at full reach | MG996R arm: ≈ 4–5 kg·cm needed at the shoulder vs ≈ 10 kg·cm available ✅ |
| Drive | 4WD skid-steer, **no ball caster** | Decision D1 / D5 |

---

## 3. Component Allocation (decisions applied)

| Component (qty available) | Role in the robot | Notes |
|---|---|---|
| **Raspberry Pi 5** | Main computer: vision, mission, SafetyGuard, web dashboard | Unchanged; all software targets it |
| **Arduino UNO + HW-130 (L293D) shield** (1) | Drive motors, HC-SR04, supply-voltage sense, **+ 5 proximity sensors (new)** | Firmware `robot 2.0` stays; needs additions for the proximity inputs (step 3) |
| **PCA9685 16-ch servo driver** | Arm servos over Pi I²C (`bus 1`, `0x40`) | Unchanged |
| **4-DOF MG996R metal arm** (1) | Base, shoulder, elbow, gripper | Gripper to be redesigned/adapted for top-down ≤ 4 cm opening (Fusion step) |
| **4 drive motors: 4 × TT gear motors** (2 owned + 2 to buy; the 2 × 25GA-370 become spares, D19) | **All four used — 4WD skid-steer** (D1) | One motor per L293D channel (M1–M4). Identical motors, so `motors.trim` only corrects small unit-to-unit differences |
| **4 wheels** | On the four motors | |
| **HC-SR04 ultrasonic** (1) | Front distance to the column / obstacles | Unchanged (A0/A1) |
| **5 × inductive proximity sensors** — M12, **NPN, NO, 4 mm**, 6–36 V (likely LJ12A3-4-Z/BX) | **4 × corner edge (cliff) sensors pointing down** + **1 × front column-contact sensor** | They sense metal: over the plate = metal present; past the edge = no metal → stop. See §5 |
| **3 × ESP32-S3-CAM**: 2 × GOOUUU ESP32-S3-CAM V1.5 (N16R8, **OV5640**, CH340 + native USB-C, external 2.4 GHz antenna) and 1 × Heemol ESP32-S3-CAM (ESP32-CAM size, listed with **OV3660**, SD slot) | **Front camera = GOOUUU, wrist camera = Heemol** (D3, D49), each a USB **UVC webcam** via native USB. The second GOOUUU board is the spare | The Heemol board does work as a USB webcam (tested 2026-12-22, §12) |
| **USB webcam** | **Backup / auxiliary view only** (D3) | Can replace the front ESP32 camera if it fails; an extra "aux" dashboard view needs a small code change |
| **3 × ESP32-S3 devkits** — Binghe ESP32-S3-DevKitC-1, WROOM-1-N16R8 (16 MB flash, 8 MB PSRAM), no camera (Amazon ASIN B0D6B2CYNW) | Spare. Optional: wireless emergency-stop handset for use from outside the room (open item O4) | |
| **Nobis N2961 90 W power bank** (20 000 mAh / 74 Wh; 2 × USB-C, 2 × USB-A) | **Sole power source for everything** (D2) | See §4.3 for its rated outputs |
| Switch, capacitors, diodes | Already in stock | |
| **USB-C PD trigger board (20 V)** | **To source** | Needed to draw 20 V from the power bank (open item O1) |

---

## 4. Power Architecture — 90 W Power Bank for Everything

```text
 Nobis N2961 90 W power bank (USB-C C1 or C2, used ALONE: 20 V / 4.5 A)
        │  USB-C cable
        ▼
 USB-C PD trigger board  ── set to 20 V ──►  20 V bus
        │
     [5 A slow-blow fuse] ─► [main switch, front panel (D29)] ─► 20 V distribution (+ 470 µF bulk capacitor)
        │
        ├──► Buck 1: 5.1 V / 5 A   ──► Raspberry Pi 5 USB-C power-in; Pi USB then feeds the UNO + ESP32-S3-CAMs
        ├──► Buck 2: 6.0 V / ≥ 8 A ──► PCA9685 V+ (servo rail)  + 2200 µF capacitor at the PCA9685
        ├──► Buck 3: 7.4 V / ≥ 5 A ──► HW-130 shield EXT_PWR (4 drive motors), PWR jumper REMOVED
        ├──► 20 V direct            ──► 5 × proximity sensors (brown = +V, blue = 0 V)
        └──► Divider 47 kΩ / 10 kΩ  ──► UNO A2 (supply-voltage monitor, ≈ 3.5 V at 20 V)

 UNO logic: powered over USB from the Pi.   ALL grounds common (bank −, bucks, Pi, UNO, PCA9685, sensors).
```

### 4.1 Power budget

| Load | Typical | Peak | Notes |
|---|---:|---:|---|
| Raspberry Pi 5 (vision load) | 8 W | 12 W | |
| 2 × ESP32-S3-CAM (UVC, via Pi USB) | 2 W | 3 W | Counted inside the 5 V rail |
| 4 × MG996R servos | 6 W | 25 W | Peak when 2–3 servos move together under load (stall ≈ 2.5 A each) |
| 4 × drive motors | 6 W | 20 W | L293D limits each channel to 0.6 A continuous / 1.2 A peak |
| 5 × proximity sensors | 1 W | 1 W | ≈ 10 mA each at 20 V |
| UNO + PCA9685 logic | 0.5 W | 0.5 W | |
| Buck converter losses (~88 %) | 3 W | 8 W | |
| **Total** | **≈ 27 W** | **≈ 70 W** | Within the bank's **90 W** (confirm per-port limit, O2) |

### 4.2 Power bank specification (Nobis N2961, from the box label)

| Item | Rating |
|---|---|
| Capacity | 20 000 mAh cells, **74 Wh** (3S, 11.1 V, 6 670 mAh) |
| USB-C C1 / C2 output | 5 V 3 A · 9 V 3 A · 12 V 3 A · 15 V 3 A · **20 V 4.5 A (90 W)** |
| USB-C PPS | 3.3–18 V, 5 A |
| USB-C C1 / C2 input | up to 20 V 3.25 A (65 W) |
| USB-A A1 / A2 output | 5 V 3 A · 9 V 3 A · 10 V 2.25 A · 12 V 2 A |
| Conversion efficiency | ≥ 65 % (label minimum) |
| Size / weight | 137 × 70 × 28.6 mm / ≈ 400 g |

**What this means for the design**
- **20 V / 4.5 A = 90 W on one USB-C port** covers the ≈ 70 W peak budget (§4.1). No wiring change needed.
- **4.5 A needs a 5 A e-marked USB-C cable.** With a 3 A cable the bank only offers 20 V / 3 A = 60 W, below the 70 W peak.
- **15 V is not an option**: 15 V / 3 A = 45 W is too little. PPS (up to 18 V / 5 A) would work but needs a PPS-capable trigger, which is rare; a fixed 20 V trigger is the simple choice.
- **Runtime estimate** (74 Wh): typical 27 W load → **≈ 1.8 h** at the label's 65 % efficiency, **≈ 2.3 h** at a more usual 85 %. Busy 40 W average → ≈ 1.2–1.6 h. Plan sessions of **≤ 1.5 h** and recharge between them.
- **Weight:** ≈ 400 g at the chassis base. Mount it low and central (it is the heaviest single part; good for stability under the arm). Its 137 × 70 mm footprint is a fixed input to the Fusion chassis design.

### 4.3 Power rules
- **Pi 5 power:** Buck 1 feeds the Pi's **USB-C power-in port** (buck with USB-C output, or a USB-C pigtail), which keeps the Pi's own input protection and power button. A plain 5 V buck cannot negotiate PD, so add `usb_max_current_enable=1` to `/boot/firmware/config.txt` to let the Pi supply full current to the USB cameras. Buck 1 must hold 5.1 V under load (the Pi warns below 4.8 V).
- **Servo rail separate from the Pi rail**, so servo current spikes cannot brown out the Pi.
- **HW-130 `PWR` jumper removed**: the UNO runs from Pi USB, motors from Buck 3.
- **⚠️ Do NOT connect the old 20 kΩ / 10 kΩ battery divider to the 20 V bus.** It would put ≈ 6.7 V on A2 and damage the UNO. Use **47 kΩ / 10 kΩ** (ratio 5.7, ≈ 3.5 V at 20 V).
- **Supply monitoring changes meaning:** a PD power bank holds a regulated 20 V until it shuts off, so the voltage gives **no state-of-charge**. A2 becomes a **"20 V bus present / sagging" monitor** (config + firmware update in step 3). Check the bank's charge on its own indicator before each session.
- **Never back-power the Pi** from both GPIO 5 V and its USB-C port at the same time.
- **Use one USB-C port of the bank only, with nothing else plugged in.** Plugging a second device in makes the bank renegotiate all ports, which can cut the 20 V for a moment (a Pi reboot mid-move) and lowers the per-port limit.
- **Don't charge the bank while the robot runs from it.** Pass-through behaviour isn't specified on the label.
- **The bank cuts out without warning when empty** (no sag on the 20 V bus to detect). Shut the Pi down cleanly from the dashboard before the session limit (risk R6).

---

## 5. Proximity Sensors (NPN, NO, 4 mm)

| Property | Value |
|---|---|
| Type | Inductive, M12 thread, NPN, normally open, 4 mm sensing distance (steel) |
| Supply | 6–36 V DC → fed from the **20 V bus** |
| Wires | Brown = +V, Blue = 0 V, Black = output (sinks to 0 V when metal is detected) |
| Interface to UNO (each sensor) | **1N4148 diode**: anode → UNO pin, cathode → sensor black wire; UNO pin set to `INPUT_PULLUP`. When the sensor sinks, the pin is pulled LOW through the diode; when off, the diode blocks the sensor's 20 V side from the 5 V pin |
| Logic | **LOW = metal under / in front of the sensor**, **HIGH = no metal** |
| Fail-safe | A broken wire or unpowered sensor reads HIGH = "no metal" = **edge → stop** (safe direction) |
| Mounting height | Steel plate: 2–3 mm above the surface. Aluminium: sensing range drops to ≈ 30–50 % → **≈ 1–1.5 mm** (plate material = open item O3) |

| Sensor | Position | Purpose | UNO pin |
|---|---|---|---|
| P1 | Front-left corner, pointing down | Edge detection | D2 |
| P2 | Front-right corner, pointing down | Edge detection | D9 |
| P3 | Rear-left corner, pointing down | Edge detection (reversing) | D10 |
| P4 | Rear-right corner, pointing down | Edge detection (reversing) | A3 |
| P5 | Front centre, pointing forward | Column contact (hard stop next to the steel column) | A4 |

D9/D10 are free because the servos are on the PCA9685, not the shield's `SERVO1/2` headers. A5 and D13 stay spare.

---

## 6. Cameras

| Camera | Hardware | Connection | Config key |
|---|---|---|---|
| **Front (primary)** | GOOUUU ESP32-S3-CAM V1.5 (OV5640) | OTG USB-C → Pi USB, UVC webcam | `cameras.front` |
| **Wrist (primary)** | Heemol ESP32-S3-CAM (small, ESP32-CAM size; listed with OV3660, sensor not yet read from the log) (D49). Mounting to be redone for this board: the cradle in §14.0c is sized for the GOOUUU | Native USB → Pi USB, UVC webcam | `cameras.wrist` (`enabled: true` once fitted) |
| **Backup / aux** | USB webcam | Pi USB | Swap into `cameras.front` if needed; an extra live "aux" view needs a code change |
| Spare | Second GOOUUU ESP32-S3-CAM V1.5 (OV5640) (D49), not yet flashed | Same firmware, drop-in for the front camera | — |

Firmware for the cameras: ESP-IDF `usb_webcam` example (UVC over the native USB/OTG port, MJPEG). The board's **TTL** USB-C port (CH340 UART) is only for flashing and logs.

---

## 7. Decision Log

| ID | Date | Decision | Rationale / consequence |
|---|---|---|---|
| D1 | 2026-12-19 | **Use all four drive motors (4WD skid-steer)** | Recommended 2WD + caster not adopted. One motor per L293D channel; mixed motors balanced with `motors.trim` |
| D2 | 2026-12-19 | **90 W power bank powers the whole robot** (no separate 18650 motor pack) | Via 20 V PD trigger + three bucks (§4). Battery-% logic replaced by supply monitoring |
| D3 | 2026-12-19 | **ESP32-S3-CAMs are the primary front and wrist cameras**; USB webcam is backup / extra view | UVC over OTG keeps the Pi camera code unchanged |
| D4 | 2026-12-19 | **Proximity sensors are NPN, NO, 4 mm**; 4 × edge + 1 × column contact | Diode + `INPUT_PULLUP` interface, fail-safe to "edge" |
| D5 | 2026-12-19 | **No ball caster** | Consistent with D1 |
| D6 | 2026-12-19 | Switch, capacitors and diodes from existing stock; **USB-C PD trigger board to be sourced** | Blocks power-up until found (O1) |
| D7 | 2026-12-19 | **Pi 5 powered through its USB-C port** from Buck 1 (not the GPIO 5 V pins) | Keeps the Pi's input protection; `usb_max_current_enable=1` still required |
| D8 | 2026-12-19 | **Final pins:** P1 D2, P2 D9, P3 D10, P4 A3, P5 A4; A2 = supply sense; A5/D13 spare | D9/D10 are the shield's unused `SERVO_2/1` signal pins |
| D9 | 2026-12-19 | **Pi USB ports:** USB3-A front cam, USB2-A wrist cam, USB3-B webcam, USB2-B UNO | ESP32-S3 USB is full-speed, so USB2 is enough for the wrist cam |
| D10 | 2026-12-19 | **Motor positions:** M1 front-left, M2 rear-left, M3 rear-right, M4 front-right (all TT since D19) | Matches the existing `MAP L L R R` side assignment; polarity fixed by `tools/hardware/wiring_test.py` |
| D11 | 2026-12-19 | **Power bank confirmed: Nobis N2961**, USB-C 20 V / 4.5 A (90 W), 74 Wh. Design unchanged; one USB-C port used alone with a 5 A e-marked cable | Closes O2; adds rules in §4.3 and risks R6/R7 |
| D12 | 2026-12-19 | **Keep the Arduino UNO** (not an ESP32-S3) as the motor/sensor controller | HW-130 shield plugs in, firmware `robot 2.0` is tested, 5 V inputs suit the diode interface. Upgrade path: move to an ESP32-S3 together with a TB6612/DRV8833 driver if the L293D (R2) is replaced |
| D13 | 2026-12-19 | **UNO firmware 2.1** adds the `PRX` command and edge/contact stops; sensors are **off at UNO boot** and enabled by the Pi from `config.json → proximity` | Unwired pins read as "edge", so enabling them by default would block driving on the bench and in Wokwi. The Pi re-sends the mask after every UNO reboot |
| D14 | 2026-12-19 | **Edge rules:** front edge or column contact → no forward; rear edge → no reverse; any edge → no pivot turn. The mission **pauses** at an edge and waits for the operator | Autonomous recovery next to a drop isn't attempted. Column contact counts as an obstacle (the approach simply ends) |
| D15 | 2026-12-19 | **Supply monitoring:** `battery.mode = "supply"`, divider 5.7, warning + mission pause below **17.0 V** | A PD bank holds 20 V until it cuts out, so a sag below 17 V means overload or a nearly empty bank |
| D16 | 2026-12-19 | **Cameras named by Pi USB port** via udev (`/dev/cam-front`, `/dev/cam-wrist`, `/dev/cam-aux`) | All ESP32-S3-CAMs report the same USB identity, so the port is the only reliable way to tell them apart |
| D17 | 2026-12-19 | **Camera firmware:** ESP-IDF project `esp32/uvc_cam` (Espressif `usb_device_uvc` + `esp32-camera`), MJPEG 640×480; auto-detects the camera pin map at boot | One firmware for all three boards; the wrist board's pin map wasn't confirmed, so the firmware tries the known maps and logs which one answered |
| D18 | 2026-12-19 | *(Superseded by D49)* **Cameras: the 2 GOOUUU OV5640 boards are front + wrist; the Heemol OV3660 board is the spare.** The antennas are not fitted | The Heemol board's 16 pins (5V, GND, IO46, IO45, IO42, IO1, IO21, IO14 / 3V3, IO2, IO0, GND, 3V3, U0R, U0T, EN) don't include GPIO19/20 (native USB), so it can't be a USB webcam and its baseboard is serial-only. The webcam firmware doesn't use Wi-Fi, so the antennas aren't needed (fit one before ever enabling Wi-Fi) |
| D19 | 2026-12-19 | **Drive: 4 identical TT gear motors** (buy 2 more TT motors + matching wheels); the 25GA-370s become spares | Two coaxial 25GA-370s need ≈ 130 mm across a 100 mm deck (§14.1). Identical motors give a symmetric wheelbase, even turning, near-equal trims, and lower current for the L293D (R2) |
| D20 | 2026-12-19 | **Edge sensors P1–P4 moved outside the wheels** onto 4 bolt-on corner outriggers at (±91, ±95) (§14.0e); robot becomes 214 × 214 mm | Inboard sensors (±88, ±39) sat 41 mm inside the tyres, so a wheel could drop off a side or angled edge before any sensor saw it |
| D21 | 2026-12-19 | **PSB holder** moved forward to x 31.7–84.5 so it clears the bank strap (§15.4) | At the first position it sat on the strap and the arm's M4 nuts were over the J11 plug |
| D22 | 2026-12-19 | **PSB is demo-only; the prototype is built without it.** Holder moved to its own Fusion file "PSB holder (demo)" | The custom board is to show how much simpler the wiring would be, not part of this prototype |
| D23 | 2026-12-19 | **Arm modelled** from the IK link lengths (105 / 150 mm, shoulder 30 mm ahead of the base axis), kit parts assumed (§14.0f) | Completes the robot model; confirms the 15 cm reach, no clashes and no tipping with estimated masses |
| D24 | 2026-12-20 | **3D simulation in Webots** (R2027a, macOS arm64; installed 2026-12-20 from the GitHub release, sha256 verified; the app is only ad-hoc signed, so it got a one-app Gatekeeper exception by removing its quarantine flag), plugged in where the 2D `SimWorld` sits so the real vision, mission, IK and safety code drives it | Free, runs on the Mac, ready-made camera / distance / proximity sensors and wheeled-robot physics; MuJoCo (better grip physics, plainer) and Gazebo/Isaac (poor Mac support / needs NVIDIA) considered. Progress and files: [SIMULATION.md](SIMULATION.md). Workbench world, robot model and the `run.py --webots` hardware bridge done 2026-12-20. The sim front-camera mount (deck 2 front edge, 20° down) is an assumption until the camera is fitted |
| D25 | 2026-12-20 | **Arm IK and poses derived from the Fusion arm model** into `config.json` (base height 19.74 cm; shoulder servo 110° and elbow 90° = build pose; new `ik.place_z_cm` 5.5 for the raised plate); the earlier placeholder values are no longer used | The placeholders put `home` in front of the camera and `pick_reach` into the chassis. Checked in Webots: pick → carry → place onto the plate passes ([SIMULATION.md](SIMULATION.md)). The real arm must be assembled at the build pose with those servo angles, or re-calibrated with `tools/calibrate_arm.py` |
| D26 | 2026-12-20 | **Vial safety guards in the app:** a vial keep-out that shortens or refuses any drive coming within 3 cm of a vial seen by the front camera (`safety.vial_keepout`), and a wrist-camera grasp check that centres on the cap and squares up before the jaws close (`arm.grasp_check`, `required: true`) | The vials hold hazardous chemicals. In Webots the HC-SR04 missed vials 3 cm or more off the centre line and the robot drove into them, and the jaws tipped vials when off by more than about 6 mm. With the guards, no vial was touched in any test ([SIMULATION.md](SIMULATION.md)). The real robot now needs the wrist camera enabled to pick; corner ToF sensors are a possible second layer |
| D27 | 2026-12-20 | **Turn speed:** `drive.turn_speed` 140 → 172 (PWM), and force-dependent slip (0.02) on the wheels in Webots | With the model-derived `home` the sim robot turned at 65°/s, not the configured 85°/s. Cause: the near-square skid-steer chassis scrubs; only weight far forward (the old placeholder arm pose) let it reach 85–90°/s, and ODE made that an on/off switch. With wheel slip the rate follows the arm smoothly (78–98°/s across poses), and 172 gives 85°/s at `home`. Both values still need measuring on the real robot; the 0.08 N·m datasheet TT torque may be too weak to turn well ([SIMULATION.md](SIMULATION.md)) |
| D28 | 2026-12-20 | **Finish (v9):** stock TT wheel model, softened deck/bumper/outrigger edges, rounded arm links with horn caps, lab white + charcoal + teal colours; bumper kept plain (no lettering); edge sensors kept 2 mm above the desk | Looks only, no fit or clearance change (§14.0h). The edge sensors can't be raised: their range is 4 mm. The sim export now carries each part's placement (`tools/sim/fusion_export_robot.py` + `import_fusion_robot.py`) |
| D29 | 2026-12-20 | **Enclosure (v10):** two-piece shell (lid over the Pi and UNO, skirt between the decks), magnet fixing, lab white with teal grille and louvres; main switch moved to a 12 mm panel-mount switch in the skirt's front panel | Protects the boards from splashes and is wipe-clean; tool-free access. The PD block's switch sits behind the ultrasonic and the skirt would bury it, and a power-off near the vials must be reachable (§14.0i) |
| D30 | 2026-12-20 | **Turn speed:** `drive.turn_speed` 172 → 180 | The enclosure's 135 g, mostly behind the arm, slowed the sim turn at `home` to 80°/s; 180 gives 85°/s again. Still a placeholder for the real robot |
| D31 | 2026-12-20 | **Vial keep-out hardened after an AUTO run knocked vials over:** every AUTO pulse waits for fresh front-camera frames; each remembered vial carries a growing position uncertainty (bearing + distance) until seen again; turns get 4 cm pivot-drift clearance and 15 % overrun; new turn model `drive.turn_ramp_ms` 80; scans and relocation respect the keep-out and pause when boxed in | No gyro: short turn pulses turned 20–30° for a commanded 30°, so after one scan the map was rotated 57° and the guard checked against vials in the wrong places. Four full AUTO runs and all Webots checks since: no vial touched ([SIMULATION.md](SIMULATION.md)). A gyro (MPU-6050 / BNO055) would remove most of the drift: open question |
| D32 | 2026-12-20 | **Vial numbers read only when trustworthy:** the label is read from two crops (white patch and located digits) that must agree; no vote below `vision.min_digit_px` or on a box holding two vials (`vision.max_box_height_ratio` 1.55); a track that jumps to another vial loses its number; look-back turns allow for turns already made; Webots turns the vial embedder off | AUTO runs locked onto misread numbers (vial 8 read as "3" and so on) and then "lost" them. Real photos: wrong reads unchanged (1 of 37), correct single-frame reads 36 → 32; Webots: 20 wrong → 0. See SIMULATION.md. Open: check on the real camera, measure `max_box_height_ratio` |
| D33 | 2026-12-20 | **Reachable vials first:** the mission only targets a vial when the keep-out map shows a straight approach clear of every other vial (`VialKeepOut.reach_blocker`); blocked vials are deferred and re-checked after each pick; keep-out-refused turns and detours are not retried every tick | The robot targeted a back-row vial, the keep-out refused the path through the 22 cm front-row gap, and the A* detour retried the refused turn every ~70 ms for 60 s. Webots: front-row bottle 2 chosen, 16 refusals in the run instead of hundreds, no vial moved. Open: the final approach stops ~4.6 cm short (target out of camera view, keep-out uncertainty, map-freshness gate) |
| D34 | 2026-12-20 | **Final approach on the mapped vial position, front camera in every mission state:** below the camera view the last ≤15 cm are driven by odometry on the floor position the camera measured (lined up within 2 cm, keep-out still checks every pulse, grasp check before closing); the wrist camera is read only by the grasp check | The vial leaves the frame ~5 cm before the grasp point and the HC-SR04 does not echo off a 2.8 cm cylinder 0.9 cm off its axis; the state-gated wrist camera starved the vial map, so ALIGN and the grasp square-up were refused. Webots: first autonomous pick (bottle 2 centred to 0 mm and lifted), no other vial moved. Open: TRANSPORT boxed in by the growing uncertainty of vials out of view |
| D35 | 2026-12-20 | **Keep-out turn uncertainty re-measured (10 %/deg, ≥10°, turning adds ≤8 cm), 25 cm retreat after a pick, desk set-down at the pick spot** | Transport was boxed in: the D31 model (25 %/deg, 0.1 cm/deg to 40 cm) predates the turn-model fix; measured now ≤3 %/deg and <7 cm. The "set it down" fallback used the raised-plate poses and dropped the vial 1.8 cm in Webots; it now places at desk height, or pauses holding the vial if a mapped vial may be near. Webots: pick, carry, set-down, no safety events. Open: slot not found in Webots; ~20° heading error after a failed slot search (gyro); real-robot turn errors to measure |
| D36 | 2026-12-20 | **Task confirmed by the user; slot reach checked** | User: the robot can drive round the vial grid; the vials start anywhere on the table but away from its edges, usually at the centre; each vial goes onto the labelled spot on the raised plate (≈5 cm high) that matches its label, any of the 123 spots, and a vial whose label is pink 1–11 is a hotspot vial. Column, radiator base size and height stay placeholders for now. Check against the model: the arm reaches 26.1 cm ahead of its base axis at plate height (≈21.6 cm past the bumper, fully stretched); the plate's sides leave 9.5 cm of desk and its back edge is the column, so only the front edge is open. Reachable: the front row 700–714 only (11 cm in; row 6xx is 21.3 cm in, at the limit). Pink hotspots are 60–75 cm from every open edge. How the robot reaches spots deeper than ≈20 cm is still open. |
| D37 | 2026-12-20 | **Long arm: L1 400 + L2 450 mm, 2 mm carbon-fibre side plates, 35 kg·cm shoulder and 25 kg·cm elbow servos, MG90S gripper, 1.13 kg steel counterweight; arm folds straight up to drive** | User asked for an arm that reaches the whole raised plate without tipping the robot. The deepest spot needs 787 mm from the shoulder (bumper 20 mm off the plate edge, spot 745 mm in). Estimated arm 312 g; static torque at full level stretch with a 50 g vial: shoulder 15.7, elbow 5.4 kg·cm. Tipping about the front wheel line (x 66): the arm gives up to 16.6 kg·cm, the body alone resists 8.4; two steel blocks behind and under the rear of deck 1 (x −99…−77, 67.6 + 76.0 cm³ = 1.13 kg) bring that to 25.8 kg·cm, 1.55× the worst case. Fusion "robot" (not saved): no interference with the arm folded up, at the desk pick (196, 37), front-row place, deepest place and carry over the plate. Folded up, the robot is ≈1.05 m tall; the long reach is used only straight ahead with the robot stopped at the plate edge. Robot mass ≈2.9 kg: check that the TT motors still drive and turn it. A 1° shoulder error moves the tip ≈14 mm at full reach. Servo bodies and the gripper are still MG996R-size placeholders; `config.json` IK, poses and the Webots robot are not updated yet. **Found while updating the IK (same day):** with no wrist joint the gripper follows the forearm, so a vial is only upright where the forearm hangs straight down (≈24 cm ahead of the base axis at plate height). Placing deeper tilts the vial (61° at the deepest spot); a wrist pitch servo is needed (open, asked the user). |
| D38 | 2026-12-20 | **Wrist pitch servo (MG90S, PCA9685 channel 4); gripper hangs 90 mm below the wrist pivot and is held vertical in every IK pose; counterweight 1.23 kg; long-arm IK and poses in `config.json`; straight-line arm paths at a 25 cm travel height** | Without a wrist a vial tilted up to 61° when placed deep on the plate. Fusion "robot": new Arm 4 (wrist bracket + gripper), wrist servo on the forearm end, revolute joint "Wrist (pitch)"; no interference in the folded pose, every named pose, the grasp-check look pose, the desk pick at 13.4/35 cm, the front-row, row-300s and deepest places, and the carry over the plate. The wrist adds ≈1.1 kg·cm of forward pull; a third steel strip (12.9 cm³) keeps the tipping margin at ≈1.5×. `arm.ik`: `upper_arm_cm` 40, `forearm_cm` 45, `gripper_cm` 9, new servo maps (shoulder 160/−1, elbow 180/−1, wrist 45/+1; ASSUMED until the servos are calibrated), limits 5–175°; poses recomputed by IK at the old pick/place spots, `home`/`carry` hold the fingertips 23.8 cm ahead of the base axis at 25 cm (elbow above the robot, the vial out of the front camera's view); `grasp_check.camera_fwd_cm` 7.4 → 37.4. Near the robot the long arm is almost folded, so a joint-space 6 cm descent swings the shoulder 35° (fingertip drift ≤0.4 cm); pick and place now move the fingertips in 0.5 cm straight steps at 10 cm/s: up to `travel_z_cm` 25, across, straight down. Webots robot not updated yet (still the short arm). |
| D39 | 2026-12-20 | **Telescoping forearm: Actuonix L16-140-35-6-R linear servo (PCA9685 channel 5, 1.0 ms = retracted, 2.0 ms = extended) slides an inner stage 140 mm, so the elbow → wrist length is 310–450 mm; the IK picks the length per move; gripper 121 mm below the wrist pivot (52 mm jaws); counterweight 1.79 kg (new 0.55 kg steel tail block)** | User asked for a retractable arm so the robot adapts if the table or plate layout changes. Datasheet (Rev. E): 84 g, 32 mm/s no load, 16 mm/s at 50 N, 0.25 mm backlash, 20 N max side load extended, 208–218 mm closed hole to hole (the two printings differ). Fusion "robot" (not saved): Arm 3 is now the outer stage (2 mm carbon plates 345 mm ahead of the elbow, L16 body on top 30–230 mm out); new Arm 3b inner stage (carbon plates 200 × 26 mm outside the outer ones, wrist servo cross plate, rod-end bridge) carries the wrist servo, the wrist camera cradle and Arm 4; as-built "Forearm slide" joint (−140…0 mm). The 21 mm jaws let the jaw carrier land on the cap of a 72 mm vial gripped 32 mm up (Webots: vial tilted 3.9°), so the jaws are 52 mm and `gripper_cm` is 12.1. No interference in any named pose, plate places at 20/40/60/81 cm, a carry → deepest-spot path, or the folded pose; jaw positions match the IK to 1 mm with the gripper vertical. The arm is ≈115 g heavier, mostly far out: the worst forward pull (full stretch, 50 g vial) rises from ≈18 to ≈24.4 kg·cm, so a steel tail block (x −135…−100, under deck-1 height, 70.6 cm³, bolted to the rear face of the lower block; robot 35 mm longer at the back) restores ≈1.5×. Static shoulder torque at full level stretch rises from ≈16.8 to ≈23.3 kg·cm: two-thirds of a DS3235 at 7.4 V and over 80% at the 6 V servo rail, too close (open, asked the user: a 60+ kg·cm servo or a spring assist). The IK uses the shortest length that keeps the elbow fold ≤150° (`max_bend_deg`) and keeps the previous length along a straight path while it still works; on the current layout it never needs more than ≈40 cm, the rest is spare reach. The arm driver never commands the slide faster than 10°/s (`arm.max_deg_per_s`, ≈16 mm/s). Robot ≈3.9 kg (estimate): turning on TT motors is even more marginal (Webots: 51°/s vs 85°/s configured). Webots robot rebuilt with the slide; picks still tip vials intermittently in Webots (see SIMULATION.md, "Telescoping forearm in Webots"). Fusion changes not saved. |
| D40 | 2026-12-21 | **Telescoping upper arm: Actuonix L16-100-35-6-R linear servo (PCA9685 channel 6, 1.0 ms = retracted, 2.0 ms = extended) slides an inner stage 100 mm, so shoulder → elbow is 300–400 mm; counterweight 1.88 kg (tail block lengthened 6 mm to x −141)** | User asked for the upper arm to telescope too, to change the arm's height and adapt to other layouts. Fusion "robot" (not saved): Arm 2 is now the outer stage (carbon plates 184–520 mm up, L16-100 body on its back side, x 55–79, clevis at the tie); new Arm 2b inner stage (carbon plates 440–610 mm inside the outer ones, the elbow servo, a rod-end bridge) carries the elbow and everything after it; as-built joint "Upper arm slide" (−100…0 mm). The Elbow joint was recreated on Arm 2b and turns the opposite way in Fusion (Fusion elbow = q2 − 90°; the Webots builder does not use the Fusion axis). No interference in 53 poses (named poses, plate places 20–81 cm, look poses, a carry → deepest-spot path and a look → desk-pick path); jaws within 0.5 mm of the IK, gripper vertical. Folded and fully retracted, the robot's top drops from ≈94 to ≈84 cm. Weight: ≈+1.5 kg·cm forward pull at full stretch (≈25.9 kg·cm); the 6 mm longer tail block keeps ≈1.5×. Shoulder static torque at full level stretch ≈24.7 kg·cm (open: the shoulder servo is too weak, see D39). IK: for each straight run it keeps the upper arm as long as possible with the shortest forearm that folds the elbow ≤150°, falling back to the least fold; near the robot both stages retract (desk pick fold 158.7° instead of 163.6°); `home`/`carry` hold the upper arm at 30 cm. Length changes only happen with the fingertips still, at the travel height. Webots: robot rebuilt (≈4.06 kg, estimate); full check suite: world, robot, arm (pick, carry, place 60 cm in on the plate) and guard (five offset picks and set-downs, no vial touched) all OK; the arm test passed again on a second run. Only the turn-rate check fails (53°/s vs 85°/s configured). |
| D41 | 2026-12-21 | **Adjustable ballast box: the solid steel tail block is replaced by a printed PETG tray (x −156.5…−100, floor 15.5 mm above the floor, z ±28.5) bolted with 2 × M4 to the lower steel block, holding up to 8 removable steel plates 6 × 40 × 51 mm (96 g each) under a lid; ships with 7 plates and a printed spacer filling the free slot** | User asked for a body compartment where weight can be added or removed if needed. Tipping margin at full stretch (25.9 kg·cm forward pull): empty box 1.10×, 5 plates 1.48×, **6 plates 1.55× (minimum)**, 7 plates 1.62× (as built), 8 plates 1.68×. Plates fill from the back wall (most leverage); the spacer keeps them from sliding. `config.json` `arm.ballast` records the plates fitted; the app refuses to start below `min_plates` (6). Fixed steel now 1.23 kg (upper, lower and top blocks). No clashes with the chassis, wheels, rear outriggers or skirt. Fusion "robot" not saved. Webots robot rebuilt with the box (≈4.11 kg). |
| D42 | 2026-12-21 | **Simulation only: intermittent pick tipping fixed. Every Webots slider (jaws, forearm and upper-arm slides) now has its hard stops 1 mm past its motor range** | ODE kicked joints that were held against their own stop: the open jaws snapped up to 10 mm inward every ~2 s and sometimes landed on the cap. No hardware change. Three full Webots check runs plus 11 repeated offset picks were clean. For the real build: the jaw clearance is 5 mm per side (40 mm open, 30 mm cap). A wider opening, or a longer pick distance so the elbow folds less than ~160°, would add margin. |
| D43 | 2026-12-21 | **Short arm restored in the code, simulation and Fusion: base, shoulder, elbow and gripper only (PCA9685 channels 0–3, all MG996R), upper arm 105 mm, forearm 150 mm. The long telescoping arm (D37–D40), the steel counterweight and the ballast box (D41) are retired. Fusion "robot": version 11 (20 Dec, last short-arm version) promoted to v18; v12–v17 (long arm, counterweight, ballast box) stay in version history** | User decision. `config.json → arm` is back to the short-arm values of commit e9ba9dc; the Webots robot is rebuilt from the short-arm Fusion export kept in git (1.89 kg). Kept: the D42 jaw stop margin. The long-arm IK code stays in `main/hardware/ik.py` and is idle without channels 4–6; its tests skip on the short-arm config. The quick assembly manual is updated to match: no steel weight, 4 × MG996R on PCA9685 channels 0–3 |
| D44 | 2026-12-21 | **Vials go on the raised plate's front row only, set down upright 6.5 cm in from the plate edge, in line with each front-row dot (the dots are 10.8 cm in). The carry pose turns the held vial 60° to the right (`carry` = base 150, shoulder 50, elbow 30)** | User decision ("Just in front of dots"). The short arm has no wrist: a vial is upright only with the forearm hanging straight down, 12.5 cm ahead of the base at plate height, and the bumper/outriggers (5.2–6.2 cm tall) can't pass under the plate (5.0 cm). Alternatives were a printed gripper-offset bracket (~5.5 cm forward) or a longer arm. The controller refuses any pick/place that would tilt the vial more than 5°. Side carry keeps the front camera's view clear while carrying. Details: `docs/SIMULATION.md`, "Front-row placing" |
| D45 | 2026-12-21 | **Click tasks: drive the object into the arm's upright reach instead of aiming at it; one click on a vial or on the plate selects it.** The old ALIGN step wanted ±2.5° with ~10° turn pulses and timed out. With no place chosen, the object is set back down upright on the desk. | Code and Webots only, no hardware change. Carrying a vial out of a dense grid is still open. A vial touch seen in 1 of 7 grid runs was traced to the keep-out trusting a false plate edge (vial caps, desk shading) and fixed: only the green front-row dots can now mark the plate zone (`docs/SIMULATION.md`, D45). |
| D46 | 2026-12-22 | **Vials are carried round the others, never between them, and auto start does one bottle: pick, round the vials, onto the plate's front row, done.** The destination can be clicked in the camera view or on the workbench map (nodes 700–714). With all 12 vials on the desk only the end spots 700, 701, 713 and 714 can be reached. The robot refuses to drive by itself when its vial map is not being updated. | Code and Webots only, no hardware change. 12 of 12 final Webots missions without a vial event; two events earlier in the work are described in `docs/SIMULATION.md`, D46. Before use on the real robot, measure the start position (`mission.desk.start_x_cm`, `start_to_row_cm`), `drive.turn_carry_gain` and `vial_keepout.box_bottom_frac`. |
| D47 | 2026-12-22 | **A start with bottle numbers uses the D46 routine and picks a vial only when its number is confirmed** from two distances, facing it. If that is not possible the run ends and says why. Vial number 12 was missing from the allowed numbers and could never be read; `vision.extra_vial_numbers` adds it. | Code and Webots only, no hardware change. Results and limits in `docs/SIMULATION.md`, D47. Before use on the real robot: check label reading with the real camera and add any other vial number that is not a workbench spot. |
| D48 | 2026-12-22 | **After placing on the plate the robot drives back to where the mission started**, round the vials, in all three kinds of task (auto, bottle numbers, clicked). | Code and Webots only, no hardware change. `mission.return_home_at_end` (default true). Details in `docs/SIMULATION.md`, D48. On the real robot: restart the app after emptying the plate, it cannot see that from its start. |
| D49 | 2026-12-22 | **Front camera = GOOUUU ESP32-S3-CAM V1.5 (OV5640); wrist camera = the small Heemol ESP32-S3-CAM; the second GOOUUU is the spare** (replaces D18) | User decision. D18 ruled the Heemol out for having no native USB, but it enumerated over native USB and streamed 640×480 with the webcam firmware on 2026-12-22 (§12). Open: its sensor and pin map from the log, a cradle for its size, and the wrist `hfov_deg` / grasp-check values for its lens |
| D50 | 2026-12-26 | **Wiring order: cameras (USB only, no jumper wires), then the proximity sensors; the RGB status LED is deferred** | The LED has not arrived yet. The robot works without it; §10.2 pins 20/22/24/26 stay reserved |
| D51 | 2026-12-30 | **HC-SR04 wired and working; UNO updated from firmware 2.0 to 2.1** | `ECHO` had been one row off (on A2 instead of A1), found with a pin test sketch. After the move: 40 of 40 readings, 20.3–20.4 cm, with a box in front (box distance not measured separately). Firmware 2.1 is needed for the proximity sensors. Motors not powered yet |

## 8. Open Items

| ID | Item | Needed for |
|---|---|---|
| O1 | Source a **USB-C PD trigger board** that can request **20 V** (e.g. IP2721- or CH224K-based fixed 20 V, or ZY12PDN set to 20 V) | Power-up |
| ~~O2~~ | ~~Confirm the power bank's per-port maximum and 20 V support~~ — **resolved 2026-12-19:** USB-C C1/C2 give 20 V / 4.5 A (90 W) each (§4.2) | — |
| O3 | Plate material (steel or aluminium) | Proximity sensor mounting height |
| O4 | Optional ESP32-S3 wireless emergency-stop handset: yes / no | Safety, step 2 |
| O5 | Buck converters (5.1 V/5 A, 6 V/≥ 8 A, 7.4 V/≥ 5 A): in stock or to buy? | Step 2 |
| O6 | Buy **2 more TT gear motors + 2 matching wheels**, same model as the two front ones (same gear ratio, e.g. 1:48) (D19) | Step 4 |

## 9. Risks

| ID | Risk | Mitigation |
|---|---|---|
| R1 | ~~Mixed motors drift~~ — reduced by D19 (4 identical TT motors). Individual TT motors still vary by a few % | `motors.trim`, measured with `tools/hardware/wiring_test.py` plus a straight-line drive test |
| R2 | L293D current (0.6 A per channel) — reduced by D19: TT motors draw ≈ 0.15–0.25 A running, ≈ 0.8–1 A stalled | Firmware PWM slew ramp + 2 s move cap limit stalls; watch the L293D temperature. Upgrade path TB6612/DRV8833 unchanged (D12) |
| R3 | Skid-steer on a smooth metal plate slips, so dead-reckoned turns are inaccurate | Rely on vision / workbench homography for final alignment (already the design) |
| R4 | Power-bank auto-shutoff or over-current trip on servo + motor peaks | Bulk capacitors, staggered arm moves (already interpolated), keep peak ≤ 70 W |
| R5 | Radiation exposure of cameras and electronics | Operate only with the source shielded (§1) |
| R6 | Bank empties mid-session → instant power loss → Pi SD-card corruption, arm drops a vial | Sessions ≤ 1.5 h, check the bank's charge indicator first, shut down from the dashboard. Later option: read-only root filesystem on the Pi |
| R7 | A 3 A USB-C cable silently limits the bank to 60 W | Use a 5 A e-marked cable; label it "robot power only" |

---

## 10. Wiring (step 2)

Diagram: [`diagrams/wiring_diagram.svg`](diagrams/wiring_diagram.svg). The tables below are the source of truth; if the
drawing and a table ever disagree, the table wins and the drawing gets fixed.

![Wiring diagram](diagrams/wiring_diagram.svg)

### 10.1 Power wiring

| From | To | Wire | Notes |
|---|---|---|---|
| Power bank USB-C **C1** (C2 identical; use only one, nothing else plugged in) | PD trigger USB-C in | USB-C cable rated 5 A (e-marked) | Needed for 20 V / 4.5 A; a 3 A cable caps the bank at 60 W |
| PD trigger `+` | In-line fuse holder (5 A slow-blow) → rocker switch → **+20 V bus** (5-way lever connector) | 18 AWG | PD trigger `−` → **GND bus** (second lever connector). 470 µF / 35 V on the sense board |
| 20 V bus | Buck 1 IN+ · Buck 2 IN+ · Buck 3 IN+ | 18 AWG | |
| Buck 1 OUT (5.1 V) | Pi 5 USB-C power-in | USB-C output / pigtail | |
| Buck 2 OUT (6.0 V) | PCA9685 `V+` terminal block | 18 AWG | C2 2200 µF / 16 V at the terminal |
| Buck 3 OUT (7.4 V) | HW-130 `EXT_PWR` `+M` / `GND` | 20 AWG | **PWR jumper removed** |
| 20 V bus / GND bus | Sense board `IN` (W38 / W39) → P1–P5 brown / blue | 20 AWG feed, 22 AWG sensors | Sense board terminals P1–P5 (manual B1); the PSB (§15) is demo-only |
| 20 V bus → R1 47 kΩ → A2 → R2 10 kΩ → GND | UNO A2 | 24 AWG | On the sense board, J11 pin 6. Old 20 kΩ / 10 kΩ divider removed |
| **GND bus** | PD trigger −, all buck IN−, sense board GND (P1–P5 blue, R2, J11 pin 7 → UNO GND) | 18 AWG | Buck OUT− return through each load; HC-SR04 GND on the UNO |

**Before the first power-up:** set every buck output with a multimeter with no load connected, then connect loads one rail at a time (Pi first, then PCA9685, then motors).

### 10.2 Raspberry Pi 5

| Pi header pin | BCM | Connects to | Notes |
|---|---|---|---|
| 1 | 3V3 | PCA9685 `VCC` | Logic supply only |
| 3 | GPIO2 (SDA1) | PCA9685 `SDA` | I²C bus 1 |
| 5 | GPIO3 (SCL1) | PCA9685 `SCL` | I²C bus 1 |
| 9 | GND | PCA9685 `GND` | |
| 26 | GPIO7 | 330 Ω → RGB LED red | `config.json → rgb.pins.red = 7` |
| 24 | GPIO8 | 330 Ω → RGB LED green | `rgb.pins.green = 8` |
| 22 | GPIO25 | 330 Ω → RGB LED blue | `rgb.pins.blue = 25` |
| 20 | GND | RGB LED common cathode | `rgb.common_anode = false` |

| Pi USB port | Device | Linux device |
|---|---|---|
| USB3-A (blue, top) | Front ESP32-S3-CAM (OTG port) | `/dev/video*` (UVC) |
| USB2-A (black, top) | Wrist ESP32-S3-CAM (OTG port) | `/dev/video*` (UVC) |
| USB3-B (blue, bottom) | USB webcam (backup) | `/dev/video*` |
| USB2-B (black, bottom) | Arduino UNO (USB-B) | `/dev/ttyACM0` |

`/dev/video*` numbers can change between boots. Step 3 adds udev rules so each camera gets a stable name (for example `/dev/cam-front`) for `config.json → cameras`.

### 10.3 Arduino UNO + HW-130 shield

| UNO pin / terminal | Connects to | Direction | Notes |
|---|---|---|---|
| USB-B | Pi USB2-B | — | Serial 115200 + 5 V logic power |
| D0 / D1 | (USB serial) | — | Reserved |
| D3, D5, D6, D11 / D4, D7, D8, D12 | L293D PWM / 74HC595 | — | Reserved by the shield (`AFMotor`) |
| `M1` terminal | Front-left TT motor | out | |
| `M2` terminal | Rear-left TT motor | out | |
| `M3` terminal | Rear-right TT motor | out | |
| `M4` terminal | Front-right TT motor | out | |
| `EXT_PWR` +M / GND | Buck 3 (7.4 V) | in | PWR jumper removed |
| A0 | HC-SR04 `TRIG` | out | Unchanged |
| A1 | HC-SR04 `ECHO` | in | Unchanged (PCINT9) |
| 5V / GND | HC-SR04 `VCC` / `GND` | — | |
| A2 | Supply-sense divider midpoint | in | 47 kΩ / 10 kΩ |
| D2 | P1 front-left edge (via diode) | in, `INPUT_PULLUP` | Shield pad "2" |
| D9 | P2 front-right edge (via diode) | in, `INPUT_PULLUP` | Signal pin of `SERVO_2` header |
| D10 | P3 rear-left edge (via diode) | in, `INPUT_PULLUP` | Signal pin of `SERVO_1` header |
| A3 | P4 rear-right edge (via diode) | in, `INPUT_PULLUP` | |
| A4 | P5 front column contact (via diode) | in, `INPUT_PULLUP` | |
| A5, D13 | — | — | Spare |

Do **not** connect anything to the `+5V` (middle) pins of the `SERVO_1/2` headers; only their signal pins are used.

### 10.4 PCA9685 → arm servos

| Channel | Servo | Plug orientation |
|---|---|---|
| CH0 | Base (yaw) | brown = GND, red = V+, orange = signal |
| CH1 | Shoulder | ″ |
| CH2 | Elbow | ″ |
| CH3 | Gripper | ″ |

### 10.5 Proximity sensor wiring (× 5)

| Sensor wire | Goes to |
|---|---|
| Brown | Sense board terminal `+` (+20 V rail) |
| Blue | Sense board terminal `-` (GND rail) |
| Black | **Cathode** of the diode; the diode's **anode** goes to the UNO pin |

**Bench check for each sensor before mounting:** power it, hold steel at 2 mm and measure the UNO pin voltage.
It must read **below 1.3 V** (UNO LOW threshold 1.5 V). With 1N4148 diodes the reading is about 0.6 V plus the
sensor's saturation voltage; if it reads higher, swap in a Schottky diode (1N5817, BAT43, BAT85).

### 10.6 Wiring bill of materials

| Item | Qty | Status |
|---|---|---|
| USB-C PD trigger, fixed 20 V | 1 | To source (O1) |
| USB-C cable, 5 A e-marked (bank → trigger) | 1 | **Required** (R7) — check stock |
| Buck 5.1 V / 5 A, USB-C output | 1 | O5 |
| Buck 6.0 V / ≥ 8 A | 1 | O5 |
| Buck 7.4 V / ≥ 5 A | 1 | O5 |
| In-line 5 × 20 mm fuse holder + 5 A slow-blow fuse | 1 | Check stock |
| Rocker switch ≥ 5 A DC | 1 | In stock |
| Capacitors: 470 µF/35 V, 2200 µF/16 V, 100 nF | 1 + 1 + 1 | In stock |
| Diodes 1N5817 Schottky (or 1N4148) | 5 | In stock |
| Resistors 47 kΩ, 10 kΩ, 3 × 330 Ω | 1 + 1 + 3 | Check stock |
| RGB LED, common cathode | 1 | Check stock |
| Lever connectors 5-way (Wago 221-415) or 5-way terminal strips: +20 V bus, GND bus | 2 | Check stock |
| Sense board: perfboard ~70 × 50 mm, 8-pin male header, 2-way + 5 × 3-way screw terminals, 100 nF | 1 set | Check stock |
| Wire: 18, 20–22, 24–26 AWG | — | Check stock |

---

## 11. Firmware & Configuration (step 3)

### 11.1 What changed

| Area | Change | File(s) |
|---|---|---|
| UNO firmware | **v2.1**: reads P1–P5 (2 ms sampling, 3-sample debounce), `PRX <mask>` command, refuses / stops moves toward an edge (`EDGE`) or into the column (`CONTACT`), reports `prox` + `prox_en` in `STATUS?` | [`arduino/robot/robot.ino`](../arduino/robot/robot.ino), [`arduino/info.md`](../arduino/info.md) |
| Wokwi scenario | Adds PRX / EDGE checks (unwired inputs = edge) | [`arduino/robot/wokwi_test.yaml`](../arduino/robot/wokwi_test.yaml) |
| Serial link | `set_proximity()`, `EDGE` / `CONTACT` move results, `PRX` replayed after a UNO reboot | `main/hardware/serial_link.py` |
| Safety validator (Pi) | Same edge/contact rules as the firmware, refusing early with a clear reason (2nd safety layer) | `main/core/safety.py` |
| Controller | Decodes sensor bits; supply mode reports volts; low-supply rule (warn, stop, pause); dashboard state gets `prox`, `edge`, `power_mode`, `supply_ok` | `main/autonomy/controller.py` |
| Mission | Pauses at a table edge | `main/autonomy/mission.py` |
| Dashboard | Power chip shows `PWR 20.0 V` (red below 17 V); telemetry shows `EDGE front/rear` | `main/static/assets/app.js` |
| Voice | "Table edge detected", "Power supply low" | `main/interface/speech.py` |
| Config | `proximity` section (enabled, all 5 sensors); `battery.mode = "supply"`, `divider_ratio = 5.7`, `supply_min_v = 17.0` | `config.json`, `main/core/settings.py` |
| Pi setup | `install.sh` (Pi profile) adds `usb_max_current_enable=1` to `/boot/firmware/config.txt` | `scripts/setup/install.sh` |
| Cameras | `setup_cameras.sh` writes udev rules for `/dev/cam-front`, `/dev/cam-wrist`, `/dev/cam-aux`; the camera code opens these paths with V4L2 | `scripts/setup/setup_cameras.sh`, `main/vision/system.py` |
| Tests | 17 new tests (settings, decoding, validator rules, serial events + resync, mission pause, camera paths) | `tests/test_hardware_v2_1.py` |

Verified: full suite **103 passed, 1 skipped**; firmware compiles for the UNO (36 % flash, 28 % RAM). The Wokwi scenario and the real hardware are not yet run.

### 11.2 Bring-up order on the Pi

1. Flash the UNO: `./scripts/setup/setup_arduino.sh --flash` (or Arduino IDE → upload `arduino/robot/robot.ino`). Serial check: `STATUS?` shows `"fw":"robot 2.1"`.
2. Wheels-lifted tests (`tools/hardware/wiring_test.py`, first-test checklist): set `"proximity": {"enabled": false}` in `config.json` first, because lifted wheels read as "edge" everywhere.
3. Proximity bench check (§10.5): with steel 2 mm under each sensor the UNO pin reads < 1.3 V and `STATUS?` `prox` shows its bit.
4. Robot on the table: set `"proximity": {"enabled": true}` again and confirm the start-up log line `[safety] proximity sensors enabled: mask 31`.
5. Pi power setting: `./scripts/setup/install.sh --profile pi` (adds `usb_max_current_enable=1`), then reboot.
6. Cameras (after the ESP32-S3-CAM UVC firmware is flashed): plug them into their ports, run `./scripts/setup/setup_cameras.sh`, then set `config.json → cameras.front.source = "/dev/cam-front"`, `cameras.wrist.source = "/dev/cam-wrist"`, `cameras.wrist.enabled = true`.

### 11.3 Not done yet

- ESP32-S3-CAM UVC firmware → §12.
- Fusion 360 detail: the edge sensors must sit **ahead of the wheels** (≥ 2 cm) so the robot stops before a wheel leaves the plate.

---

## 12. ESP32-S3-CAM Webcam Firmware (step 3b)

Source and flashing guide: [`esp32/uvc_cam/`](../esp32/uvc_cam/README.md).

| Item | Value |
|---|---|
| Framework | ESP-IDF ≥ 5.1, components `espressif/usb_device_uvc ~1.3.1`, `espressif/esp32-camera ~2.0.15` |
| USB | Native USB/OTG port → Pi; isochronous UVC, MJPEG; product string "FEF4SD Camera" (same on every board, see D16) |
| Resolutions | 800×600, **640×480** (used by the robot), 480×320, 320×240 |
| Pin maps tried at boot | 1. Freenove/GOOUUU ESP32-S3-CAM = ESP32-S3-EYE map (XCLK 15, SIOD 4, SIOC 5, D0–D7 = 11, 9, 8, 10, 12, 18, 17, 16, VSYNC 6, HREF 7, PCLK 13) · 2. Seeed XIAO ESP32S3 Sense · custom via menuconfig |
| Memory | Octal PSRAM (N8R8/N16R8): 2 frame buffers; without PSRAM: 1 buffer in internal RAM |
| Log | UART/COM port, 115200 baud |

Status: **compiles** (2026-12-19, Docker image `espressif/idf:v5.4.2`, resolved `esp32-camera` 2.0.16,
`usb_device_uvc` 1.3.1, `tinyusb` 0.19.0~3; app 320 kB of a 3 MB partition, no warnings in `main.c`).
The GOOUUU pin map matches published Freenove/ESP32-S3-EYE maps; the wrist board's map is unconfirmed, so the
first flash of each board must show `camera found:` in the log.

**Board 1 = wrist camera (D49), flashed and streaming** (2026-12-22, small Heemol board, MAC `44:bd:8d:f8:ae:7c`, ESP32-S3 rev v0.2, 16 MB flash, 8 MB PSRAM):
flashed from a Mac through the native USB port; it enumerates as "FEF4SD Camera" (macOS camera apps list it as
"UVC CAM1") and delivered 640×480 frames at about 17 fps. Still to do for this board: read the COM-port log to
confirm the sensor model and pin map, and test it on the Pi.

**Board 2 = front camera, flashed and streaming** (2026-12-22, marked GOOUUU ESP32-S3-CAM V1.5, MAC `c4:9e:7e:33:99:90`,
ESP32-S3 rev v0.2, 16 MB flash, 8 MB PSRAM): flashed through the CH340 / COM port. The log shows `camera found: OV5640` on
the Freenove/GOOUUU pin map; the native USB port delivered 640×480 frames at about 15 fps on a Mac. Still to do: test on the Pi.

Bring-up per board: flash over COM → read the log → plug the USB/OTG port into its Pi port (§10.2) →
`v4l2-ctl --list-devices` → `scripts/setup/setup_cameras.sh` → set `config.json` camera sources (§11.2 step 6).

---

## 13. Purchased Parts & Flashing Order

Identified 2026-12-19 from the product-page screenshots (Amazon can't be opened from the build tools).

| Part | Listing details | Role |
|---|---|---|
| **GOOUUU ESP32-S3-CAM V1.5**, 2-pack with OV5640 cameras and 2.4 GHz antennas (Heemol store) | ESP32-S3-N16R8, CH340 UART USB-C + native USB-C, IPEX antenna connector | **Front UVC camera**; second board is the spare (D49) |
| **Heemol ESP32-S3-CAM**, OV3660, SD slot (ASIN B0H1GZ88FQ) | ESP32-CAM size; native USB works (tested 2026-12-22) | **Wrist UVC camera** (D49) |
| **Binghe 3 × ESP32-S3-DevKitC-1**, WROOM-1-N16R8 (ASIN B0D6B2CYNW) | 16 MB flash, 8 MB PSRAM, 2 × USB-C, no camera | Spares / optional wireless e-stop (O4) |
| **NOBIS 90 W 20 000 mAh power bank** | 2 × USB-C, 2 × USB-A, display, built-in USB-C cable | Sole power source (D2, §4.2) |
| **FLUMARK 5 × inductive proximity sensors** | M12, 6–36 V DC, 4 mm, NPN 3-wire, 300 mA max load | Edge + column sensors (§5) — matches the design |

**Flashing order:** front (GOOUUU) and wrist (Heemol) cameras are both flashed (2026-12-22). For a GOOUUU board, connect the
**CH340 / COM** USB-C port to the Mac for flashing; the other (native USB) USB-C port goes to the Pi. The
firmware tries the Freenove / ESP32-S3-EYE pin map first, which is the GOOUUU V1.5 layout, and handles the
OV5640 automatically.

**Cables needed:** one USB-C **data** cable (not charge-only) Mac ↔ board for flashing; two USB-C ↔ USB-A data
cables for camera ↔ Pi (§10.2).

---

## 14. Fusion 360 — Concept Layout v1 (step 4)

Script: [`cad/fusion/robot_layout.py`](../cad/fusion/robot_layout.py) (run in Fusion; creates a new, unsaved design). All sizes
are in its `DIM` table, so a measured value is a one-line change and a re-run.

![Robot, front three-quarter render](cad/render_front.png)
![Robot, rear three-quarter render](cad/render_rear.png)

Renders (2026-12-19): white = printed parts, yellow = bumper and TT motors; boxes are placeholders for the bought parts.
The arm above the base servo and the wrist camera cradle are hidden until the arm is measured.

v0 had the original motors (§14.1); v1 (2026-12-19) uses four TT motors (D19); v2–v3 detail the lower deck (§14.0);
v4 details the upper deck (§14.0b); v5 adds the arm adapter and wrist camera cradle (§14.0c); v6 the front bumper (§14.0d).

| Item | v1 value |
|---|---|
| Overall | **214 × 214 mm** since v7 (sensor outriggers; was 202 × 160 mm), arm-base top at 159 mm; no part overlaps (checked in Fusion) |
| Decks | Two printable plates 200 × 100 × 4 mm (fit a 220 mm bed); lower deck at 52 mm, upper deck at 110 mm, six M3 standoffs: (±75, ±46) + (60, ±46) beside the arm (added in v4 to stiffen the upper deck under the arm) |
| Lower deck | Power bank flat and central (centre at x = −7 mm, clear of the rear sensor bosses); PD trigger, fuse, switch and GND block in front of it; HC-SR04 at the front edge |
| Under the lower deck | Four TT motors (flush with the sides, mirrored front/rear), P5 column sensor facing forward between the TT motors |
| Hung under the upper deck | Buck2 (6 V / 8 A) under the Pi; Buck1 (5.1 V) and Buck3 (7.4 V) beside it, one each side; PCA9685 across the middle. The area under the arm is kept clear for the arm-bolt nuts (v5) |
| Upper deck | Raspberry Pi 5 (rear), UNO + HW-130 (middle), arm base Ø 80 mm (front) |
| Edge sensors P1–P4 | **v7:** on four corner outriggers at (±91, ±95), face 2 mm above the plate: 25 mm ahead/behind the wheel contact points **and 15 mm outside the tyres** (§14.0e). v1–v6 had them inboard at (±88, ±39) |
| Wheels | 65 × 26 mm assumed; axles at ±66 mm (symmetric wheelbase 132 mm), track 134 mm |

### 14.0 Lower deck (deck 1) — print-ready, v3 (2026-12-19)

Built on the assumed sizes; re-run the script after measuring (it rebuilds the model and rewrites the STL files).

| Print file (`cad/stl/`) | Qty | Size | Orientation on the bed | Supports |
|---|---|---|---|---|
| `deck1.stl` | 1 | 200 × 100 × 30 mm, ≈ 89 cm³ (≈ 110 g PETG) | Flat, bottom face down | None (the two Ø 16.5 mm ultrasonic holes bridge at the top) |
| `motor_bracket_A_FL_RR.stl` | 2 (front-left, rear-right) | 37 × 14 × 38 mm | On one end, L profile flat on the bed | None |
| `motor_bracket_B_FR_RL.stl` | 2 (front-right, rear-left) | mirror of A | Same | None |
| `p5_bracket.stl` | 1 | 18 × 26 × 26 mm | On its side, L profile flat on the bed | None |

![Lower deck, top](cad/deck1_top.png)
![Lower deck with the bolt-on brackets, from below](cad/deck1_bottom.png)

| Feature | Detail |
|---|---|
| Plate | 200 × 100 × 4 mm, 6 mm corner radius |
| Edge-sensor bosses | Removed in v7 (sensors moved to the corner outriggers, §14.0e); 8 × Ø 3.4 mm outrigger bolt holes at (±96, ±34) and (±96, ±46) instead |
| Power-bank cradle | 8 mm walls on both long sides and the rear, open at the front for the cables; 4 strap slots (22 × 3.5 mm) for a hook-and-loop strap |
| Motor brackets | L brackets under the deck on the inner side of each TT motor: 37 mm wall with 2 vertical M3 slots (14 mm long, so the bolts fit whatever the real hole height is) + 10 mm flange bolted to the deck. Slot positions along the motor are **assumed** (4 and 20 mm from the axle) |
| P5 bracket | L bracket under the front edge, horizontal Ø 12.5 mm hole, axis 12 mm below the deck |
| Ultrasonic | 29 mm wall on the front edge (part of the deck), two Ø 16.5 mm holes at 26 mm pitch; module 5 mm above the deck (raised 3 mm in v6 so the bumper's bolt heads clear it) |
| Bracket bolt holes | 10 × M3 countersunk from the top, so the power bank sits flat over them |
| Mounting grid | M3 holes at 10 mm pitch in front of the cradle for the PD trigger, fuse, switch and GND block |
| Other holes | 6 × M3 standoff holes (±75, ±46) and (60, ±46); 2 motor-wire slots (10 × 8 mm) between front and rear motors |

**Hardware for the deck:** 10 × M3 × 10 mm countersunk screws + nuts (brackets); 8 × M3 bolts for the motors (TT
motors usually come with 2 long bolts each); 8 × M12 nuts (come with the sensors).

Layout changes made while detailing (the clash check found the power bank on top of the rear sensor bosses):
power bank moved 20 mm forward; Buck1 and Buck3 moved from the lower deck to under the upper deck. The power bank
is now 20 mm closer to the front axle, which slightly reduces the margin against tipping forward when the arm
reaches out; to check when the arm is modelled.

### 14.0b Upper deck (deck 2) — print-ready, v4 (2026-12-19)

Print file: `cad/stl/deck2.stl`, 200 × 100 × 9 mm, ≈ 74 cm³ (≈ 95 g PETG), flat with the bottom face down, no supports.

![Upper deck](cad/deck2_top.png)

| Feature | Detail |
|---|---|
| Raspberry Pi 5 | Rear. 4 bosses Ø 6 × 5 mm with blind Ø 2.2 mm pilot holes, 7 mm deep (M2.5 self-tapping screws, or drill out for heat-set inserts; v5 — through-bolts were blocked by Buck2 underneath). Long side across the robot, USB/Ethernet end facing right, USB-C power + HDMI facing the rear edge. Hole pattern 58 × 49 mm, 3.5 mm in from the edges at the end away from the USB ports (Pi 5 mechanical drawing) |
| Arduino UNO + HW-130 | Middle. 4 bosses Ø 7 × 5 mm with blind Ø 2.6 mm pilot holes (M3 self-tapping). Long side across the robot, USB/barrel jack facing right, next to the Pi's USB ports. Holes from the standard UNO R3 drawing (13.97, 2.54), (15.24, 50.8), (66.04, 7.62), (66.04, 35.56) mm |
| Arm mount | Front, centred at x = 62 mm. 6 × Ø 4.5 mm (M4) holes on a Ø 72 mm circle (v5; widened so the bolt heads clear the servo tower) + Ø 25 mm hole for the servo cables down to the PCA9685. The arm bolts to a separate **adapter plate** (next part), so the deck doesn't need reprinting once the real arm base is measured |
| Standoffs | 6 × M3, countersunk from the top so the heads sit flush under the board edges |
| Cable slots | 2 × 30 × 6 mm beside the UNO (Pi/UNO power and USB, camera cables down) |
| M3 grid | 10 mm pitch, between and under the boards, for hanging Buck2, PCA9685, Buck1 and Buck3 underneath. The 5 mm bosses leave room for pan-head screws under the boards |

**Hardware:** 4 × M2.5 × 8 mm self-tapping (Pi); 4 × M3 × 8 mm self-tapping (UNO); 6 × M3 × 10 mm countersunk (standoffs, top);
6 × M3 spacers 54 mm long (lower deck top 56 mm → upper deck 110 mm): stacked male–female M3 standoffs
(e.g. 30 + 24 mm), or M3 threaded rod with nuts; 6 × M4 × 14 mm + nuts (arm adapter, nuts under the upper deck; × 14 so the bolt ends clear the PSB, §15.4).

**Verify before printing:** the board hole positions come from the standard drawings, so check them against your
boards (lay the board on a printout of the top view, or measure two holes). Many UNO clones match exactly; the HW-130
shield's footprint doesn't matter because it plugs on top.

### 14.0c Arm adapter and wrist camera cradle — v5 (2026-12-19)

![Arm adapter with the base servo](cad/arm_adapter.png)

**Arm adapter** (`cad/stl/arm_adapter.stl`, 82 × 78 × 31 mm, ≈ 36 cm³, print disc-down, no supports). It assumes
the arm's base rotation is an MG996R and the rest of the arm fixes to that servo's horn.
- Disc Ø 82 × 5 mm, front cut flat at the deck edge, bolted to the upper deck with 6 × M4 on the Ø 72 mm circle.
- Tower 26.5 mm high with a pocket for the servo standing upright (40.7 × 19.7 mm body + 0.4 mm clearance). The servo
  hangs on its mounting flange, which rests on the tower top and screws into the end walls (4 × M3 self-tapping,
  pilot holes on a 49.5 × 10 mm pattern).
- Output shaft on the arm axis; servo cables leave through slots at both ends of the pocket floor and down the Ø 25 mm
  hole to the PCA9685.
- **All MG996R sizes are the common datasheet values, not measured.** If the arm kit has its own base plate instead,
  only this part changes: the deck's bolt circle stays.

![Wrist camera cradle](cad/camera_cradle.png)

**Wrist camera cradle** (`cad/stl/camera_cradle.stl`, 55 × 33 × 10 mm, print back-down, no supports). An open-ended
tray for the GOOUUU board (assumed 28 × 52 mm), USB-C end open. Two long slots let zip ties hold the board in; two
short slots tie the cradle to the gripper's servo bracket or the last arm link. Two 3 mm ribs keep pins on the back of
the board off the tray. Zip ties because the gripper geometry isn't known yet; a bolted mount can replace it once the arm is measured.

Layout changes in v5, so the arm bolts' nuts under the upper deck have room: Buck1 and Buck3 moved from under the
arm to beside Buck2; PCA9685 turned across the robot. The clash check covered every part and the 6 arm bolt heads and nuts.

### 14.0d Front bumper — v6 (2026-12-19)

![Front bumper](cad/bumper.png)

Print file `cad/stl/bumper.stl`: 160 × 29 × 32 mm, ≈ 27 cm³. Print **upside down** (the face that touches the deck
on the bed); then the beam, ribs and tabs all start on the bed and need no supports. It fits a 220 mm bed.

| Feature | Detail |
|---|---|
| Beam | 4 mm thick, x = 103–107 mm (5 mm ahead of the deck), 156 mm wide with round ends so it covers both front wheels; from 20 mm above the table up to the deck underside |
| Column sensing | P5's face is 1 mm behind a 1.2 mm skin in the middle of the beam (Ø 13 mm pocket from behind). When the steel column touches the bumper it is ≈ 2.2 mm from the sensor, inside its 4 mm range, so the bumper itself works as the contact switch (firmware CONTACT event) |
| Mounting | 2 tabs under the lower deck with 2 ribs to the beam; 4 × M3 × 16 mm bolts through the deck's existing grid holes at (80, ±20) and (90, ±20), nuts under the tabs. No change to the lower deck |
| Clearances | 4.5 mm to the front wheels; the ultrasonic beam passes above it (deck top and up); the front edge sensors stay behind it |

Overall robot length is now 207 mm (rear edge −100 to bumper +107).

### 14.0e Edge sensors outside the wheels — corner outriggers, v7 (2026-12-19)

**Why:** with P1–P4 at (±88, ±39) they sat 41 mm *inside* the tyres (outer edge y = ±80). Straight on, a sensor
crossed an edge 22 mm before the wheel, but at any approach angle above ≈ 28° (turning near an edge, driving along
it) a wheel went over first. The sensors now sit beyond the wheel footprint in both directions, so a sensor always
crosses an edge first, whatever the angle.

| Feature | Detail |
|---|---|
| Sensor position | (±91, ±95), face 2 mm above the plate: 25 mm ahead/behind the wheel contact (x ±66), 15 mm outside the tyres (y ±80) |
| Outrigger | Printed, one per corner, bolted on top of the lower deck corner: 6 mm pad (x 92–107, y 30–83) that passes **over** the tyre (the tyre top is below z 52 from x 92 outwards), a 4 mm wall dropping beyond the bumper end (y 83–107), and an 8 mm tab at z 34–42 with a Ø 12.5 mm hole; the sensor is clamped with its two nuts, one each side of the tab |
| Modelled as | Sketch-based features in Fusion, component "Sensor outriggers x4 (printable)": side-profile sketch extruded 24 mm + top-view pad sketch; all sizes are user parameters `outr_*`; the other three corners are mirrors |
| Prints | 2 × **A** (front-left P1, rear-right P4) + 2 × **B** (front-right P2, rear-left P3, mirror image); ≈ 12 cm³ each. Print on the outer side face (x = 107 face on the bed): the profile is then flat, no supports |
| Fixing | 2 × M3 × 16 + nuts per corner (8 total) through the pad and new deck holes at (±96, ±34), (±96, ±46) |
| Clearances | 2.5 mm outrigger-to-tyre (closest), sensor 9 mm from the tyre and 14 mm from the bumper; the front outriggers end flush with the bumper face (x 107), so the bumper still touches the column first; no interference anywhere |
| Lower deck | The 4 sensor bosses and their M12 holes are removed (v7 features in Fusion) |
| Cost | Robot is now **214 × 214 mm** (was 207 × 160). Check against the work table |
| Firmware | No change: the UNO only reads the five inputs; no geometry in code |

The tyre clearance uses the **assumed** 65 × 26 mm wheel; measure the real wheels (§14.2) before printing. If the
gap is too small, raise `outr_tab_y0` and `outr_sy` together in Fusion → Change Parameters.

### 14.0f Robot arm — modelled, v8 (2026-12-19)

The 4-DOF arm is now in the `robot` Fusion file as three components on as-built revolute joints
(**Base (yaw)** limited to ±80°, **Shoulder**, **Elbow**) plus the wrist camera cradle, rigid under the gripper.
Every sketch is fully constrained and driven by `arm_*` / `srv_*` user parameters.

| Component | Contents | Key sizes |
|---|---|---|
| Arm 1 - turntable + shoulder servo | Ø 64 × 4 mm turntable on the base servo, shoulder MG996R standing on it | Shoulder pivot (92, 0, 197.4) |
| Arm 2 - upper arm | Two 26 × 3 mm side plates, tie plate, elbow MG996R | `arm_L1` 105 mm pivot to pivot |
| Arm 3 - forearm + gripper | Side plates straddling the upper arm, base plate, gripper MG996R, jaw carrier, two jaws (40 mm gap) | `arm_L2` 150 mm elbow pivot to the point between the fingertips |

The link lengths are the ones `main/hardware/ik.py` uses (`upper_arm_cm` 10.5, `forearm_cm` 15.0,
`shoulder_fwd_cm` 3.0), so the model and the software agree. Bracket shapes, plate sizes and the gripper are
**ASSUMED** typical kit parts: replace the parameters when the kit is measured. The joints' 0 is the build pose
(upper arm vertical, forearm level); shoulder joint = q1 − 90°, elbow joint = 90° − q2 in `ik.py`'s angles.

Checked in Fusion with the IK poses (interference against every other part, estimated masses: robot 1.82 kg
including the arm 388 g and a 30 g vial):

| Pose | Fingertip point | Lowest arm part | Clashes | CoG ahead of the front wheel contact (x 66) |
|---|---|---|---|---|
| Build pose | x 242, z 302 | z 163 | none | 35 mm margin |
| **15 cm past the bumper, 3 cm up** (requirement) | x 257, z 30 | z 23 | none | 25 mm margin |
| Just past the bumper (x 127), 3 cm up | x 127, z 30 | z 19 | none | 33 mm margin |
| Longest reach at 3 cm up | x 283 (17.6 cm past the bumper) | z 19 | none | 25 mm margin |
| 15 cm out, turned 80° to the side | x 96, y 192 | z 23 | none | 41 mm to the side wheel line |

The robot doesn't tip in any of these with the estimated masses. **Config mismatch:** `config.json →
arm.ik.base_height_cm` is 12.0, but on this robot the shoulder pivot is 19.7 cm above the table. Measure it
on the real arm and update the value before calibrating.

**Orientation fix (2026-12-19).** The "robot" document is Y-up but the parts were built Z-up, so it showed lying on its side. All root parts were rotated −90° about X (model Z → world Y), and Deck 1 was re-inserted because it would not keep the new position. Joints are healthy and there are still no clashes. In this file a full recompute resets body colours to the steel material, so the colours are now set on each part (occurrence) instead; that survives a recompute. Arm 1–3 keep their per-body aluminium/black colours.

### 14.0g Workbench — separate Fusion file "Workbench" (2026-12-19, revised twice)

The Fusion design "Workbench" models the irradiator-room workbench from the site photo. The desk faces the
radiator: its top runs from the front edge, over the steel frame, and on over the radiator's large base, with
a hole for the column. The raised vial plate sits on that top with its back edge on the column centre. All sizes
are **placeholders** in user parameters (Modify → Change Parameters); every sketch is fully constrained.

| Parameter | Placeholder | What it is |
|---|---|---|
| `wb_l` × `wb_h` | 1800 × 750 mm | Desk top length (side to side, longer than the vial plate), floor to the top of the metal top |
| `wb_frame_d` | 2400 mm | Steel frame depth, front edge to the side facing the radiator |
| `wb_w` | = `col_y` (2820 mm) | Desk top depth: ends at the column centre line, like the vial plate (nothing behind the column) |
| `wb_top_t` / `wb_tube` | 4 / 30 mm | Top plate thickness, square steel tube |
| `wb_shelf_z` / `wb_shelf_t` | 300 / 18 mm | MDF shelf height (top) and thickness |
| `vp_l` × `vp_w` × `vp_t` | 1611 × 813 × 5 mm | Raised vial plate = the spot map at its 10 cm grid scale; back edge on the column centre |
| `vp_gap`, `vp_rod_d`, `vp_rod_in` | 50, 10, 40 mm | Gap above the desk top, M10 rods, rod inset |
| `rad_base_r`, `rad_base_h` | 400, 700 mm | Radiator base (large shielded drum) radius and height — ASSUMED |
| `rad_gap` | 20 mm | Gap between the frame and the radiator base |
| `col_y` | = `wb_frame_d + rad_gap + rad_base_r` (2820 mm) | Column / radiator centre from the desk front edge |
| `col_r`, `col_h`, `col_gap` | 200, 2000, 5 mm | Column (on top of the base) radius, top height, hole clearance |

The raised plate carries the spot map (`data/assets/workbench-format-engraved.png`, a decal made from `workbench-format.png` with light "engraved" lines and the coloured spots) stretched exactly over the plate, so the 10 cm grid, the spot numbers and the column arc line up with the real plate. Surfaces: dark cast-steel vial plate, bead-blasted aluminium desk top, galvanised column, satin stainless radiator base. Render: [`cad/workbench_render.jpg`](cad/workbench_render.jpg). The pink spots on the map sit on a 218 mm arc, so the column is taken as 200 mm radius.

**Sample vials (12).** One parametric vial (`vial_d` 28, `vial_wall` 1.2, `vial_base_t` 2, `vial_glass_h` 58, `vial_fill_h` 30, `vial_cap_d` 30, `vial_cap_h` 14 mm; a 20 mL screw-cap vial, ASSUMED until measured) is used as components "Vial 1" … "Vial 12". Each has clear glass, a liquid fill, a black cap and a thin white label band (`vial_label_h` 14, `vial_label_z` 9, `vial_label_t` 0.2 mm) carrying its number on the side facing the desk front (decal, `data/assets/vial_labels/`; a decal straight on the glass renders see-through, hence the band). They stand on the **main desk top**, in the robot's working area, as 3 rows × 4 at `vial_pitch` 250 mm (x = −375, −125, 125, 375 mm), the front row at `vial_rows_y` 1200 mm from the desk front edge (rows at 1200, 1450, 1700 mm; the back row is ~300 mm in front of the raised plate). Numbering runs left to right, front row first (1–4, 5–8, 9–12). The 250 mm pitch leaves 222 mm of clear space between bottles, so the open gripper can reach one bottle without knocking its neighbours. The vials are not grounded or jointed, so each can be dragged anywhere, e.g. onto a pink spot to show a drop. (`vial_pitch` and `vial_rows_y` record the layout; they do not drive the vial positions, so editing them does not move the vials.)

**Desk top finish.** The desk top uses *Stainless Steel – Brushed Linear Long* (brushed metal, anisotropic highlights). Renders with the vials (Soft Light, orthographic; this file's perspective camera does not keep a usable view extent and renders garbled): [`cad/workbench_vials_render.jpg`](cad/workbench_vials_render.jpg), close-up [`cad/workbench_vials_closeup.jpg`](cad/workbench_vials_closeup.jpg). Moving the vials twice left 12 "source occurrence context is lost" warnings (yellow, CopyPaste Vial n) in the timeline; the geometry is unaffected.

`wb_w` and `col_y` are formulas; type a number over them if the lab measurement doesn't follow. Not modelled:
the hoist, the drum's lifting shackles. No clashes. **Measure in the lab:** all the parameters above,
especially the radiator base and column sizes and where the column sits relative to the vial plate.

### 14.0h Finish and wheels — v9 (2026-12-20)

Looks only: no part moved and no clearance changed (checked by re-importing into Webots: no existing body moved more than 0.6 mm; all simulation checks pass).

| Part | Change | Print file (`cad/stl/`) |
|---|---|---|
| Wheels | Modelled as the stock 65 × 26 mm TT wheel: yellow 6-spoke hub (spokes at the outer face, centre cap, 5.4 mm D bore with a 3.7 mm flat, boss toward the motor) and a black tyre with a staggered block tread and a centre groove. One component, four placements | Bought, not printed |
| Decks 1 and 2 | 1 mm round on the top outer edge, 0.5 mm chamfer on the bottom edge (prints cleanly on the bed). Corners stay at 6 mm: an 8 mm round would leave under 1 mm of wall at deck 1's outrigger bolt holes (±96, ±46) | `deck1.stl`, `deck2.stl` (re-exported) |
| Front bumper | 1 mm round on the long front edges; front face left plain. No pattern: its middle is the 1.2 mm window P5 senses through | `bumper.stl` (re-exported) |
| Sensor outriggers | 3 mm round on the tall outer corners, 1.2 mm on the top edges and 1 mm on most other edges (73 of 100; the rest are short edges where two rounds meet). Holes untouched; volume 11.6 → 11.5 cm³ | `sensor_outrigger_A_FL_RR.stl`, `sensor_outrigger_B_FR_RL.stl` (re-exported) |
| Arm | Link plates rounded to a full radius (12.5 mm) round each pivot; forearm's gripper end 3 mm. 4 cosmetic horn caps Ø 20 × 2 mm on the outside of the shoulder and elbow | `servo_horn_cap.stl` (print 4, glue on; optional) |
| Electronics and motor boxes | Placeholder blocks rounded so they read as cased parts: 4 mm (power bank, Arduino, servo buck, TT motors), 2–3.6 mm (Pi, small boards, ultrasonic), 1.5 mm (the MG996R servos). Outer sizes unchanged, so no clearance changes | Not printed |
| Colours | Lab white (decks, bumper), charcoal #3A3D40 (brackets, outriggers, arm adapter, camera cradle), teal #0E8C8C (horn caps); arm links satin aluminium; electronics keep their own colours | Filament choice |

Edge sensors P1–P4 stay with their face 2 mm above the desk. They are 4 mm inductive sensors (§5), so raising them toward the wheel centre would put the desk out of range and the robot would see an edge everywhere.

The Fusion `robot` file is saved with these changes (2026-12-20).

### 14.0i Enclosure — v10 (2026-12-20)

Two-piece shell in lab white with teal inserts, held on by magnets (D29). It covers the boards on the upper deck and the gap between the decks; the arm, cameras, sensors, wheels and bumper stay outside.

| Print file (`cad/stl/`) | Qty | Size | Orientation on the bed | Supports |
|---|---|---|---|---|
| `enclosure_lid.stl` | 1 | 122 × 100 × 41 mm, ≈ 42 cm³ (≈ 54 g PETG) | Top face down | None (the windows open at the rim; the vent slots bridge 30–40 mm) |
| `enclosure_lid_grille_teal.stl` | 1 (teal) | 48 × 72 × 2 mm | Flange down | None |
| `enclosure_skirt_left.stl`, `enclosure_skirt_right.stl` | 1 each | 172 × 10 × 54 mm, ≈ 13 cm³ | Outer face down | None |
| `enclosure_skirt_front.stl`, `enclosure_skirt_rear.stl` | 1 each | 102 × 15 × 47 mm, ≈ 9 cm³ | Front face down (the corners and returns stand up) | None |
| `enclosure_louvre_left_teal.stl`, `enclosure_louvre_right_teal.stl` | 1 each (teal) | 84 × 3 × 34 mm | Flange down | None |

| Part | Detail |
|---|---|
| Lid | Sits on the upper deck from its rear edge to x = 22 mm, 1 mm in front of the UNO and 2 mm behind the base servo. 2 mm walls, rear corners R6 to match the deck, top edge R4, 160 mm above the desk: under the turntable (163 mm), and the arm never reaches behind x ≈ 32 mm (shoulder back at most 5°, base ±80°) |
| Lid openings | Rear window 45 × 18 mm (Pi USB-C power and micro-HDMI); right side windows for the Pi's USB + Ethernet (51 mm) and the UNO's USB (43 mm), so plugs and cables come straight out; 2 × 4 vent slots on the left; notch over the arm adapter's disc; 13 mm camera-cable notch at the front left. **Right-angle USB plugs** keep the cables tidy (the Pi's USB ports are 7 mm from the lid wall) |
| Grille | Teal press-fit insert over the Pi 5's fan, 8 slots, sits in a 1 mm rebate |
| Skirt | 1.8 mm panels between the decks: sides 0.4 mm outside the standoffs and 2.8 mm inside the tyres; front and rear wrap the deck's R6 corners and sit above the outrigger pads. The front panel stops above the lower deck's ultrasonic wall, so the HC-SR04 still sees through its holes |
| Louvres | Teal press-fit inserts in both side panels (5 slots, air for the bucks and the power bank) |
| Main switch | 12 mm hole in the front panel, right of the ultrasonic, for a panel-mount switch rated ≥ 5 A DC; it replaces the switch on the PD block (D29) |
| Fixing | 12 × N52 magnets 6 × 3 mm in the lid's 4 pads and the skirt's 8 top tabs, each over a 8 × 1 mm steel disc glued to the deck (lid: upper deck top; skirt: upper deck underside). Disc spots: lid (17.5, ±44.5), (−36, ±45.2); skirt sides (−82.5, ±45.3), (30, ±45.3); front (96.2, ±35); rear (−96.2, ±30) mm. Glue the discs with the parts in place so they line up. Polarity doesn't matter: each magnet meets a steel disc |
| Access | Lift the lid for the Pi and UNO; pull a skirt panel for the power bank (charge it through the front corner gap or by pulling the front panel) |
| Mass | ≈ 135 g with magnets. In the sim it slowed turns from 85 to 80°/s at `turn_speed` 172; now 180 (D30) |

**Hardware:** 12 × N52 disc magnets 6 × 3 mm; 12 × steel discs 8 × 1 mm (or M4 steel washers); a 12 mm panel-mount switch rated ≥ 5 A DC; cyanoacrylate or epoxy for the magnets and discs.

### 14.1 Problem found: the two rear 25GA-370 motors don't fit side by side — resolved by D19 (option C)

Each 25GA-370 sits coaxial with its wheel, so two of them back-to-back need ≈ 2 × 65 mm = 130 mm, but the
deck is only 100 mm wide (160 mm total width minus the wheels). v0 **staggers** them: left rear axle at −38 mm, right
rear at −66 mm. That works mechanically, but the left and right wheelbases differ (104 vs 132 mm).
Options, to decide once the motors are measured:

| Option | Effect |
|---|---|
| A. Keep the stagger | Simple; skid-steer still works, turning is slightly asymmetric |
| B. Widen the robot to ≈ 190 mm | Symmetric; breaks the 16 cm width target and the 26 cm turning circle |
| **C. Use 4 TT motors (buy 2 more) — chosen (D19)** | Symmetric, all motors identical (near-equal trims); TT motors are weaker but enough for ≈ 1.5 kg on a flat plate |
| D. Shorter 25GA motors (≤ 48 mm body + gearbox) | Symmetric if they exist in the needed ratio |

### 14.2 Measurements needed (all values in `DIM` are assumptions)

| Part | Needed |
|---|---|
| TT motor | Length, width, height, axle position, mounting-hole positions |
| TT wheels | Diameter, width (the 2 new motors should come with the same wheels) |
| Arm | Base footprint + mounting holes; length of each link (shoulder→elbow, elbow→wrist, wrist→gripper tip) |
| Bucks | Exact modules (size of the 8 A one) and the PD trigger board |
| Camera ribbon | OV5640 flex length (wrist camera reach) |
| Proximity sensors | Body length (thread + cable gland) |
| Pi 5 / UNO | Check 2 hole positions on each board against §14.0b |
| Base servo | Is it an MG996R standing in the kit's base, or does the kit have its own base plate? Body size + flange hole spacing |
| Camera board | GOOUUU board length × width |

### 14.3 Next

Measure the parts in 14.2, replace the assumptions in `DIM`, then detail the parts one at a time: ~~lower deck~~ (done, §14.0) →
~~upper deck~~ (done, §14.0b) → ~~arm adapter + wrist camera mount~~ (done, §14.0c) → ~~bumper~~ (done, §14.0d). All printable parts now exist on assumed sizes;
next is measuring (14.2) and re-running the script, then a test print of one motor bracket to check the fit.

## 15. Electronics — schematic and power & sensor board (step 5, 2026-12-19)

The whole robot is now drawn as one KiCad 10 schematic, generated from the tables in §10. A small custom board,
the **PSB (power & sensor board)**, replaces the loose fuse holder, terminal strip, GND star block, divider and sensor diodes.

![PSB front](cad/psb_top.png)
![PSB back](cad/psb_bottom.png)

### 15.1 Files (`electronics/`)

| File | What it is |
|---|---|
| `robot/robot.kicad_sch` + `robot_schematic.pdf` | Whole-robot schematic: power path, Pi 5, UNO + HW-130, PCA9685 + 4 servos, 4 motors, 5 proximity sensors, HC-SR04, RGB LED. Off-board parts are marked "not on board" |
| `robot/robot.kicad_pcb` | The PSB layout (2 layers, 59 × 48 mm, 1.6 mm) |
| `robot/psb_gerbers.zip` | **Order file**: Gerbers + drill files, upload as-is to JLCPCB / PCBWay / Aisler |
| `robot/psb_bom.csv` | PSB parts list (26 parts, all through-hole) |
| `robot/psb_assembly.pdf` | Front copper + part outlines with every reference, for soldering |
| `robot/erc.rpt`, `robot/drc.rpt` | Check reports: **ERC 0 errors 0 warnings; DRC 0 violations, 0 unconnected, matches the schematic** |
| `tools/gen_robot.py` | Rebuilds the schematic (`python3 electronics/tools/gen_robot.py`) |
| `tools/build_pcb.py` | Rebuilds, autoroutes (Freerouting 2.6.0) and pours the PSB; run with KiCad's own Python, see `electronics/README.md` |

### 15.2 What the PSB does

| Block | Parts | Notes |
|---|---|---|
| Input | J1 (20 V from PD trigger), F1 5 A slow-blow 5×20, J2 to the rocker switch | Fuse is before the switch, as in §10.1 |
| Bus filter | C1, C4 2 × 220 µF / 35 V | Replaces the single 470 µF: 8 mm caps fit the space behind the board |
| Power-on light | D6 green + R3 10 kΩ | About 2 mA |
| Buck outputs | J3 Buck1 (Pi), J4 Buck2 (servos), J5 Buck3 (motors) | +20 V and GND for each buck input |
| GND star | Back-side GND pour | Every return meets here; replaces the separate GND block |
| Battery sense | R1 47 kΩ / R2 10 kΩ + C2 100 nF | VSENSE to UNO A2 (20 V → 3.5 V) |
| Sensor inputs | J6–J10 (P1 FL, P2 FR, P3 RL, P4 RR, P5 column), each +20 V / GND / signal | D1–D5 1N5817 block 20 V from the UNO pins (§10.5) |
| To UNO | J11 1×8 header: D2, D9, D10, A3, A4, A2, GND, GND | Dupont jumpers to the UNO |

Copper: 1.5 mm tracks for the 20 V and GND paths plus a +20 V pour on the front and a GND pour on the back; 0.4 mm for signals; no vias.
Power terminals are 5.08 mm, sensor terminals 3.5 mm. Labels on the back of the board give the full wiring map.

### 15.3 Ordering (not done — your call)

Upload `psb_gerbers.zip`; defaults are fine: 2 layers, 1.6 mm FR-4, 1 oz copper, HASL, any colour, 5 pcs. Size 59 × 48 mm.
Buy the parts in `psb_bom.csv` (all common through-hole; terminals in MKDS 1,5 / PT 1,5 sizes or clones).

### 15.4 Still open

- **Mounting (provisional, corrected 2026-12-19):** upright behind the power bank does **not** fit (59 mm board vs 56 mm
  between the rear sensor bosses, and too tall under the upper deck). Instead it lies flat, parts up, on top of the power
  bank under the front half of the upper deck (x ≈ 16–64 mm), power terminals to the rear, held with hook-and-loop
  squares. Parts must stay ≤ 17 mm tall, and the arm adapter bolts become **M4 × 14** (not × 16) so their ends clear it.
- **PSB is demo-only for now (2026-12-19):** the prototype is wired without the PSB (loose parts, manual Appendix E3).
  The PSB and its holder are kept to show what a custom board would simplify. The holder was moved out of the `robot`
  design into its own Fusion file **"PSB holder (demo)"** (same project, with its 3 sketches and 18 `psbh_*`/`psb_*`
  parameters); `cad/stl/psb_holder.stl` stays for a demo print.
- **PSB holder (decided 2026-12-19, now in the separate "PSB holder (demo)" file):** a printed tray that sits
  on the power bank, moved **forward** so it clears the bank strap (strap crosses the bank top at x 9–31):
  - Holder x 31.7–84.5, y ±37.3; board in its pocket at x ≈ 34.1–82.1 (≈ 20 mm overhang past the bank front, above
    the PD trigger, 13.6 mm gap). Power terminals still to the rear, sensor terminals to the front.
  - Built from a front-view sketch ("Holder front profile") extruded back 52.8 mm: 2.5 mm base on the bank, 2 mm skirts
    reaching 10 mm down the bank sides (0.3 mm gap), board guide walls + end walls forming a pocket (0.4 mm gap), two
    6 mm × 3 mm standoffs under H1/H2 at x 66.1 with blind 2.6 mm pilots for M3 × 6 self-tapping screws.
  - All sizes are Fusion user parameters (`psbh_*`, `psb_*`, `bank_w`, `bank_top_z`); change them there.
  - Checks: no interference with any part; 18.3 mm from the board top to the upper deck underside; the arm adapter's
    M4 nuts are no longer above the board (so the J11 Dupont plug fits).
  - ~14 cm³ PETG; prints standing on its front face (the sketched profile on the bed, 52.8 mm tall), so the skirts
    and pocket need no supports; only the two small standoffs print sideways. Held on the bank by the skirts
    plus two hook-and-loop squares.
- Board was laid out from library footprints; check the bought terminal blocks and fuse holder match those footprints (pitch 5.08 / 3.5 / 22.5 mm) before ordering.

### 15.5 Assembly manual

**Quick picture manual (2026-12-21):** `docs/manual/quick/FEF-AI_4SD_Quick_Assembly.pdf`, built by `docs/manual/quick/build_quick_manual.py`. It covers the open-chassis build (flat plates in place of the printed decks), 12 one-page steps with arrows and colour-coded wires, and is current for the short arm (D43: 4 × MG996R on PCA9685 channels 0–3, no steel weight). The front-camera and sense-board spots are suggestions.

[`docs/manual/FEF-AI_4SD_Assembly_Manual.pdf`](manual/FEF-AI_4SD_Assembly_Manual.pdf) (20 pages): parts and tools,
mechanical steps, PSB soldering, every connection pin by pin with diagrams, wire list W1–W37, power-up and bring-up,
troubleshooting, and the no-PSB alternative. Rebuild with `docs/manual/build_manual.py` (needs reportlab, matplotlib,
pillow) whenever the design changes.
