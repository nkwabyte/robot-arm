# Arduino UNO & Motor Shield Reference

Firmware source: [`arduino/robot/robot.ino`](robot/robot.ino) (`FW_NAME = "robot 2.1"`). Build wiring & decisions: [`docs/HARDWARE_BUILD.md`](../docs/HARDWARE_BUILD.md).

> **Sketch Folder Rule:** Arduino IDE and `arduino-cli` require the `.ino` filename to match its parent folder (`arduino/robot/robot.ino`).

---

## 1. Hardware & Power Architecture

* **MCU Board:** Arduino UNO (ATmega328P) connected to the Raspberry Pi 5 over USB serial (`/dev/ttyACM0` or `/dev/ttyUSB0`, `115200` baud, `8N1`).
* **Motor Driver Shield:** **HW-130 V0.0.4** L293D Motor Shield (Adafruit Motor Shield V1 compatible).
  * Required Arduino library: **Adafruit Motor Shield library** (`AFMotor.h` / *"Adafruit Motor Shield V1"*).
  * Drives 4 DC chassis motors (`M1`–`M4`) using differential skid-steer PWM (`-255..255`).
  * Left/right assignment (`MAP`) and per-motor PWM trim (`TRIM`) are pushed dynamically by the Pi at start-up from `config.json -> motors`, so polarity swaps and mixed-motor speed balancing need no re-flashing.
* **Drive Motor Power (`EXT_PWR`):** Supplied from the 2S 18650 battery pack (`7.4 V` nominal, `8.4 V` max).
  * **PWR Jumper Rule:** Remove the `PWR` jumper on the HW-130 shield when powering UNO logic over USB from the Raspberry Pi, or keep it installed only when feeding UNO `Vin` directly from the motor pack. Always maintain a **common GND** across battery, UNO, shield, and Pi.
* **Arm Servos (Important Separation):** The 4-DOF MG996R arm servos (`base`, `shoulder`, `elbow`, `gripper`) are **NOT** connected to the Arduino. They are driven directly by the Raspberry Pi over I2C (`bus 1`, `0x40`) via the **PCA9685** 16-channel PWM board powered from a dedicated **5–6 V (≥ 5 A)** buck/UBEC regulator.

---

## 2. Pinout & Available Expansion

Because the L293D shield uses two 74HC595 shift-register outputs + 4 PWM channels across the digital header, all active robot sensors live on the analog header:

| Pin | Role | Direction / Signal | Notes |
|---|---|---|---|
| `D0 / D1` | USB UART (`RX / TX`) | Serial (`115200` baud) | Reserved for Pi ↔ UNO JSON protocol |
| `D3, D5, D6, D11` | L293D PWM | Output (`M1`–`M4` speed) | Reserved by `AFMotor` |
| `D4, D7, D8, D12` | 74HC595 Latch/Clk/En/Data | Output (`M1`–`M4` dir) | Reserved by `AFMotor` |
| `A0` (`TRIG_PIN`) | HC-SR04 Ultrasonic `TRIG` | Digital Output | Non-blocking `10 µs` trigger pulse every `30 ms` |
| `A1` (`ECHO_PIN`) | HC-SR04 Ultrasonic `ECHO` | Digital Input (`PCINT9`) | Pin Change Interrupt (`PC1`) measures echo duration with zero CPU stall (`15 ms` timeout) |
| `A2` (`BATT_PIN`) | **20 V supply sense** | Analog Input (`0..1023`) | `47 kΩ` (20 V bus→`A2`) + `10 kΩ` (`A2`→`GND`), ratio `5.7` (≈ 3.5 V at 20 V); 8-sample EMA every `50 ms`. ⚠️ The old `20 kΩ / 10 kΩ` battery divider must NOT be used on the 20 V bus (≈ 6.7 V on `A2`) |
| `D2` | P1 proximity, front-left edge | Input `INPUT_PULLUP` via diode | LOW = metal (table), HIGH = edge / broken wire |
| `D9` | P2 proximity, front-right edge | Input `INPUT_PULLUP` via diode | Signal pin of `SERVO_2` header (servos are on the PCA9685) |
| `D10` | P3 proximity, rear-left edge | Input `INPUT_PULLUP` via diode | Signal pin of `SERVO_1` header |
| `A3` | P4 proximity, rear-right edge | Input `INPUT_PULLUP` via diode | |
| `A4` | P5 proximity, front column contact | Input `INPUT_PULLUP` via diode | LOW = touching the steel column |
| `D13, A5` | Spare | Unused | |

---

## 3. Serial Protocol (`115200` baud)

All commands are uppercase ASCII terminated with `\n` (or `\r`). `lineBuf` capacity is **63 characters** (`sizeof(lineBuf) - 1`); overlong lines emit `TOO_LONG` once and cleanly discard trailing characters until `\n`. Replies are single-line JSON objects handled by `main/serial_link.py` (`ArduinoLink`).

### Commands (Pi → Arduino)

| Command | Acknowledgement | Notes / Constraints |
|---|---|---|
| `PING` | `{"ack":"PING","ok":true}` | Startup link verification (`ArduinoLink.__init__`) |
| `STATUS?` | `{"type":"status","fw":"robot 2.1","dist_cm":...,"batt_adc":...,"estop":...,"moving":...,"left":...,"right":...,"limit_cm":...,"prox":...,"prox_en":...,"up_ms":...}` | Polled every `0.2 s` (`5 Hz`); `batt_adc` is EMA-filtered; `dist_cm` is `null` when out of range; `prox` = debounced bits with metal detected, `prox_en` = enabled mask |
| `DRV <l> <r> <ms>` | `{"ack":"DRV","ok":true}` | `l`, `r` clamped `-255..255`; `ms` clamped `0..2000`. Slew-ramped (`RAMP_DELTA = 30 / 10 ms`) to avoid tipping vials. Refused if `estopLatched` (`"ESTOP"`), bad args (`"BAD_ARGS"`), forward/arcing into `obstacleAhead()` (`"OBSTACLE"`), toward a table edge (`"EDGE"`), or forward while the column sensor is touching (`"CONTACT"`) |
| `MAP <m1> <m2> <m3> <m4>` | `{"ack":"MAP","ok":true}` | Assigns side & inversion per motor (`L`, `L-`, `R`, `R-`; default `L L R R`). Calls `stopMotors()` |
| `TRIM <t1> <t2> <t3> <t4>` | `{"ack":"TRIM","ok":true}` | Per-motor PWM trim factor (`0.50..1.25` scale or `50..125` %) to match mixed front/rear motors |
| `MOT <n> <speed> <ms>` | `{"ack":"MOT","ok":true}` | Spins raw motor `n` (`1..4`, bypassing `MAP`/ramp) at `-255..255` for `0..2000 ms` (used by `tools/wiring_test.py`) |
| `PRX <mask>` | `{"ack":"PRX","ok":true}` | **v2.1.** Enables proximity sensors: bit0 FL, bit1 FR, bit2 RL, bit3 RR, bit4 COL (`0..31`). **Boot default `0` (all ignored)**; the Pi sends the mask from `config.json → proximity` at start-up and after every `BOOT` |
| `LIM <cm>` | `{"ack":"LIM","ok":true}` | Validated with `strtod`; forward obstacle limit clamped between `5.0` and `60.0 cm` |
| `STOP` | `{"ack":"STOP","ok":true}` | Immediately zeroes PWM; emits `MOVE_DONE` (`"stopped"`) if a move was active |
| `ESTOP` | `{"ack":"ESTOP","ok":true}` | Immediately zeroes PWM, latches `estopLatched = true`, emits `MOVE_DONE` (`"estop"`) if moving |
| `CLEAR` | `{"ack":"CLEAR","ok":true}` | Clears the `ESTOP` latch (`estopLatched = false`) |

### Asynchronous Events & Errors (Arduino → Pi)

* **Startup banner:** `{"event":"BOOT","fw":"robot 2.1"}` (`ArduinoLink` automatically re-syncs saved `MAP`, `TRIM`, `LIM` and `PRX` on reconnect or `BOOT`)
* **Move finished:** `{"event":"MOVE_DONE","reason":"time" | "stopped" | "estop" | "comm_timeout"}`
* **Mid-move obstacle abort:** `{"event":"OBSTACLE","dist_cm":8.1}` (instant `stopMotors()`, bypasses ramp)
* **Mid-move table edge / column contact (v2.1):** `{"event":"EDGE","prox":13}` / `{"event":"CONTACT","prox":31}` (instant stop, bypasses ramp)
* **Error codes (`"ok":false,"err":...`):** `"BAD_ARGS"`, `"ESTOP"`, `"OBSTACLE"`, `"EDGE"`, `"CONTACT"`, `"TOO_LONG"` (line `>= 64` chars), `"UNKNOWN_COMMAND"`

---

## 4. Built-in Firmware Safety Constants (`robot.ino`)

| Constant / Mechanism | Value | Behaviour |
|---|---|---|
| `HARD_MIN_CM` | `5.0 cm` | Lower bound for `activeLimit()`, even if Pi sends smaller `LIM` |
| `MAX_LIMIT_CM` | `60.0 cm` | Upper clamp for `LIM <cm>` |
| `MAX_MOVE_MS` | `2000 ms` | Every `DRV` / `MOT` pulse self-terminates on timeout |
| `COMM_TIMEOUT_MS` | `3000 ms` | Stops motors with `comm_timeout` if no valid line arrives while `moving` |
| `DIST_PERIOD_MS` / `SONAR_TIMEOUT_MS` | `30 ms` / `15 ms` | Non-blocking `PCINT9` HC-SR04 sampling (~`90 ms` 3-sample median latency); single `-1` dropouts mapped to `400.0` |
| `RAMP_STEP_MS` / `RAMP_DELTA` | `10 ms` / `30` | Smooth acceleration for `DRV` (~`70 ms` `0->200` PWM); bypassed on `STOP`, `ESTOP`, and `OBSTACLE` |
| AVR Hardware Watchdog | `WDTO_2S` (`2 s`) | Resets UNO cleanly (`stopMotors()` in `setup()`) if the loop locks up; Pi `ArduinoLink` auto-resyncs on `BOOT` |
| Latched E-Stop | `estopLatched` | Blocks all `DRV` and `MOT` commands until `CLEAR` |
| Proximity debounce | `2 ms` × `3` samples | ~`6 ms` to accept a new sensor state |
| Edge rules (v2.1) | `proxBlocks()` | Front edge (FL/FR) or column contact → no forward; rear edge (RL/RR) → no reverse; any edge → no pivot. `MOT` (wheels-lifted wiring test) ignores the sensors |

---

## 5. Flashing, Smoke Test & Wiring Calibration

### Option A — Arduino IDE
1. Open Arduino IDE → **Sketch > Include Library > Manage Libraries…** and install **Adafruit Motor Shield library** (`AFMotor.h`, V1).
2. Open [`arduino/robot/robot.ino`](robot/robot.ino), select **Board: Arduino Uno** and the UNO serial port (`/dev/ttyACM0` or `/dev/cu.usbmodem*`).
3. Click **Upload**.

### Option B — `arduino-cli` (from Raspberry Pi or Mac)
```bash
arduino-cli lib install "Adafruit Motor Shield library"
arduino-cli compile --fqbn arduino:avr:uno arduino/robot
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno arduino/robot
```

### Serial Smoke Test (`115200` baud, Newline `\n`)
```text
PING                    -> {"ack":"PING","ok":true}
STATUS?                 -> {"type":"status","fw":"robot 2.1","dist_cm":...,"estop":false,...,"prox":...,"prox_en":0,...}
TRIM 0.85 0.85 1.0 1.0  -> {"ack":"TRIM","ok":true}
MOT 1 120 400           -> spins M1 briefly (wheels off the ground)
ESTOP                   -> latches ESTOP (next DRV returns "err":"ESTOP")
CLEAR                   -> releases latch
```

### Motor Polarity Mapping
Stop the main robot daemon first so `/dev/ttyACM0` is free, lift all 4 wheels off the ground, and run:
```bash
.venv/bin/python tools/wiring_test.py
```
This spins `M1`–`M4` one by one and saves `"motors": {"map": [...]}` into `config.json`. Adjust `"motors": {"trim": [...]}` in `config.json` (`0.50..1.25`) if front/rear motors spin at different speeds.

---

## 6. Wokwi Virtual Simulation (`arduino/robot/`)

Because Wokwi has no native graphical L293D shield widget, [`diagram.json`](robot/diagram.json) models the **exact HW-130 / `AFMotor.h` electrical signals** with built-in parts:
* **74HC595 Direction Shift Register (`sr1`):** `DS -> D8`, `SHCP -> D4`, `STCP -> D12`, `OE -> D7`.
* **M1–M4 Indicator Bank (`m1..m4`):** Green (`FWD`), Red (`REV`), and Yellow (`PWM`) LEDs + `220 Ω` resistors wired to exact `AFMotor` bits (`Q0..Q7`) and PWM pins (`D11, D3, D5, D6`).
* **HC-SR04 Ultrasonic (`sonar`):** `TRIG -> A0`, `ECHO -> A1` (`PCINT9`), letting you drag obstacle distance live and watch `OBSTACLE` triggers below `10 cm`.
* **Battery Potentiometer (`batt_pot`):** `SIG -> A2` to simulate voltage sag into the EMA filter.

### Option A — Wokwi Web (`wokwi.com`)
1. Open [wokwi.com](https://wokwi.com) → **New Project > Arduino Uno**.
2. Paste [`robot.ino`](robot/robot.ino), replace `diagram.json` with [`diagram.json`](robot/diagram.json), and add `Adafruit Motor Shield library` in Library Manager (or copy [`libraries.txt`](robot/libraries.txt)).
3. Click **Start Simulation** and test commands (`PING`, `STATUS?`, `DRV 150 150 1000`, `TRIM 0.85 0.85 1.0 1.0`, `ESTOP`, `CLEAR`) in the Serial Monitor.

### Option B — VS Code Extension / `wokwi-cli` + Python Bridge (`RFC2217`)
1. Compile the firmware with `arduino-cli` (`arduino/robot/build/` is gitignored):
   ```bash
   arduino-cli lib install "Adafruit Motor Shield library"
   arduino-cli compile --fqbn arduino:avr:uno --output-dir arduino/robot/build arduino/robot
   ```
2. Start the simulation using the Wokwi VS Code extension (reads [`wokwi.toml`](robot/wokwi.toml), exposing `rfc2217://localhost:4000`) or run the automated smoke test with `wokwi-cli`:
   ```bash
   wokwi-cli arduino/robot --scenario arduino/robot/wokwi_test.yaml
   ```
3. Bridge the Python stack directly to the virtual Arduino UNO (with `pyserial` installed):
   ```bash
   .venv/bin/python tools/wiring_test.py --port rfc2217://localhost:4000
   ```
   Or set `"serial": {"port": "rfc2217://localhost:4000"}` in `config.json` to drive the Wokwi UNO from `run.py` + the web dashboard.

---

## 7. Troubleshooting

| Symptom | Likely Cause | Fix |
|---|---|---|
| `/dev/ttyACM0` permission denied on Pi | User lacks serial group | Run `sudo usermod -aG dialout "$USER"` and re-login (or run `./scripts/setup_pi.sh`) |
| First `PING` fails right after USB open | Arduino UNO auto-resets via DTR (~`2 s` bootloader delay) | `ArduinoLink` sleeps `2.0 s` on connect; close other Serial Monitors holding the port |
| Battery locks out robot on bench (`low_battery`) | `A2` floating / unwired | Wire the `47 kΩ / 10 kΩ` supply divider to `A2`, or set `"battery": {"enabled": false}` in `config.json` for bench tests |
| Every `DRV` refused with `EDGE` | Sensors enabled but not seeing metal (wheels lifted, sensors unwired, or mounted too high) | For wheels-lifted bench tests set `"proximity": {"enabled": false}`; otherwise check wiring and mounting height (`docs/HARDWARE_BUILD.md` §5) |
| Forward drives backward / pulls to one side | Mixed polarity or unequal motor speeds | Re-run `tools/wiring_test.py`, then tune `"motors": {"trim": [t1, t2, t3, t4]}` in `config.json` |
| Random UNO resets when driving all 4 motors | Brownout on shared USB/5 V rail | Power HW-130 `EXT_PWR` strictly from battery pack, remove `PWR` jumper when USB-powered |
