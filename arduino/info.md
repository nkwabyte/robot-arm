# Arduino UNO & Motor Shield Reference

Firmware source: [`fef4sd_robot.ino`](fef4sd_robot/fef4sd_robot.ino) (`FW_NAME = "fef4sd-robot 1.1"`).

## Hardware Setup

* **Board:** Arduino UNO (ATmega328P) connected to the Raspberry Pi 5 over USB (`/dev/ttyACM0`, `115200` baud).
* **Motor Driver:** **HW-130 V0.0.4** L293D Motor Shield (Adafruit Motor Shield V1 compatible).
  * Required Arduino IDE library: **Adafruit Motor Shield library** (`AFMotor.h` / *"Adafruit Motor Shield V1"*).
  * Shield digital pins reserved for the 74HC595 shift register & PWM channels: **`D3, D4, D5, D6, D7, D8, D11, D12`**.
  * **Motors (`M1`–`M4`):** 4WD differential drive chassis (currently mixed front yellow TT geared motors + rear cylindrical metal-geared motors). Individual side/polarity is configured at runtime via `MAP` from `config.json` -> `motors.map`.
  * **Motor Power (`EXT_PWR`):** Supplied from the 2S 18650 battery pack (`7.4 V` nominal / `8.4 V` max). Keep the `PWR` jumper installed only if sharing motor power with the UNO Vin regulator, or remove it when powering UNO logic over USB from the Pi.
* **Arm Servos:** **NOT connected to the Arduino.** The 4-DOF MG996R arm servos are driven directly by the Raspberry Pi over I2C via the **PCA9685** 16-channel PWM board (`0x40`).

## Sensor & Pin Mapping

Because the L293D shield occupies most digital pins, sensors use the analog header:

| Signal | Arduino Pin | Notes |
|---|---|---|
| Ultrasonic `TRIG` | `A0` | HC-SR04 trigger pulse (`10 µs`) |
| Ultrasonic `ECHO` | `A1` | HC-SR04 echo (`20,000 µs` timeout ≈ `3.4 m` max) |
| Battery Sense | `A2` | Voltage divider (`20 kΩ` top / `10 kΩ` to GND = ratio `3.0`); keep `A2 ≤ 5 V` |
| USB Serial | `RX/TX` (USB) | `115200` baud, `\n`-terminated ASCII commands, JSON replies |

## Serial Protocol (`115200` baud)

| Pi → Arduino | Arduino → Pi (JSON) | Description |
|---|---|---|
| `PING` | `{"ack":"PING","ok":true}` | Handshake on connect |
| `STATUS?` | `{"type":"status","dist_cm":...,"batt_adc":...,"estop":...,"moving":...,"left":...,"right":...,"limit_cm":...,"up_ms":...}` | Polled every `0.2 s` by `ArduinoLink` |
| `DRV <l> <r> <ms>` | `{"ack":"DRV","ok":true}` → `{"event":"MOVE_DONE","reason":"time"}` or `{"event":"OBSTACLE","dist_cm":...}` | Left/right PWM (`-255..255`), duration (`0..2000 ms`) |
| `MAP <m1> <m2> <m3> <m4>` | `{"ack":"MAP","ok":true}` | Assigns side & polarity per motor (`L`, `L-`, `R`, `R-`; default `L L R R`) |
| `MOT <n> <speed> <ms>` | `{"ack":"MOT","ok":true}` | Spins one raw motor `1..4` (used by `tools/wiring_test.py`) |
| `LIM <cm>` | `{"ack":"LIM","ok":true}` | Sets forward obstacle stop threshold (clamped to `5.0..60.0 cm`) |
| `STOP` | `{"ack":"STOP","ok":true}` | Immediately releases all 4 motors |
| `ESTOP` | `{"ack":"ESTOP","ok":true}` | Stops motors and latches emergency stop |
| `CLEAR` | `{"ack":"CLEAR","ok":true}` | Clears the E-stop latch |

## Built-in Firmware Safety Limits

* **Hard move timeout:** `MAX_MOVE_MS = 2000 ms` — every drive pulse terminates automatically.
* **Comms watchdog:** `COMM_TIMEOUT_MS = 3000 ms` — stops motors with `comm_timeout` if no serial line arrives while moving.
* **Ultrasonic obstacle floor:** `HARD_MIN_CM = 5.0 cm` — blocks or aborts forward motion (`l > 0 && r > 0`) if `distFiltered < activeLimit()`.
* **Sonar sampling:** `DIST_PERIOD_MS = 60 ms`, filtered via a 3-sample median (`distFiltered`), treating missed echoes (`-1`) as far (`400.0`) so single dropouts do not false-trigger.
* **Latched E-stop:** `ESTOP` rejects `DRV` and `MOT` until `CLEAR` is received.

## Flashing & Wiring Calibration

1. Install **Adafruit Motor Shield V1** (`AFMotor.h`) in the Arduino IDE.
2. Open [`fef4sd_robot.ino`](fef4sd_robot/fef4sd_robot.ino), select **Arduino Uno**, and upload.
3. Lift the robot so all four wheels are off the ground and run:
   ```bash
   python tools/wiring_test.py
   ```
   This spins `M1`–`M4` individually and writes the verified `"motors": {"map": [...]}` array into `config.json`.
