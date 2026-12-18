#!/usr/bin/env python3
"""Guided wiring test for the four drive motors - fixes "forward goes backward" and "the robot can't turn".

    python tools/wiring_test.py              # robot program must NOT be running (it uses the serial port)
    python tools/wiring_test.py --port /dev/ttyUSB0

Needs firmware fef4sd-robot 1.1+ (arduino/robot/robot.ino) on the Arduino.

1. Lift the robot so the wheels are OFF the ground.
2. Each motor (M1..M4) spins alone for a moment. For each one, say which wheel turned
   (front-left / front-right / rear-left / rear-right) and whether it turned FORWARD or BACKWARD.
3. The tool works out the wiring map, checks it (all wheels forward, spin left, spin right)
   and saves it in config.json -> "motors": {"map": [...]}.  No re-wiring and no re-flashing needed.
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from main.hardware.serial_link import ArduinoLink, LinkError  # noqa: E402
from main.core.settings import CONFIG_PATH, load_config  # noqa: E402

WHEELS = {"fl": ("L", "front-left"), "rl": ("L", "rear-left"), "fr": ("R", "front-right"), "rr": ("R", "rear-right")}


def ask(prompt, allowed):
    while True:
        a = input(f"{prompt} [{'/'.join(allowed)}]: ").strip().lower()
        if a in allowed:
            return a
        print("  please type one of:", ", ".join(allowed))


def spin(link, n, speed, ms):
    if not link.test_motor(n, speed, ms):
        raise LinkError(f"Arduino refused MOT {n}")
    time.sleep(ms / 1000.0 + 0.4)


def drive(link, left, right, ms):
    link.drive(left, right, ms)
    time.sleep(0.4)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: from config.json)")
    ap.add_argument("--speed", type=int, default=170, help="test PWM 0..255 (default 170)")
    args = ap.parse_args()
    cfg = load_config()
    port = args.port or cfg["serial"]["port"]

    print(__doc__.split("1. ")[0])
    input("Wheels OFF the ground?  Press Enter to start...")
    link = ArduinoLink(port, cfg["serial"]["baud"], cfg["serial"]["timeout_s"])
    try:
        link.clear_estop()
    except LinkError:
        pass

    tokens, seen = [], {}
    for n in range(1, 5):
        while True:
            print(f"\n>>> Motor M{n} spins now ...")
            spin(link, n, args.speed, 1200)
            w = ask(f"Which wheel turned? (fl=front-left, fr=front-right, rl=rear-left, rr=rear-right, "
                    f"a=again, none)", ["fl", "fr", "rl", "rr", "a", "none"])
            if w == "a":
                continue
            break
        if w == "none":
            print(f"  M{n} did not turn: check its two wires on the M{n} terminal, the shield's motor power "
                  "jumper/battery, and the motor itself. Run this test again afterwards.")
            link.close()
            sys.exit(1)
        d = ask("Did it turn FORWARD (as if driving the robot forward) or BACKWARD?", ["f", "b"])
        side, name = WHEELS[w]
        if w in seen:
            print(f"  WARNING: {name} was already given for M{seen[w]}. Two motors on one wheel is not possible -"
                  " please re-check.")
        seen[w] = n
        tokens.append(side + ("-" if d == "b" else ""))
        print(f"  M{n} = {name}, {'forward' if d == 'f' else 'BACKWARD'}  ->  {tokens[-1]}")

    if sorted(t[0] for t in tokens) != ["L", "L", "R", "R"]:
        print(f"\nThe answers give {tokens}: that is not two left and two right motors. Please run the test again.")
        link.close()
        sys.exit(1)

    print(f"\nWiring map: {' '.join(tokens)}   (M1 M2 M3 M4)")
    link.set_motor_map(tokens)
    ok = True
    print("\nCheck 1: ALL FOUR wheels should turn FORWARD.")
    drive(link, args.speed, args.speed, 1200)
    ok &= ask("Did all four turn forward?", ["y", "n"]) == "y"
    print("\nCheck 2: SPIN LEFT - left wheels BACKWARD, right wheels FORWARD.")
    drive(link, -args.speed, args.speed, 1200)
    ok &= ask("Correct?", ["y", "n"]) == "y"
    print("\nCheck 3: SPIN RIGHT - left wheels FORWARD, right wheels BACKWARD.")
    drive(link, args.speed, -args.speed, 1200)
    ok &= ask("Correct?", ["y", "n"]) == "y"
    link.close()

    if not ok:
        print("\nA check failed, so nothing was saved. Run the test again and watch each wheel closely.")
        sys.exit(1)
    data = json.loads(Path(CONFIG_PATH).read_text(encoding="utf-8"))
    data.setdefault("motors", {})["map"] = tokens
    Path(CONFIG_PATH).write_text(json.dumps(data, indent=2), encoding="utf-8")
    print(f"\nSaved to {CONFIG_PATH}:  \"motors\": {{\"map\": {json.dumps(tokens)}}}")
    print("Now put the robot on the floor and try forward / back / left / right from the web page.")
    print("If it turns noticeably more or less than asked, re-measure drive.turn_deg_per_s.")


if __name__ == "__main__":
    main()
