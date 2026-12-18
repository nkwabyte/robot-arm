#!/usr/bin/env python3
"""Calibrate the camera -> floor transform (homography) for the IK pick loop, and check the arm geometry.

CAMERA (do this once, and again whenever the camera is moved):
  1. Put 4 or more small marks on the floor in front of the robot where the camera sees them, spread out
     (e.g. the corners of an A4 sheet). Measure each one in cm in the ROBOT frame:
     x = to the right of the base axis, y = forward from the base axis.
  2. python tools/calibrate_ik.py
     A window shows the camera picture: click each mark and type its x y in the terminal.
     No screen on the Pi? python tools/calibrate_ik.py --headless saves data/ik_calib.jpg; open it on a PC,
     read each mark's pixel position, and type "px py x y" for each mark.
  The result goes to data/ik_homography.json with the largest error in cm (aim for under 1 cm).

ARM CHECK (after measuring arm.ik link lengths and servo offsets in config.json):
  python tools/calibrate_ik.py --check 0 20 3
  moves the gripper point to x=0, y=20, z=3 cm (hovering 6 cm above first). Put a coin there: it should sit
  between the fingertips. If it misses, adjust offsets / lengths and repeat.
"""
import argparse
import sys
import time
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from main.hardware.ik import ArmIK, PixelToWorld, Unreachable, ik_config  # noqa: E402
from main.core.settings import load_config, resolve  # noqa: E402


def make_arm(cfg):
    from main.hardware.arm import ArmController
    from main.hardware.pca9685 import PCA9685
    p = cfg["pca9685"]
    arm = ArmController(cfg, PCA9685(p["i2c_bus"], p["address"], p["frequency_hz"], p["min_us"], p["max_us"]))
    arm.start()
    return arm


def grab(cfg):
    from main.vision import CameraSource
    cam = CameraSource(cfg)
    frame = None
    for _ in range(10):                      # let exposure settle
        ok, f = cam.read()
        if ok:
            frame = f
        time.sleep(0.05)
    cam.release()
    if frame is None:
        sys.exit("no camera frame")
    return frame


def calibrate(cfg, headless):
    k = ik_config(cfg)
    if k["camera_on_arm"]:
        arm = make_arm(cfg)
        arm.move_to(dict(zip(("base", "shoulder", "elbow", "gripper"), k["look_pose"])))
        time.sleep(0.5)
    frame = grab(cfg)
    pixels, world = [], []
    if headless:
        out = resolve(cfg, "data/ik_calib.jpg")
        out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), frame)
        print(f"Saved {out}. For each floor mark type: px py x_cm y_cm   (empty line to finish)")
        while True:
            line = input("> ").strip()
            if not line:
                break
            px, py, x, y = map(float, line.split())
            pixels.append([px, py])
            world.append([x, y])
    else:
        clicks = []
        cv2.namedWindow("calibrate")
        cv2.setMouseCallback("calibrate", lambda e, x, y, *_: clicks.append((x, y)) if e == cv2.EVENT_LBUTTONDOWN else None)
        print("Click a floor mark, then type its x y (cm) here. Press q in the window when done.")
        while True:
            view = frame.copy()
            for i, (px, py) in enumerate(pixels):
                cv2.circle(view, (int(px), int(py)), 6, (0, 0, 255), 2)
                cv2.putText(view, f"{world[i][0]:.0f},{world[i][1]:.0f}", (int(px) + 8, int(py)), 0, 0.5, (0, 0, 255), 1)
            cv2.imshow("calibrate", view)
            if (cv2.waitKey(30) & 0xFF) == ord("q"):
                break
            if clicks:
                px, py = clicks.pop(0)
                x, y = map(float, input(f"pixel ({px}, {py}) -> x y in cm: ").split())
                pixels.append([float(px), float(py)])
                world.append([x, y])
        cv2.destroyAllWindows()
    p2w = PixelToWorld.fit(pixels, world)
    path = resolve(cfg, k["calibration_file"])
    p2w.save(path, pixels, world, k["look_pose"] if k["camera_on_arm"] else None)
    print(f"Saved {path}; largest error {p2w.error_cm(pixels, world):.2f} cm over {len(pixels)} points")


def check(cfg, x, y, z):
    ik = ArmIK(cfg)
    k = ik.k
    try:
        hover = ik.inverse(x, y, z + k["approach_dz_cm"], cfg["arm"]["gripper_open"])
        reach = ik.inverse(x, y, z, cfg["arm"]["gripper_open"])
    except Unreachable as exc:
        sys.exit(f"Unreachable: {exc}")
    print("hover", hover, "\nreach", reach, "\nforward check:", tuple(round(v, 1) for v in ik.forward(reach)))
    arm = make_arm(cfg)
    arm.move_to(hover)
    arm.move_to(reach)
    input("Is the target between the fingertips? Enter to go home.")
    arm.move_to(hover)
    arm.pose("home")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config")
    ap.add_argument("--headless", action="store_true", help="no screen: save a picture and type pixel positions")
    ap.add_argument("--check", nargs=3, type=float, metavar=("X", "Y", "Z"), help="move the gripper to x y z cm")
    a = ap.parse_args()
    cfg = load_config(a.config)
    if a.check:
        check(cfg, *a.check)
    else:
        calibrate(cfg, a.headless)
