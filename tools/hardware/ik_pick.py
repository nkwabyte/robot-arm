#!/usr/bin/env python3
"""Pick-and-place loop with a fixed camera and inverse kinematics (the robot does not drive):

    loop:
      frame  = camera.read()
      px, py = detect_object(frame)          # bottle label (black ink on white)
      x, y   = pixel_to_world(px, py)        # homography from tools/calibrate_ik.py
      angles = inverse_kinematics(x, y, z)   # main/ik.py
      move_arm(angles); close_gripper()
      move_arm(drop_location); open_gripper()

  python tools/ik_pick.py --dry-run      # detect + compute angles, print them, do not move the arm
  python tools/ik_pick.py --once         # one pick and drop
  python tools/ik_pick.py                # repeat until Ctrl+C (pauses when nothing is seen)

Safety: every angle is clamped to arm.limits by ArmController and IK refuses points outside them; the arm
hovers approach_dz_cm above the object before going down; Ctrl+C stops the arm where it is. Keep hands clear.
Stop the main robot program first (python run.py), because only one program may use the camera and the arm.
"""
import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from main.hardware.ik import ArmIK, PixelToWorld, Unreachable, detect_object  # noqa: E402
from main.core.settings import load_config, resolve  # noqa: E402

JOINTS = ("base", "shoulder", "elbow", "gripper")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--once", action="store_true")
    a = ap.parse_args()

    cfg = load_config(a.config)
    ik = ArmIK(cfg)
    k = ik.k
    p2w, info = PixelToWorld.load(resolve(cfg, k["calibration_file"]))
    print(f"calibration: {len(info['pixels'])} points, max error {info['max_error_cm']} cm")
    if k["camera_on_arm"] and info.get("look_pose") != k["look_pose"]:
        sys.exit("look_pose changed since calibration - run tools/calibrate_ik.py again")

    from main.vision import CameraSource
    cam = CameraSource(cfg)
    arm = None
    if not a.dry_run:
        from main.hardware.arm import ArmController
        from main.hardware.pca9685 import PCA9685
        p = cfg["pca9685"]
        arm = ArmController(cfg, PCA9685(p["i2c_bus"], p["address"], p["frequency_hz"], p["min_us"], p["max_us"]))
        arm.start()
        arm.pose("home")
    g_open, g_closed = cfg["arm"]["gripper_open"], cfg["arm"]["gripper_closed"]
    look = dict(zip(JOINTS, k["look_pose"]))

    def drop_target():
        d = k["drop_pose"]
        if isinstance(d, str):
            return dict(zip(JOINTS, cfg["arm"]["poses"][d][:3] + [g_closed]))
        return ik.inverse(d[0], d[1], d[2], g_closed)

    try:
        while True:
            if arm is not None and k["camera_on_arm"]:
                arm.move_to(look)
                time.sleep(0.4)                        # let the picture settle after the move
            frame = None
            for _ in range(3):                         # flush stale buffered frames
                ok, f = cam.read()
                frame = f if ok else frame
            if frame is None:
                print("no camera frame")
                time.sleep(1)
                continue
            px_py = detect_object(frame)
            if px_py is None:
                if a.once:
                    sys.exit("nothing detected")
                time.sleep(0.5)
                continue
            x, y = p2w.map(*px_py)
            z = k["grasp_z_cm"]
            try:
                hover = ik.inverse(x, y, z + k["approach_dz_cm"], g_open)
                reach = ik.inverse(x, y, z, g_open)
            except Unreachable as exc:
                print(f"object at pixel ({px_py[0]:.0f}, {px_py[1]:.0f}) = ({x:.1f}, {y:.1f}) cm: {exc}")
                if a.once:
                    sys.exit(1)
                time.sleep(1)
                continue
            print(f"object at pixel ({px_py[0]:.0f}, {px_py[1]:.0f}) -> ({x:.1f}, {y:.1f}, {z:.1f}) cm -> {reach}")
            if a.dry_run:
                if a.once:
                    break
                time.sleep(1)
                continue
            arm.move_to(hover)                         # above the object, gripper open
            arm.move_to(reach)                         # down
            arm.close_gripper()
            time.sleep(0.3)
            arm.move_to(dict(hover, gripper=g_closed)) # lift
            arm.move_to(drop_target())                 # carry to the drop location
            arm.open_gripper()
            time.sleep(0.3)
            arm.pose("home")
            if a.once:
                break
    except KeyboardInterrupt:
        print("\nstopped")
        if arm is not None:
            arm.hold()
    finally:
        cam.release()


if __name__ == "__main__":
    main()
