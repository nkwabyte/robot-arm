"""Inverse kinematics, camera homography and detection for tools/ik_pick.py."""
import glob
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from main.hardware.ik import ArmIK, PixelToWorld, Unreachable, detect_object  # noqa: E402
from main.core.settings import load_config  # noqa: E402


@pytest.fixture
def ik():
    return ArmIK(load_config())


@pytest.mark.parametrize("pt", [(0, 18, 3), (6, 16, 3), (-5, 20, 5), (0, 14, 8), (8, 12, 2)])
def test_ik_then_fk_returns_the_target(ik, pt):
    a = ik.inverse(*pt)
    assert all(abs(u - v) < 0.3 for u, v in zip(ik.forward(a), pt)), (pt, a, ik.forward(a))


def test_base_turns_toward_the_object(ik):
    assert ik.inverse(0, 18, 3)["base"] == pytest.approx(90, abs=0.1)
    assert ik.inverse(5, 18, 3)["base"] > 90 > ik.inverse(-5, 18, 3)["base"]


def test_out_of_reach_is_refused(ik):
    with pytest.raises(Unreachable):
        ik.inverse(0, 60, 3)                    # farther than both links together
    with pytest.raises(Unreachable):
        ik.inverse(0, 4, 40)                    # far above the arm


def test_joint_limits_are_respected(ik):
    for x in range(-12, 13, 3):
        for y in range(4, 30, 2):
            try:
                a = ik.inverse(x, y, 3)
            except Unreachable:
                continue
            for j, v in a.items():
                lo, hi = ik.limits[j]
                assert lo - 1e-6 <= v <= hi + 1e-6


def test_homography_round_trip():
    world = [[-10, 15], [10, 15], [10, 35], [-10, 35], [0, 25]]
    # a camera looking down at an angle: farther points are smaller and higher in the image
    pixels = [[120, 420], [520, 420], [430, 180], [210, 180], [320, 270]]
    p2w = PixelToWorld.fit(pixels[:4], world[:4])
    assert p2w.error_cm(pixels[:4], world[:4]) < 1e-6
    x, y = p2w.map(320, 300)
    assert -2 < x < 2 and 15 < y < 35


def test_detect_object_on_a_real_photo():
    import cv2
    files = sorted(glob.glob(str(ROOT / "data/dataset_real/bottles/*_n*.jpg")))
    if not files:
        files = sorted(glob.glob(str(ROOT / "data/dataset/RobotArm.v1i.coco-segmentation/test/*.jpg")))
    if not files:
        pytest.skip("No real test photos present locally")
    p = detect_object(cv2.imread(files[0]))
    assert p is not None and all(math.isfinite(v) for v in p)
