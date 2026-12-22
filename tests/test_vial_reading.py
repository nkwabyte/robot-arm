"""Vial number reading and target tracking fixes (Webots "lost sight of bottle N", 2026-12-20):
the label crop agreement rule, the readable-range gate, the number reset when a track jumps to another vial,
and look-back turns that allow for the turns made since the target was seen."""
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import main.vision.printed_digits as pd  # noqa: E402
from main.autonomy.monitor import FailureMonitor  # noqa: E402
from main.core.memory import Memory  # noqa: E402
from main.core.settings import load_config  # noqa: E402
from main.vision.vial_detector import TrackedVialDetector  # noqa: E402

VCFG = {"bottle_height_cm": 6.0, "bottle_digit_cm": 0.9, "min_digit_px": 12, "number_vote_min": 3,
        "number_vote_window": 7, "number_audit_every": 10, "hand_min_conf": 0.55}


def _crop_reader(white, text, monkeypatch):
    """read_vial_crops with the white-patch crop reading `white` and the located-digits crop reading `text`."""
    a, b = np.zeros((10, 10, 3), np.uint8), np.ones((10, 10, 3), np.uint8)
    monkeypatch.setattr(pd, "extract_label_crop", lambda v: a)
    monkeypatch.setattr(pd, "find_text_crop", lambda v: b if text != "none" else None)

    def read_label(crop, valid_ids=None):
        r = white if crop is a else (None if text == "none" else text)
        return (r, 0.9) if r is not None else (None, 0.0)
    return pd.read_vial_crops(read_label, np.zeros((60, 20, 3), np.uint8))[0]


def test_label_crops_must_agree(monkeypatch):
    assert _crop_reader(7, 7, monkeypatch) == 7
    assert _crop_reader(1, 7, monkeypatch) is None        # one crop is reading glass or a neighbour: no number
    assert _crop_reader(None, 7, monkeypatch) == 7
    assert _crop_reader(4, None, monkeypatch) == 4
    assert _crop_reader(4, "none", monkeypatch) == 4      # no digits located: the original white-patch read


def test_find_text_crop_skips_the_liquid_and_finds_a_low_label():
    """A clear vial: dark cap, a bright liquid band, and the label low on the vial (as in Webots)."""
    v = np.full((120, 48, 3), 175, np.uint8)
    v[:28] = 20                                            # cap
    v[52:70] = 235                                         # bright liquid band (the old white-patch pick)
    v[84:110, 6:42] = 245                                  # white label
    cv2.putText(v, "7", (17, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 20, 20), 2)
    crop = pd.find_text_crop(v)
    assert crop is not None
    ys = np.where((v[:, :, 0] < 60).any(axis=1))[0]
    digit_rows = ys[ys > 40]                               # the "7" strokes, below the cap
    assert crop.shape[0] < 60 and crop.shape[0] >= digit_rows.max() - digit_rows.min()
    assert (crop < 60).any()                               # the digit is inside the crop


def _detector(p2w=None):
    det = TrackedVialDetector(lambda f: [], None, dict(VCFG), f_px=554.0)
    det.p2w = p2w
    return det


def test_readable_needs_big_digits_and_a_single_vial_box():
    d = _detector()
    assert d.readable([0, 0, 40, 107])                    # ~45 cm in Webots: 16 px digits
    assert not d.readable([0, 0, 25, 62])                 # ~75 cm: 9 px digits, reads there were guesses
    # a box 87 px tall where one vial at 76 cm is ~44 px: the near vial and the one behind it in one box
    assert not d.readable([0, 0, 40, 87], ground_cm=76.0)
    assert d.readable([0, 0, 40, 107], ground_cm=39.0)    # a single vial at 39 cm is 1.25x the 6 cm size


class _Reader:
    ready = True

    def __init__(self, n):
        self.n = n

    def read_vial(self, crop, valid_ids=None):
        return self.n, 0.99


class _P2W:
    """Floor distance straight ahead = self.y (cm), whatever the pixel."""
    H = np.eye(3)

    def __init__(self):
        self.y = 40.0

    def map(self, u, v):
        return 0.0, self.y


def test_track_number_is_dropped_when_the_box_becomes_another_vial():
    p2w = _P2W()
    box = [300, 200, 345, 320]
    det = TrackedVialDetector(lambda f: [{"kind": "vial", "box": list(box), "score": 0.9}], _Reader(2),
                              dict(VCFG), f_px=554.0, p2w=p2w)
    frame = np.zeros((480, 640, 3), np.uint8)
    for _ in range(4):
        bottles, _, _ = det.observe(frame)
    assert bottles[0]["stable_number"] == 2
    p2w.y = 35.0                                           # small change while driving: same vial
    assert det.observe(frame)[0][0]["stable_number"] == 2
    p2w.y = 80.0                                           # the near vial left the frame, the one behind took its ID
    assert det.observe(frame)[0][0]["stable_number"] is None


def test_look_back_turn_allows_for_turns_since_the_sighting():
    cfg = load_config(None, {"web": {"token": "t"}, "monitor": {"reacquire_tries": 3}})
    mem = Memory(":memory:")
    mem.start_run("test")
    m = FailureMonitor(cfg, mem)
    m.seen("bottle 3", {"bearing_deg": -25.0, "range_cm_est": 50.0}, heading=10.0)
    # the robot then turned 20 deg left toward it: the bottle should now be ~5 deg left, not 25
    v = m.lost_target("bottle 3", "TRACK", heading=-10.0)
    assert v.action == "reacquire" and -10.0 < v.data["turn_deg"] < 0.0
    v2 = m.lost_target("bottle 3", "TRACK", heading=-16.5)  # after that look-back turn: now just right of ahead
    assert v2.data["turn_deg"] > 0.0
