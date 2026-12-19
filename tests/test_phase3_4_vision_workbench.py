"""Tests for Phase 3 (printed 1-3 digit reader) & Phase 4 (workbench overlay + 2-camera manager)."""
import json
from pathlib import Path

import cv2
import numpy as np

from main.vision.printed_digits import PrintedDigitReader
from main.core.settings import load_config
from main.vision import CameraManager
from main.vision.workbench import WorkbenchOverlay
from tools.train.train_printed_digits import _render_label_bgr, build_training_data

ROOT = Path(__file__).resolve().parents[1]


def _printed_reader(tmp_path) -> tuple[PrintedDigitReader, list[int]]:
    wb_map = json.loads((ROOT / "data" / "workbench_map.json").read_text(encoding="utf-8"))
    valid_ids = wb_map["valid_ids"]
    model_path = ROOT / "output" / "models" / "printed_digits.npz"
    if not model_path.exists():
        model_path = tmp_path / "printed_digits.npz"
        X, y = build_training_data(ROOT / "data" / "assets" / "bottle_source.jpg")
        np.savez_compressed(str(model_path), X=X, y=y)
    return PrintedDigitReader(model_path, valid_ids=valid_ids), valid_ids


def test_printed_digit_reader_1_to_3_digits_and_6_vs_9(tmp_path):
    reader, valid_ids = _printed_reader(tmp_path)
    for txt, truth in (("1", 1), ("6", 6), ("9", 9), ("11", 11), ("26", 26), ("105", 105), ("407", 407), ("714", 714)):
        lbl = _render_label_bgr(txt, angle=6.0)
        num, conf = reader.read_label(lbl)
        assert num == truth and conf >= 0.55, f"failed on '{txt}': got {num} ({conf})"

    # Out-of-whitelist IDs (107 is inside the central cylinder) are rejected
    inside_cyl = _render_label_bgr("107")
    assert reader.read_label(inside_cyl)[0] is None

    # bottle_source.jpg reads 12 when whitelist is bypassed, and is rejected under 123-node whitelist
    vial = cv2.imread(str(ROOT / "data" / "assets" / "bottle_source.jpg"))
    num, conf = reader.read_vial(vial, valid_ids=False)
    assert num == 12 and conf >= 0.8
    assert reader.read_vial(vial)[0] is None
    assert 12 not in valid_ids


def test_workbench_overlay_auto_lock_and_projection():
    wb = cv2.imread(str(ROOT / "data" / "assets" / "workbench.jpg"))
    ov = WorkbenchOverlay(ROOT / "data" / "workbench_map.json", max_reproj_px=4.0)
    assert ov.auto_lock(wb) is True
    assert ov.inliers >= 30
    assert ov.reproj_rmse is not None and ov.reproj_rmse < 4.0

    H, W = wb.shape[:2]
    for nid in (6, 26, 105, 407, 508):
        pt = ov.project_spot(nid)
        assert pt is not None
        assert 0 <= pt[0] < W and 0 <= pt[1] < H

    vis = ov.draw_overlay(wb, target_id=6)
    assert vis.shape == wb.shape
    assert not np.array_equal(vis, wb)

    # Manual 4-anchor homography fit
    anchors = [(nid, ov.project_spot(nid)) for nid in (1, 11, 409, 405)]
    ov2 = WorkbenchOverlay(ROOT / "data" / "workbench_map.json")
    assert ov2.fit_from_anchors(anchors) is True
    assert ov2.locked is True


def test_camera_manager_single_and_dual_switching():
    class StubCam:
        def __init__(self, cfg, cam_cfg=None):
            self.tag = (cam_cfg or {}).get("source", 0)
            self.reads = 0
            self.released = False

        def read(self):
            self.reads += 1
            return True, self.tag

        def release(self):
            self.released = True

    cfg1 = load_config(overrides={"cameras": {"front": {"source": "F"}, "wrist": {"enabled": False, "source": "W"}}})
    cm1 = CameraManager(cfg1, source_factory=StubCam)
    assert cm1.active_name == "front"
    assert cm1.set_active("wrist") == "front"
    assert cm1.read() == (True, "F")
    cm1.release()
    assert cm1.sources["front"].released is True

    cfg2 = load_config(overrides={"cameras": {"front": {"source": "F"}, "wrist": {"enabled": True, "source": "W"}}})
    cm2 = CameraManager(cfg2, source_factory=StubCam)
    assert set(cm2.sources) == {"front", "wrist"}
    assert cm2.set_active("wrist") == "wrist"
    # 2 flush reads on switch + 1 actual read = 3
    assert cm2.read() == (True, "W")
    assert cm2.sources["wrist"].reads == 3
    assert cm2.set_active("front") == "front"
    cm2.release()
    assert cm2.sources["front"].released and cm2.sources["wrist"].released


def test_workbench_slot_markers_from_locked_map():
    wb = cv2.imread(str(ROOT / "data" / "assets" / "workbench.jpg"))
    H, W = wb.shape[:2]
    ov = WorkbenchOverlay(ROOT / "data" / "workbench_map.json", max_reproj_px=4.0)
    assert ov.slot_markers(W, H) == []                      # nothing until the map is locked
    assert ov.auto_lock(wb) is True

    markers = {m["stable_number"]: m for m in ov.slot_markers(W, H, marker_cm=6.0)}
    for nid in (6, 26, 105, 407, 508):
        m = markers[nid]
        sx, sy = ov.project_spot(nid)
        x1, y1, x2, y2 = m["box"]
        assert abs((x1 + x2) / 2 - sx) <= 1.0 and abs((y1 + y2) / 2 - sy) <= 1.0
        assert m["in_view"] and m["source"] == "workbench" and m["vote_share"] == 1.0
        assert x2 > x1 and y2 > y1
    # perspective: a spot nearer the camera (row 5xx) looks wider than one at the radiator (row 1..11)
    w = lambda n: markers[n]["box"][2] - markers[n]["box"][0]
    assert w(508) > w(6)


def test_vision_inspect_reports_workbench_slots_in_vial_mode():
    from main.vision.system import VisionSystem
    cfg = load_config()
    v = cfg["vision"]
    v["detector"] = "vial"
    v["vial_model"] = v["vial_backup_model"] = "output/models/__missing__.onnx"   # no detector needed here
    vs = VisionSystem(cfg)
    wb = cv2.imread(str(ROOT / "data" / "assets" / "workbench.jpg"))
    obs = vs.inspect(wb)
    assert obs["markers"] == []                             # no workbench attached: unchanged behaviour

    vs.workbench = WorkbenchOverlay(ROOT / "data" / "workbench_map.json", max_reproj_px=4.0)
    obs = vs.inspect(wb)
    slots = {m["stable_number"]: m for m in obs["markers"]}
    assert vs.workbench.locked and 6 in slots and 407 in slots
    s6, s407 = slots[6], slots[407]
    assert abs(s6["bearing_deg"]) < 5                       # spot 6 is on the photo's centre line
    assert s6["range_cm_est"] > s407["range_cm_est"] > 0    # 407 is closer to the camera than 6
