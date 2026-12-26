"""Execution monitor (main/monitor.py): stuck, lost target, wrong number, platform collision, missed grasp."""
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from main.core.memory import Memory  # noqa: E402
from main.autonomy.monitor import FailureMonitor  # noqa: E402
from main.core.settings import load_config  # noqa: E402


def _mon(**over):
    cfg = load_config(None, {"web": {"token": "t"}, "monitor": over})
    mem = Memory(":memory:")
    mem.start_run("test")
    return FailureMonitor(cfg, mem), mem


def _textured(shift=0):
    rng = np.random.default_rng(3)
    img = (rng.random((480, 640)) * 255).astype(np.uint8)
    img = cv2.GaussianBlur(img, (0, 0), 3)
    img = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX)
    return cv2.cvtColor(np.roll(img, shift, axis=1), cv2.COLOR_GRAY2BGR)


def _plain():
    return np.full((480, 640, 3), 170, np.uint8)


def _pulse(m, before, after, d0=None, d1=None, direction="forward", reason="time"):
    m.begin_move(direction, 400, before, d0)
    m.end_move({"ok": True, "reason": reason})
    return m.after_move(after, d1, "APPROACH")


def test_stuck_after_three_pulses_without_motion():
    m, mem = _mon()
    f = _textured()
    assert _pulse(m, f, f.copy(), 60, 60).ok
    assert _pulse(m, f, f.copy(), 60, 60).ok
    v = _pulse(m, f, f.copy(), 60, 60)
    assert not v.ok and v.failure == "stuck" and v.action == "unstick"
    assert any(e["kind"] == "anomaly" and e["data"]["failure"] == "stuck" for e in mem.recent_events())


def test_motion_resets_the_count():
    m, _ = _mon()
    f = _textured()
    _pulse(m, f, f.copy(), 60, 60)
    _pulse(m, f, f.copy(), 60, 60)
    assert _pulse(m, f, _textured(40), 60, 55).ok          # image moved and distance closed
    assert m.strikes == 0


def test_plain_wall_without_echo_is_not_judged():
    m, _ = _mon()
    for _ in range(5):
        assert _pulse(m, _plain(), _plain(), None, None, direction="right").ok


def test_plain_wall_but_distance_did_not_close_is_stuck():
    m, _ = _mon()
    for _ in range(2):
        assert _pulse(m, _plain(), _plain(), 40, 40).ok
    assert not _pulse(m, _plain(), _plain(), 40, 40).ok


def test_obstacle_stops_are_not_judged():
    m, _ = _mon()
    f = _textured()
    for _ in range(5):
        assert _pulse(m, f, f.copy(), 30, 30, reason="obstacle").ok


def test_repeated_stuck_asks_for_pause():
    m, _ = _mon(stuck_pause_after=2)
    f = _textured()
    actions = []
    for _ in range(6):
        v = _pulse(m, f, f.copy(), 60, 60)
        if not v.ok:
            actions.append(v.action)
    assert actions == ["unstick", "pause"]


def test_lost_target_looks_back_then_gives_up():
    m, _ = _mon(reacquire_tries=2)
    m.seen("bottle 4", {"bearing_deg": -20.0, "range_cm_est": 40.0})
    v1 = m.lost_target("bottle 4", "APPROACH")
    assert v1.action == "reacquire" and v1.data["turn_deg"] < 0
    assert m.lost_target("bottle 4", "APPROACH").action == "reacquire"
    assert m.lost_target("bottle 4", "APPROACH").action == "search"
    assert m.lost_target("bottle 9", "APPROACH").action == "search"     # never seen: nothing to look back at


def _b(n, bearing, share=1.0):
    return {"stable_number": n, "bearing_deg": bearing, "vote_share": share}


def test_wrong_number_neighbour_closer_to_aim_point():
    m, _ = _mon()
    assert m.number_conflict([_b(3, 0.5), _b(5, 9.0)], 3, 0.0, "APPROACH", "bottle").ok
    v = m.number_conflict([_b(3, 4.0), _b(5, 1.0)], 3, 0.0, "APPROACH", "bottle")
    assert not v.ok and v.failure == "wrong_number" and v.action == "back_off"


def test_wrong_number_uncertain_read_and_give_up():
    m, _ = _mon(conflict_retries=1)
    assert m.number_conflict([_b(7, 0.0, share=0.5)], 7, 0.0, "TRANSPORT", "slot").action == "back_off"
    assert m.number_conflict([_b(7, 0.0, share=0.5)], 7, 0.0, "TRANSPORT", "slot").action == "give_up"
    m.new_target()
    assert m.number_conflict([_b(7, 0.0, share=0.5)], 7, 0.0, "TRANSPORT", "slot").action == "back_off"


def test_platform_collision_and_missed_grasp_are_logged():
    m, mem = _mon()
    assert m.platform_check(12.0, "TRANSPORT").ok
    assert m.platform_check(None, "TRANSPORT").ok
    v = m.platform_check(5.5, "TRANSPORT")
    assert not v.ok and v.failure == "platform_collision"
    m.missed_grasp(4, "bottle still standing")
    assert m.stats() == {"platform_collision": 1, "missed_grasp": 1}
    kinds = [e["data"]["failure"] for e in mem.recent_events() if e["kind"] == "anomaly"]
    assert set(kinds) == {"platform_collision", "missed_grasp"}


def test_disabled_monitor_never_reports():
    m, _ = _mon(enabled=False)
    f = _textured()
    for _ in range(5):
        assert _pulse(m, f, f.copy(), 60, 60).ok
    assert m.number_conflict([_b(3, 4.0), _b(5, 1.0)], 3, 0.0, "APPROACH", "bottle").ok
    assert m.platform_check(1.0, "DROP").ok


def test_number_conflict_ignores_neighbours_of_a_workbench_spot():
    m, _ = _mon()
    target = {"stable_number": 5, "bearing_deg": 1.5, "vote_share": 1.0, "source": "workbench"}
    neighbour = {"stable_number": 25, "bearing_deg": 0.2, "vote_share": 1.0, "source": "workbench"}
    assert m.number_conflict([target, neighbour], 5, 0.0, "TRANSPORT", "slot").ok
    # an OCR-read slot in the same situation is still treated as a possible misread
    ocr = [dict(target, source=None), dict(neighbour, source=None)]
    assert not m.number_conflict(ocr, 5, 0.0, "TRANSPORT", "slot").ok


def test_vision_worker_stop_waits_for_its_thread():
    """Exiting while the vision thread is still inside OpenCV aborts Python, so stop() must wait for it."""
    import time

    import numpy as np

    from main.vision.system import VisionWorker

    class SlowCamera:
        def read(self):
            time.sleep(0.2)
            return True, np.zeros((48, 64, 3), np.uint8)

    class BlindVision:
        def inspect(self, frame):
            return {"bottles": [], "markers": [], "timestamp": time.time()}

    worker = VisionWorker({"vision": {}}, SlowCamera(), BlindVision())
    time.sleep(0.05)
    worker.stop()
    assert not worker._thread.is_alive()
