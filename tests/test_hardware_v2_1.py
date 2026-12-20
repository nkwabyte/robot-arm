"""Hardware build step 3 (docs/HARDWARE_BUILD.md §11): UNO firmware 2.1 proximity sensors (table edge / column
contact), 20 V USB-PD supply monitoring, and stable camera device paths."""
import queue
import threading
import time
from types import SimpleNamespace

import pytest

from main.autonomy.controller import RobotController
from main.core.safety import SafetyGuard
from main.core.settings import PROX_BITS, load_config, prox_mask
from main.hardware.serial_link import ArduinoLink


# ------------------------------------------------------------------ settings
def test_prox_mask_and_validation():
    assert prox_mask(load_config(overrides={"proximity": {"enabled": False}})) == 0
    cfg = load_config(overrides={"proximity": {"enabled": True, "sensors": ["FL", "FR", "RL", "RR", "COL"]}})
    assert prox_mask(cfg) == 31
    cfg = load_config(overrides={"proximity": {"enabled": True, "sensors": ["FL", "COL"]}})
    assert prox_mask(cfg) == PROX_BITS["FL"] | PROX_BITS["COL"] == 17
    with pytest.raises(ValueError, match="proximity.sensors"):
        load_config(overrides={"proximity": {"enabled": True, "sensors": ["FX"]}})
    with pytest.raises(ValueError, match="battery.mode"):
        load_config(overrides={"battery": {"mode": "solar"}})


# ------------------------------------------------------------------ status decoding & supply mode
def test_prox_status_decoding():
    # all enabled, all four corners on metal, column not touched -> nothing blocks
    d = RobotController._prox({"prox": 0x0F, "prox_en": 31})
    assert (d["edge_front"], d["edge_rear"], d["contact"]) == (False, False, False)
    assert d["prox"] == {"FL": "metal", "FR": "metal", "RL": "metal", "RR": "metal", "COL": "none"}
    # front-right corner over the edge, column touched
    d = RobotController._prox({"prox": 0x0D | 0x10, "prox_en": 31})
    assert d["edge_front"] and not d["edge_rear"] and d["contact"]
    # a disabled sensor never reports an edge
    d = RobotController._prox({"prox": 0x00, "prox_en": 0x01 | 0x02})
    assert d["edge_front"] and not d["edge_rear"]
    assert d["prox"]["RL"] == "off"
    # firmware 2.0 (no prox fields) or PRX 0 -> sensors ignored
    for st in ({}, {"prox": 0, "prox_en": 0}):
        d = RobotController._prox(st)
        assert d["prox"] is None and not (d["edge_front"] or d["edge_rear"] or d["contact"])


def test_supply_mode_reports_volts_not_percent():
    ctrl = SimpleNamespace(cfg=load_config(overrides={"battery": {"mode": "supply", "divider_ratio": 5.7}}))
    v, pct = RobotController._battery(ctrl, 718)          # 20 V through 47k/10k -> 3.51 V -> ADC 718
    assert pct is None and v == pytest.approx(20.0, abs=0.1)
    ctrl = SimpleNamespace(cfg=load_config(overrides={"battery": {"mode": "battery"}}))
    v, pct = RobotController._battery(ctrl, 540)
    assert pct is not None


# ------------------------------------------------------------------ Pi-side safety validator
@pytest.mark.parametrize("direction,ctx,ok", [
    ("forward", {"edge_front": True}, False),
    ("back", {"edge_front": True}, True),             # backing away from a front edge is the way out
    ("back", {"edge_rear": True}, False),
    ("forward", {"edge_rear": True}, True),
    ("left", {"edge_front": True}, False),            # pivots swing every corner outward
    ("right", {"edge_rear": True}, False),
    ("forward", {"contact": True}, False),
    ("back", {"contact": True}, True),
    ("left", {"contact": True}, True),
    ("forward", {}, True),
])
def test_guard_edge_and_contact_rules(direction, ctx, ok):
    cfg = load_config()
    g = SafetyGuard(cfg)
    v = g.validate({"type": "drive", "direction": direction}, "manual", {"mode": "manual", **ctx})
    assert v.ok is ok, v.reason
    if not ok:
        assert v.reason.startswith(("edge", "obstacle"))


# ------------------------------------------------------------------ serial link: PRX, EDGE/CONTACT, resync
class _FakeUno:
    """Minimal firmware 2.1 stand-in: answers acks and lets a test script the move outcome."""

    def __init__(self):
        self.rx = queue.Queue()
        self.tx = []
        self.next_move = b'{"event":"MOVE_DONE","reason":"time"}\n'
        self.drv_err = None

    def write(self, data):
        line = data.decode().strip()
        self.tx.append(line)
        if line == "STATUS?":
            self.rx.put(b'{"type":"status","fw":"robot 2.1","dist_cm":30.0,"batt_adc":718,"estop":false,'
                        b'"moving":false,"prox":15,"prox_en":31}\n')
            return
        cmd = line.split()[0]
        if cmd == "DRV":
            if self.drv_err:
                self.rx.put(f'{{"ack":"DRV","ok":false,"err":"{self.drv_err}"}}\n'.encode())
                return
            self.rx.put(b'{"ack":"DRV","ok":true}\n')
            self.rx.put(self.next_move)
            return
        if cmd == "PRX" and not (line[4:].isdigit() and int(line[4:]) <= 31):
            self.rx.put(b'{"ack":"PRX","ok":false,"err":"BAD_ARGS"}\n')
            return
        self.rx.put(f'{{"ack":"{cmd}","ok":true}}\n'.encode())

    def readline(self):
        try:
            return self.rx.get(timeout=0.05)
        except queue.Empty:
            return b""

    def close(self):
        pass


def test_link_proximity_events_and_resync():
    uno = _FakeUno()
    link = ArduinoLink("mock", ser=uno, poll_s=0.05)
    try:
        assert link.set_proximity(31) is True
        assert "PRX 31" in uno.tx

        uno.next_move = b'{"event":"EDGE","prox":13}\n'
        assert link.drive(120, 120, 300) == "edge"
        uno.next_move = b'{"event":"CONTACT","prox":31}\n'
        assert link.drive(120, 120, 300) == "contact"
        uno.drv_err = "EDGE"                                  # refused before moving
        assert link.drive(120, 120, 300) == "edge"
        uno.drv_err = None

        for _ in range(40):
            if link.status().get("prox_en") == 31:
                break
            time.sleep(0.02)
        assert link.status()["prox"] == 15

        before = len(uno.tx)                                  # UNO reboot -> PRX replayed with MAP/TRIM/LIM
        uno.rx.put(b'{"event":"BOOT","fw":"robot 2.1"}\n')
        for _ in range(40):
            if "PRX 31" in uno.tx[before:]:
                break
            time.sleep(0.02)
        assert "PRX 31" in uno.tx[before:]
    finally:
        link.close()


# ------------------------------------------------------------------ controller + mission reaction
class _StubLink:
    simulated = True

    def __init__(self, reason):
        self.reason = reason

    def status(self):
        return {}

    def set_limit(self, cm):
        pass

    def drive(self, left, right, ms):
        return self.reason

    def stop(self):
        pass


class _Stub:
    def __getattr__(self, name):
        return lambda *a, **k: True


def _ctrl(reason):
    cfg = load_config()
    mem = SimpleNamespace(event=lambda *a, **k: None)
    light = SimpleNamespace(set=lambda *a: None, state="stopped")
    c = RobotController(cfg, _StubLink(reason), _Stub(), light, SafetyGuard(cfg, simulated=True), mem)
    c.close()
    return c


def test_controller_maps_edge_and_contact():
    c = _ctrl("edge")
    seen = []
    c.events.append(seen.append)
    r = c.drive("forward", 300, 150)
    assert r == {"ok": False, "reason": "edge: table edge detected"} and "edge" in seen
    r = _ctrl("contact").drive("forward", 300, 150)
    assert r["reason"] == "obstacle" and r["ok"]


def test_mission_pauses_at_table_edge():
    from main.autonomy.mission import Mission
    cfg = load_config()
    c = _ctrl("edge")
    mem = SimpleNamespace(event=lambda *a, **k: None, set_bottle=lambda *a, **k: None)
    c.memory = mem
    m = Mission(cfg, c, SimpleNamespace(frame=None), mem)
    m.state = "APPROACH"
    r = m._track_nav({"ok": False, "reason": "edge: table edge ahead"})
    assert r["reason"].startswith("edge")
    assert m.state == "PAUSED" and "table edge" in m.detail
    assert m.nav_fail == 0


# ------------------------------------------------------------------ cameras by stable device path
def test_camera_source_opens_udev_symlink_with_v4l2(monkeypatch, tmp_path):
    import cv2
    from main.vision.system import CameraSource
    calls = []
    monkeypatch.setattr(cv2, "VideoCapture", lambda *a: calls.append(a) or SimpleNamespace())
    monkeypatch.setattr("os.path.realpath", lambda p: "/dev/video4" if p == "/dev/cam-front" else p)
    CameraSource._open("/dev/cam-front")
    CameraSource._open("2")
    CameraSource._open("rtsp://cam")
    assert calls == [(4, cv2.CAP_V4L2), (2,), ("rtsp://cam",)]
