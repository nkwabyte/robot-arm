"""The end of a move may come late or get lost: the robot must still know how far it drove (serial_link.drive)."""
import json
import queue
import threading
import time

import pytest

from main.hardware.serial_link import ArduinoLink


class Board:
    """A UNO with its own clock: `speed` < 1 makes it slower than this computer, as a loaded simulator is."""

    def __init__(self, speed=1.0, lose=(), obstacle_at=None):
        self.speed, self.lose, self.obstacle_at = speed, set(lose), obstacle_at
        self.rx, self.lock = queue.Queue(), threading.RLock()
        self.up, self.end, self.moving, self.estop, self.mute = 5000.0, 0.0, False, False, False
        self.ran, self.start, self.dist, self.open = [], 0.0, 100.0, True
        threading.Thread(target=self._run, daemon=True).start()

    def _say(self, kind, **m):
        if kind not in self.lose and not self.mute:
            self.rx.put((json.dumps(m) + "\n").encode())

    def _finish(self, why):
        if self.moving:
            self.moving = False
            self.ran.append(self.up - self.start)
            self._say("event", event="OBSTACLE", dist_cm=8.0) if why == "obstacle" else \
                self._say("event", event="MOVE_DONE", reason=why)

    def _run(self):
        last = time.monotonic()
        while self.open:
            time.sleep(0.005)
            now = time.monotonic()
            with self.lock:
                self.up += (now - last) * 1000.0 * self.speed
                if self.moving and self.obstacle_at is not None and self.up - self.start >= self.obstacle_at:
                    self.dist = 8.0
                    self._finish("obstacle")
                elif self.moving and self.up >= self.end:
                    self._finish("time")
            last = now

    def write(self, data):
        with self.lock:
            cmd, *a = data.decode().split()
            if cmd == "STATUS?":
                return self._say("status", type="status", fw="robot 2.1", dist_cm=self.dist, estop=self.estop,
                                 moving=self.moving, limit_cm=10.0, prox=15, prox_en=31, up_ms=int(self.up))
            if cmd == "DRV":
                self.moving, self.start, self.end = True, self.up, self.up + int(a[2])
                return self._say("drv_ack", ack="DRV", ok=True)
            self._say("ack", ack=cmd, ok=True)
            if cmd in ("STOP", "ESTOP"):
                self.estop = self.estop or cmd == "ESTOP"
                self._finish("stopped" if cmd == "STOP" else "estop")

    def readline(self):
        try:
            return self.rx.get(timeout=0.05)
        except queue.Empty:
            return b""

    def close(self):
        self.open = False


@pytest.fixture
def make():
    made = []

    def _make(**k):
        b = Board(**k)
        made.append(ArduinoLink("mock", ser=b, poll_s=0.05))
        time.sleep(0.15)                      # a first status
        return made[-1], b
    yield _make
    for link in made:
        link.close()


def test_a_slow_board_is_waited_for(make):
    link, b = make(speed=0.2)                 # 500 ms take 2.5 s: 1 s later than the old limit
    assert link.drive(120, 120, 500) == "time"
    assert not b.moving and link.last_run_ms == 500
    assert link.late_moves[-1]["how"] == "event" and link.late_moves[-1]["late_s"] > 1.0


def test_a_punctual_move_is_not_logged_as_late(make):
    link, _ = make()
    assert link.drive(120, 120, 300) == "time" and link.late_moves == []


def test_a_lost_end_message_is_worked_out_from_the_status(make):
    link, b = make(lose=["event"])
    t0 = time.monotonic()
    assert link.drive(120, 120, 400) == "time" and time.monotonic() - t0 < 1.0
    assert link.last_run_ms == 400 and link.late_moves[-1]["how"] == "status"


def test_a_lost_obstacle_message_is_not_taken_for_a_full_move(make):
    link, _ = make(lose=["event"], obstacle_at=300)
    assert link.drive(120, 120, 1200) == "obstacle"
    assert 150 <= link.last_run_ms <= 450


def test_an_end_message_of_an_earlier_move_is_not_taken_for_this_one(make):
    link, b = make()
    b.rx.put(b'{"event":"MOVE_DONE","reason":"time"}\n')         # left over from a move given up before
    time.sleep(0.1)
    t0 = time.monotonic()
    link._events[-1]["t"] = time.time() + 60                      # even if it looks new by this computer's clock
    assert link.drive(120, 120, 600) == "time"
    assert time.monotonic() - t0 > 0.55 and not b.moving


@pytest.mark.parametrize("lose", [[], ["event"]])
def test_a_stopped_move_says_how_long_it_ran(make, lose):
    link, b = make(lose=lose)
    threading.Timer(0.5, link.stop).start()
    assert link.drive(120, 120, 1500) == "stopped"
    assert abs(link.last_run_ms - b.ran[0]) < 150


def test_a_lost_answer_to_the_drive_command(make):
    link, b = make(lose=["drv_ack"])
    assert link.drive(120, 120, 400) == "time" and link.last_run_ms == 400 and len(b.ran) == 1


def test_a_silent_board_is_given_up_and_the_move_counted(make):
    link, b = make()
    threading.Timer(0.2, lambda: setattr(b, "mute", True)).start()
    t0 = time.monotonic()
    assert link.drive(120, 120, 500) == "timeout" and time.monotonic() - t0 < 9.0
    assert link.last_run_ms == 500 and abs(b.ran[0] - 500) < 50


def test_a_board_that_does_not_stop_is_stopped(make):
    link, b = make()
    b_end = threading.Timer(0.1, lambda: setattr(b, "end", 1e9))
    b_end.start()
    assert link.drive(120, 120, 300) == "timeout"
    time.sleep(0.1)
    assert not b.moving


class _Link:
    simulated, last_run_ms = False, 0

    def __init__(self, reason, ran):
        self.reason, self.ran = reason, ran

    def status(self):
        return {"dist_cm": 100.0, "age_s": 0.0}

    def set_limit(self, cm):
        pass

    def drive(self, left, right, ms):
        self.last_run_ms = int(ms * self.ran)
        return self.reason


@pytest.mark.parametrize("reason,ran,ok", [("time", 1.0, True), ("stopped", 0.5, True), ("timeout", 1.0, False),
                                           ("estop", 0.25, False), ("estop", 0.0, False)])
def test_the_believed_position_follows_what_was_driven(reason, ran, ok):
    import test_hardware_v2_1 as hw
    from main.autonomy.navigation import Navigator
    c = hw._ctrl("time")
    c.link, c.nav = _Link(reason, ran), Navigator(c.cfg)
    x, y, h = c.nav.pose()
    r = c.drive("forward", 1000, c.cfg["drive"]["speed"])
    assert r["ok"] is ok
    assert c.nav.pose()[1] - y == pytest.approx(c.cfg["drive"]["forward_cm_per_s"] * ran, abs=0.1)
    h = c.nav.pose()[2]
    c.drive("right", 500, c.cfg["drive"]["turn_speed"])
    from main.autonomy.controller import turn_deg
    assert (c.nav.pose()[2] - h) % 360 == pytest.approx(turn_deg(c.cfg["drive"], 500) * ran, abs=0.6)
