"""USB serial link to the Arduino UNO (motor driver shield + ultrasonic + battery sense).

Protocol: one ASCII line per message, '\\n' terminated, 115200 baud.

  Pi -> Arduino                              Arduino -> Pi (JSON, one per line)
  ---------------------------------------    ------------------------------------------------------
  PING                                       {"ack":"PING","ok":true}
  STATUS?                                    {"type":"status","dist_cm":23.4,"batt_adc":612,"estop":false,
                                              "moving":false,"left":0,"right":0,"limit_cm":10.0,"up_ms":1234}
  DRV <left> <right> <ms>                    {"ack":"DRV","ok":true}  ... later {"event":"MOVE_DONE","reason":"time"}
        left/right -255..255, ms 0..2000                                     or  {"event":"OBSTACLE","dist_cm":8.1}
  STOP                                       {"ack":"STOP","ok":true}
  ESTOP / CLEAR                              {"ack":"ESTOP","ok":true}  (CLEAR releases the latch)
  LIM <cm>                                   forward obstacle limit (firmware never goes below 5 cm)
  MAP <m1> <m2> <m3> <m4>                    real motor wiring, each L, L-, R or R- (firmware 1.1+)
  MOT <n> <speed> <ms>                       spin one motor alone (wiring test, firmware 1.1+)

The Arduino stops by itself when a move's time is up, when the ultrasonic distance falls below the limit
during forward motion, and when it has not heard from the Pi for 3 s while moving.
"""
import json
import threading
import time


class LinkError(RuntimeError):
    pass


class ArduinoLink:
    def __init__(self, port, baud=115200, timeout=0.3, poll_s=0.2):
        try:
            import serial
        except ImportError as exc:
            raise LinkError("pyserial is not installed (pip install pyserial)") from exc
        self.ser = serial.Serial(port, baudrate=baud, timeout=timeout)
        time.sleep(2.0)                      # the UNO resets when the port opens
        self.ser.reset_input_buffer()
        self._lock = threading.Lock()
        self._status = {}
        self._status_t = 0.0
        self._events = []
        self._acks = {}
        self._cond = threading.Condition()
        self._running = True
        self._poll_s = poll_s
        self.simulated = False
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._poller, daemon=True).start()
        self.send("PING")

    # -- background threads ---------------------------------------------------------------
    def _reader(self):
        while self._running:
            try:
                raw = self.ser.readline()
            except Exception:
                time.sleep(0.1)
                continue
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line.startswith("{"):
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue
            with self._cond:
                if msg.get("type") == "status":
                    self._status, self._status_t = msg, time.time()
                elif "ack" in msg:
                    self._acks[msg["ack"]] = msg
                elif "event" in msg:
                    msg["t"] = time.time()
                    self._events.append(msg)
                    del self._events[:-50]
                self._cond.notify_all()

    def _poller(self):
        while self._running:
            try:
                with self._lock:
                    self.ser.write(b"STATUS?\n")
            except Exception:
                pass
            time.sleep(self._poll_s)

    # -- public API -----------------------------------------------------------------------
    def send(self, line, ack=None, timeout=1.0):
        key = ack or line.split()[0]
        with self._cond:
            self._acks.pop(key, None)
        with self._lock:
            self.ser.write((line + "\n").encode())
        end = time.time() + timeout
        with self._cond:
            while key not in self._acks:
                left = end - time.time()
                if left <= 0:
                    raise LinkError(f"No acknowledgement for '{line}'")
                self._cond.wait(left)
            return self._acks.pop(key)

    def status(self):
        s = dict(self._status)
        s["age_s"] = time.time() - self._status_t if self._status_t else None
        return s

    def drive(self, left, right, ms, wait=True):
        """Run both sides for `ms`. Returns the reason the move ended: time | obstacle | stopped | estop."""
        t0 = time.time()
        reply = self.send(f"DRV {int(left)} {int(right)} {int(ms)}")
        if not reply.get("ok"):
            return reply.get("err", "refused").lower()
        if not wait:
            return "started"
        end = t0 + ms / 1000.0 + 1.0
        with self._cond:
            while time.time() < end:
                for ev in self._events:
                    if ev.get("event") in ("MOVE_DONE", "OBSTACLE") and ev["t"] >= t0:
                        self._events.remove(ev)
                        return ev.get("reason", ev["event"].lower()) if ev["event"] == "MOVE_DONE" else "obstacle"
                self._cond.wait(0.05)
        return "timeout"

    def stop(self):
        try:
            self.send("STOP", timeout=0.5)
        except LinkError:
            pass

    def estop(self):
        try:
            self.send("ESTOP", timeout=0.5)
        except LinkError:
            with self._lock:                        # still try to get the byte out
                self.ser.write(b"ESTOP\n")

    def clear_estop(self):
        return self.send("CLEAR").get("ok", False)

    def set_limit(self, cm):
        self.send(f"LIM {float(cm):.1f}")

    def set_motor_map(self, tokens):
        """Tell the firmware how M1..M4 are wired. Raises LinkError if the firmware is too old."""
        reply = self.send("MAP " + " ".join(tokens))
        if not reply.get("ok"):
            raise LinkError(f"Arduino refused the motor map: {reply.get('err')}")
        return True

    def test_motor(self, n, speed, ms):
        """Spin one motor (1-4) alone - used by tools/wiring_test.py."""
        return self.send(f"MOT {int(n)} {int(speed)} {int(ms)}").get("ok", False)

    def close(self):
        self._running = False
        try:
            self.stop()
            self.ser.close()
        except Exception:
            pass
