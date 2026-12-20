"""USB serial link to the Arduino UNO (motor driver shield + ultrasonic + supply sense + proximity sensors).

Protocol: one ASCII line per message, '\\n' terminated, 115200 baud.

  Pi -> Arduino                              Arduino -> Pi (JSON, one per line)
  ---------------------------------------    ------------------------------------------------------
  PING                                       {"ack":"PING","ok":true}
  STATUS?                                    {"type":"status","fw":"robot 2.1","dist_cm":23.4,"batt_adc":612,
                                              "estop":false,"moving":false,"left":0,"right":0,"limit_cm":10.0,
                                              "prox":15,"prox_en":31,"up_ms":1234}
  DRV <left> <right> <ms>                    {"ack":"DRV","ok":true}  ... later {"event":"MOVE_DONE","reason":"time"}
        left/right -255..255, ms 0..2000                                     or  {"event":"OBSTACLE","dist_cm":8.1}
                                                                             or  {"event":"EDGE","prox":13}
                                                                             or  {"event":"CONTACT","prox":31}
                                             refused: {"ack":"DRV","ok":false,"err":"OBSTACLE|EDGE|CONTACT|ESTOP"}
  STOP                                       {"ack":"STOP","ok":true}
  ESTOP / CLEAR                              {"ack":"ESTOP","ok":true}  (CLEAR releases the latch)
  LIM <cm>                                   forward obstacle limit (firmware never goes below 5 cm)
  MAP <m1> <m2> <m3> <m4>                    real motor wiring, each L, L-, R or R- (firmware 1.1+)
  TRIM <t1> <t2> <t3> <t4>                   per-motor PWM scale 0.50..1.25 (firmware 2.0+)
  MOT <n> <speed> <ms>                       spin one motor alone (wiring test, firmware 1.1+)
  PRX <mask>                                 enable proximity sensors, bit0..4 = FL FR RL RR COL (firmware 2.1+)

The Arduino stops by itself when a move's time is up, when the ultrasonic distance falls below the limit
during forward motion, when an enabled proximity sensor reports a table edge / column contact in the direction
of motion (firmware 2.1+), and when it has not heard from the Pi for 3 s while moving.
"""
import json
import threading
import time


class LinkError(RuntimeError):
    pass


class ArduinoLink:
    def __init__(self, port, baud=115200, timeout=0.3, poll_s=0.2, ser=None):
        self._port = port
        self._baud = baud
        self._timeout = timeout
        self._injected = ser is not None
        if ser is None:
            try:
                import serial
            except ImportError as exc:
                raise LinkError("pyserial is not installed (pip install pyserial)") from exc
            self._serial_mod = serial
            self.ser = serial.serial_for_url(port, baudrate=baud, timeout=timeout)
            time.sleep(0.3 if str(port).startswith("rfc2217://") else 2.0)
            self.ser.reset_input_buffer()
        else:
            self._serial_mod = None
            self.ser = ser

        self._lock = threading.Lock()
        self._status = {}
        self._status_t = 0.0
        self._events = []
        self._acks = {}
        self._cond = threading.Condition()
        self._running = True
        self._poll_s = poll_s
        self.simulated = False
        self.fw = None
        self._saved_map = None
        self._saved_trim = None
        self._saved_limit = None
        self._saved_prox = None
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._poller, daemon=True).start()
        self.send("PING")

    # -- background threads ---------------------------------------------------------------
    def _reconnect(self):
        if self._injected or self._serial_mod is None:
            time.sleep(0.1)
            return
        delay = 0.5
        while self._running:
            try:
                with self._lock:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                    self.ser = self._serial_mod.serial_for_url(self._port, baudrate=self._baud, timeout=self._timeout)
                    time.sleep(0.3 if str(self._port).startswith("rfc2217://") else 2.0)
                    self.ser.reset_input_buffer()
                return
            except Exception:
                time.sleep(delay)
                delay = min(5.0, delay * 2.0)

    def _resync(self):
        try:
            if self._saved_map:
                self.send("MAP " + " ".join(self._saved_map))
            if self._saved_trim:
                self.send("TRIM " + " ".join(f"{float(t):.2f}" for t in self._saved_trim))
            if self._saved_limit is not None:
                self.send(f"LIM {float(self._saved_limit):.1f}")
            if self._saved_prox is not None:
                self.send(f"PRX {int(self._saved_prox)}")
        except LinkError:
            pass

    def _reader(self):
        while self._running:
            try:
                raw = self.ser.readline()
            except Exception:
                self._reconnect()
                continue
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip() if isinstance(raw, (bytes, bytearray)) else str(raw).strip()
            if not line.startswith("{"):
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue
            boot_seen = False
            with self._cond:
                if msg.get("type") == "status":
                    self._status, self._status_t = msg, time.time()
                    if msg.get("fw"):
                        self.fw = msg["fw"]
                elif "ack" in msg:
                    self._acks[msg["ack"]] = msg
                elif "event" in msg:
                    msg["t"] = time.time()
                    self._events.append(msg)
                    del self._events[:-50]
                    if msg.get("event") == "BOOT":
                        self.fw = msg.get("fw") or self.fw
                        boot_seen = True
                self._cond.notify_all()
            if boot_seen and (self._saved_map or self._saved_trim or self._saved_limit is not None
                              or self._saved_prox is not None):
                threading.Thread(target=self._resync, daemon=True).start()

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
            try:
                self.ser.write((line + "\n").encode())
            except Exception as e:      # port closed or unplugged (serial.SerialException, OSError)
                raise LinkError(f"Cannot send '{line}': {e}") from e
        end = time.time() + timeout
        with self._cond:
            while key not in self._acks:
                left = end - time.time()
                if left <= 0:
                    raise LinkError(f"No acknowledgement for '{line}'")
                self._cond.wait(left)
            return self._acks.pop(key)

    def status(self):
        with self._cond:
            s = dict(self._status)
            t = self._status_t
        s["age_s"] = time.time() - t if t else None
        return s

    def drive(self, left, right, ms, wait=True):
        """Run both sides for `ms`. Returns the reason the move ended:
        time | obstacle | edge | contact | stopped | estop | comm_timeout | timeout (or a refusal reason)."""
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
                    if ev.get("event") in ("MOVE_DONE", "OBSTACLE", "EDGE", "CONTACT") and ev["t"] >= t0:
                        self._events.remove(ev)
                        if ev["event"] == "MOVE_DONE":
                            return ev.get("reason", "move_done")
                        return ev["event"].lower()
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
        self._saved_limit = float(cm)
        self.send(f"LIM {self._saved_limit:.1f}")

    def set_motor_map(self, tokens):
        """Tell the firmware how M1..M4 are wired. Raises LinkError if the firmware is too old."""
        self._saved_map = list(tokens)
        reply = self.send("MAP " + " ".join(self._saved_map))
        if not reply.get("ok"):
            raise LinkError(f"Arduino refused the motor map: {reply.get('err')}")
        return True

    def set_motor_trim(self, trims):
        """Apply per-motor PWM trim factors (0.50..1.25) to match mixed drive motors."""
        self._saved_trim = [float(t) for t in trims]
        reply = self.send("TRIM " + " ".join(f"{t:.2f}" for t in self._saved_trim))
        if not reply.get("ok"):
            raise LinkError(f"Arduino refused the motor trim: {reply.get('err')}")
        return True

    def set_proximity(self, mask):
        """Enable proximity sensors (bit0..4 = FL FR RL RR COL). Raises LinkError on firmware older than 2.1."""
        self._saved_prox = int(mask) & 0x1F
        reply = self.send(f"PRX {self._saved_prox}")
        if not reply.get("ok"):
            raise LinkError(f"Arduino refused PRX: {reply.get('err')} (firmware 2.1+ needed)")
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
