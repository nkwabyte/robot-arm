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


DRV_ACK_S = 3.0          # wait this long for the answer to DRV: the wheels may be turning although it is late
SILENT_S = 5.0           # nothing heard from the board for this long after a move should have ended: link lost
FROZEN_S = 30.0          # the board answers but its clock stands still (simulator paused): give up after this
OVERRUN_MS = 1000        # the board's own clock says the move should have ended this long ago: something is wrong


class LinkError(RuntimeError):
    pass


class NoAck(LinkError):
    """The line was sent but not answered."""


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
        self._seq = 0                  # number of the last message received: tells what came before what
        self._seen = None              # statuses received during the current move
        self._heard = time.monotonic()
        self.last_run_ms = 0           # how long the last move ran, as far as known (0 = refused)
        self.late_moves = []           # moves whose end came late or had to be worked out from the status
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
                self._seq += 1
                msg["seq"] = self._seq
                self._heard = time.monotonic()
                if msg.get("type") == "status":
                    self._status, self._status_t = msg, time.time()
                    if self._seen is not None:
                        self._seen.append(msg)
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
                    raise NoAck(f"No acknowledgement for '{line}'")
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
        time | obstacle | edge | contact | stopped | estop | comm_timeout | timeout (or a refusal reason).

        The board times the move with its own clock, so the board says when it is over, not this computer's clock:
        as long as its status says "moving" we wait, however late the answer. If the end message got lost, the
        status tells that the wheels stand still, and its clock how long they ran. `last_run_ms` holds that time.
        "timeout" is left for a board that went silent or does not stop."""
        left, right, ms = int(left), int(right), int(ms)
        self.last_run_ms = 0
        t0 = time.monotonic()
        with self._cond:
            sent_seq, before = self._seq, dict(self._status)
            self._seen = []
        try:
            try:
                reply = self.send(f"DRV {left} {right} {ms}", timeout=DRV_ACK_S)
            except NoAck:
                reply = None                            # it may be driving all the same: the status will tell
            if reply is not None and not reply.get("ok"):
                return reply.get("err", "refused").lower()
            if not wait:
                self.last_run_ms = ms
                return "started"
            started = reply["seq"] if reply is not None else None
            reason, self.last_run_ms, how = self._wait_end(left, right, ms, started, sent_seq, before, t0)
        finally:
            with self._cond:
                self._seen = None
        late = time.monotonic() - t0 - ms / 1000.0
        if how != "event" or late > 1.0:
            self.late_moves.append({"ms": ms, "late_s": round(late, 2), "reason": reason, "how": how,
                                    "run_ms": self.last_run_ms})
            del self.late_moves[:-200]
        return reason

    def _wait_end(self, left, right, ms, started, sent_seq, before, t0):
        """-> (reason, ms the wheels ran, how we know: event | status | none)"""
        up0 = before.get("up_ms")
        with self._cond:
            while True:
                after = started if started is not None else sent_seq
                # only messages the board sent after it accepted this move: an old "done" is not this one's
                for ev in self._events:
                    if ev.get("event") in ("MOVE_DONE", "OBSTACLE", "EDGE", "CONTACT") and ev["seq"] > after:
                        if started is None and not any(s.get("moving") and s["seq"] < ev["seq"] for s in self._seen):
                            continue
                        self._events.remove(ev)
                        reason = ev.get("reason", "move_done") if ev["event"] == "MOVE_DONE" else ev["event"].lower()
                        if reason in ("time", "move_done"):
                            return reason, ms, "event"
                        return reason, self._ran(ms, up0, after, t0), "event"
                seen = [s for s in self._seen if s["seq"] > after]
                went = started is not None or any(s.get("moving") for s in seen)
                idle = []                                  # statuses since the wheels stopped
                for s in seen:
                    idle = [] if s.get("moving") else idle + [s]
                if went and len(idle) >= 2:                # standing still, and the end message never came
                    ran = self._ran(ms, up0, after, t0)
                    why = self._why_idle(idle[0], left, right)
                    up = idle[0].get("up_ms")
                    if why is None:
                        full = up is None or up0 is None or up - up0 >= ms
                        why = "time" if full else "stopped"
                    return why, ms if why == "time" else ran, "status"
                now = time.monotonic()
                overdue = now - t0 - ms / 1000.0
                up = seen[-1].get("up_ms") if seen else None
                first = next((s["up_ms"] for s in seen if s.get("moving") and s.get("up_ms") is not None), None)
                lost = (overdue > 1.0 and now - self._heard > SILENT_S) or overdue > FROZEN_S
                lost = lost or (not went and overdue > DRV_ACK_S)
                if up is None:
                    lost = lost or overdue > SILENT_S
                elif first is not None:
                    lost = lost or up - first > ms + OVERRUN_MS
                if lost:
                    break
                self._cond.wait(0.05)
            # an accepted move runs its time on the board even if we cannot hear it
            ran = ms if went and now - self._heard > SILENT_S else self._ran(ms, up0, after, t0) if went else 0
        self.stop()
        return "timeout", ran, "none"

    def _ran(self, ms, up0, after, t0):
        """How long the wheels have run since the move was accepted, by the board's clock if it told us."""
        seen = [s for s in self._seen if s["seq"] > after and s.get("up_ms") is not None]
        on = [s["up_ms"] for s in seen if s.get("moving")]
        off = next((s["up_ms"] for s in seen if not s.get("moving") and (not on or s["up_ms"] >= on[0])), None)
        if on:
            start = on[0] if up0 is None or up0 > on[0] else (up0 + on[0]) / 2.0
            end = on[-1] if off is None or off < on[-1] else (on[-1] + off) / 2.0
            ran = end - start
        elif up0 is not None and off is not None and off >= up0:
            ran = (off - up0) / 2.0
        else:
            ran = (time.monotonic() - t0) * 1000.0
        return int(max(0, min(ms, ran)))

    def _why_idle(self, s, left, right):
        """Why the board stopped the wheels, from its sensors; None = no sensor asks for a stop."""
        if s.get("estop"):
            return "estop"
        fwd = (left > 0 and right >= 0) or (right > 0 and left >= 0)
        back = (left < 0 and right <= 0) or (right < 0 and left <= 0)
        prox, on = s.get("prox"), s.get("prox_en")
        if prox is not None and on is not None:
            if ~prox & on & (0b00011 if fwd else 0b01100 if back else 0b01111):
                return "edge"
            if fwd and prox & on & 0b10000:
                return "contact"
        if fwd and s.get("dist_cm") is not None and s.get("limit_cm") is not None and s["dist_cm"] < s["limit_cm"]:
            return "obstacle"
        return None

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
