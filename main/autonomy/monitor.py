"""Execution monitor: notices when an AUTO run is going wrong and tells the mission how to recover.

Idea taken from execution monitoring for assistive robots (Park, Hoshi & Kemp, "A Multimodal Anomaly Detector for
Robot-Assisted Feeding Using an LSTM-based Variational Autoencoder", 2017): compare what the sensors show with what
a normal execution of the CURRENT STEP looks like, stop or retry as soon as they disagree, and log every anomaly so
that failures can be counted and studied. Here the checks are simple per-state rules (no training data yet); every
anomaly is written to the `events` table (kind "anomaly") so a learned detector can be trained later.

Failures covered (the mission calls the matching method):
  stuck / slipping        `begin_move` + `end_move` around a drive pulse, `after_move` on the next fresh frame:
                          the camera image barely changed and the ultrasonic distance did not shrink
  target lost             `lost_target`: turn back toward the last bearing before giving up (max N tries)
  wrong number            `number_conflict`: another object with a DIFFERENT confirmed number sits where the
                          robot is about to pick / place, or the target's own read is uncertain
  platform collision      `platform_check`: the ultrasonic is under the minimum place distance after a pulse
  missed grasp            `missed_grasp`: logged here, detected by Mission._verify_pick (camera)

The monitor never moves the robot. It returns a Verdict; the mission decides and sends requests through the
controller and safety guard like any other movement.
"""
import time
from collections import Counter
from dataclasses import dataclass, field

try:
    import cv2
    import numpy as np
except Exception:                                   # unit tests of the rule logic do not need OpenCV
    cv2 = np = None


DEFAULTS = {
    "enabled": True,
    # stuck / slipping
    "stuck_check": True,
    "min_image_change": 2.0,        # mean grey-level change (0-255) expected after a real move
    "min_texture": 0.015,           # edge share needed before the image is trusted as a motion clue
    "min_progress_cm": 1.0,         # a forward pulse with something ahead (< 120 cm) must close at least this much
    "min_pulse_ms": 200,            # shorter pulses are ignored (too little motion to judge)
    "stuck_strikes": 3,             # consecutive no-progress pulses -> stuck
    "stuck_pause_after": 3,         # stuck episodes in one state -> pause the mission for the operator
    # target lost
    "reacquire_tries": 2,           # turns back toward the last bearing before returning to SEARCH
    "reacquire_max_deg": 45.0,
    # wrong number
    "conflict_check": True,
    "conflict_deg": 6.0,            # another numbered object this close to the aim point = conflict
    "min_vote_share": 0.6,          # target's own reads must agree at least this much
    "conflict_retries": 2,          # back-offs before giving up on that pick / place
    # platform collision
    "platform_min_cm": None,        # None = safety.approach_min_cm + 1.5
}


@dataclass
class Verdict:
    ok: bool = True
    failure: str = ""
    reason: str = ""
    action: str = ""
    data: dict = field(default_factory=dict)


OK = Verdict()


def _small_grey(img):
    return cv2.cvtColor(cv2.resize(img, (160, 120), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)


def image_change(a, b):
    """Mean absolute grey difference of two frames on 160x120 copies (about 1 ms on a Pi 5)."""
    if a is None or b is None or cv2 is None:
        return None
    return float(np.mean(cv2.absdiff(_small_grey(a), _small_grey(b))))


def texture(img):
    """Share of edge pixels. A plain wall or empty floor has almost none: the image cannot show motion there."""
    if img is None or cv2 is None:
        return 0.0
    return float(np.mean(cv2.Canny(_small_grey(img), 50, 150) > 0))


class FailureMonitor:
    def __init__(self, cfg, memory=None, say=None):
        self.cfg = dict(DEFAULTS, **(cfg.get("monitor") or {}))
        if self.cfg["platform_min_cm"] is None:
            self.cfg["platform_min_cm"] = float(cfg["safety"]["approach_min_cm"]) + 1.5
        self.mem = memory
        self.say = say or (lambda *a, **k: None)
        self.counts = Counter()
        self.reset()

    # ------------------------------------------------------------------ bookkeeping
    def reset(self):
        """New run."""
        self.counts.clear()
        self._pending = None
        self.strikes = 0
        self.stuck_in_state = Counter()
        self.reacquired = Counter()
        self.conflicts = Counter()
        self.last_seen = {}                          # key -> (bearing_deg, range_cm, time)

    def new_target(self, key=None):
        """A new target was locked on: per-target retry counters start again."""
        self.reacquired.clear()
        self.conflicts.clear()
        self.strikes = 0

    def _report(self, v, state):
        self.counts[v.failure] += 1
        if self.mem is not None:
            try:
                self.mem.event("anomaly", {"failure": v.failure, "state": state, "reason": v.reason,
                                           "action": v.action, **v.data}, "warn")
            except Exception:
                pass
        return v

    def stats(self):
        return dict(self.counts)

    # ------------------------------------------------------------------ 1. stuck / slipping
    def begin_move(self, direction, ms, frame, dist_cm):
        if not (self.cfg["enabled"] and self.cfg["stuck_check"]) or ms < self.cfg["min_pulse_ms"] or frame is None:
            self._pending = None
            return
        self._pending = {"dir": direction, "ms": ms, "frame": frame.copy(), "dist": dist_cm}

    def end_move(self, result):
        """Only pulses that ran their full time are judged (obstacle stops and refusals are other rules)."""
        if self._pending is not None and str(result.get("reason")) not in ("time", "MOVE_DONE", "done"):
            self._pending = None

    def after_move(self, frame, dist_cm, state):
        p, self._pending = self._pending, None
        if p is None or frame is None:
            return OK
        # two independent clues; each is True (moved), False (did not move) or None (cannot tell)
        change = image_change(p["frame"], frame)
        img_clue = None
        if change is not None and texture(p["frame"]) >= float(self.cfg["min_texture"]):
            img_clue = change >= float(self.cfg["min_image_change"])
        dist_clue = None
        if p["dir"] == "forward" and p["dist"] is not None and dist_cm is not None and p["dist"] < 120:
            dist_clue = (p["dist"] - dist_cm) >= float(self.cfg["min_progress_cm"])
        if img_clue or dist_clue:                     # one clear sign of motion is enough
            self.strikes = 0
            return OK
        if img_clue is None and dist_clue is None:    # featureless view and no echo: cannot judge this pulse
            return OK
        self.strikes += 1
        if self.strikes < int(self.cfg["stuck_strikes"]):
            return OK
        self.strikes = 0
        self.stuck_in_state[state] += 1
        pause = self.stuck_in_state[state] >= int(self.cfg["stuck_pause_after"])
        return self._report(Verdict(False, "stuck",
                                    f"no motion after {self.cfg['stuck_strikes']} {p['dir']} pulses "
                                    f"(image change {change if change is None else round(change, 1)}, "
                                    f"distance {p['dist']} -> {dist_cm} cm)",
                                    "pause" if pause else "unstick",
                                    {"direction": p["dir"], "image_change": change}), state)

    # ------------------------------------------------------------------ 2. target lost
    def seen(self, key, det, heading=None):
        """`heading` = the robot's odometry heading (deg, + right) when the target was seen at this bearing."""
        self.last_seen[key] = (det.get("bearing_deg"), det.get("range_cm_est"), time.time(), heading)

    def lost_target(self, key, state, max_age_s=20.0, heading=None):
        """Returns a Verdict whose data['turn_deg'] tells the mission where to look (or action 'search').
        With the robot's current `heading`, the last bearing is corrected for every turn made since the
        sighting: the mission usually turns toward the target before losing it, and a second try comes after
        the first look-back turn, so turning by the raw bearing again overshot by the turns already made."""
        last = self.last_seen.get(key)
        tries = self.reacquired[key]
        if (not self.cfg["enabled"] or last is None or last[0] is None or time.time() - last[2] > max_age_s
                or tries >= int(self.cfg["reacquire_tries"])):
            return self._report(Verdict(False, "target_lost", f"{key} lost from view", "search",
                                        {"tries": tries}), state)
        self.reacquired[key] += 1
        bearing = last[0]
        if heading is not None and len(last) > 3 and last[3] is not None:
            bearing = ((bearing - (heading - last[3]) + 180.0) % 360.0) - 180.0
        lim = float(self.cfg["reacquire_max_deg"])
        turn = max(-lim, min(lim, bearing * 1.3))
        return self._report(Verdict(False, "target_lost",
                                    f"{key} lost from view - looking back toward {bearing:+.0f} deg",
                                    "reacquire", {"turn_deg": turn, "tries": tries + 1}), state)

    # ------------------------------------------------------------------ 3. wrong number
    def number_conflict(self, items, number, aim_deg, state, kind):
        """`items` = obs['bottles'] or obs['markers']. Conflict when another object with a different CONFIRMED
        number is closer to the aim point than the target, or the target's own reads disagree too much."""
        if not (self.cfg["enabled"] and self.cfg["conflict_check"]):
            return OK
        win = float(self.cfg["conflict_deg"])
        tgt = [d for d in items if d.get("stable_number") == number]
        if any(d.get("source") == "workbench" for d in tgt):
            # identity from the registered workbench map, not from reading digits: neighbouring spots on the
            # dense arcs (e.g. 5 / 25 / 208) are expected near the aim line and are not misreads
            return OK
        others = [d for d in items if d.get("stable_number") not in (None, number)
                  and abs(d.get("bearing_deg", 99) - aim_deg) <= win]
        reason = None
        if tgt:
            t = min(tgt, key=lambda d: abs(d["bearing_deg"] - aim_deg))
            if others and min(abs(o["bearing_deg"] - aim_deg) for o in others) < abs(t["bearing_deg"] - aim_deg):
                o = min(others, key=lambda d: abs(d["bearing_deg"] - aim_deg))
                reason = f"{kind} {o['stable_number']} is closer to the aim point than {kind} {number}"
            elif t.get("vote_share") is not None and 0 < t["vote_share"] < float(self.cfg["min_vote_share"]):
                reason = f"{kind} {number} read with only {t['vote_share']:.0%} agreement"
        elif others:
            reason = f"{kind} {others[0]['stable_number']} is where {kind} {number} should be"
        if reason is None:
            return OK
        key = (kind, number)
        self.conflicts[key] += 1
        give_up = self.conflicts[key] > int(self.cfg["conflict_retries"])
        return self._report(Verdict(False, "wrong_number", reason, "give_up" if give_up else "back_off",
                                    {"kind": kind, "number": number}), state)

    # ------------------------------------------------------------------ 4. platform collision
    def platform_check(self, dist_cm, state):
        if not self.cfg["enabled"] or dist_cm is None or dist_cm >= float(self.cfg["platform_min_cm"]):
            return OK
        return self._report(Verdict(False, "platform_collision",
                                    f"platform only {dist_cm:.1f} cm ahead (minimum {self.cfg['platform_min_cm']:.1f})",
                                    "back_off", {"dist_cm": dist_cm}), state)

    # ------------------------------------------------------------------ 5. missed grasp
    def missed_grasp(self, number, reason, state="PICK"):
        return self._report(Verdict(False, "missed_grasp", reason, "retry_pick", {"number": number}), state)
