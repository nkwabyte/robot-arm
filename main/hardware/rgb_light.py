"""RGB status light: different colours while moving, solid red when stopped (from the robot document)."""
import threading
import time

COLOURS = {
    "stopped": (1, 0, 0), "estop": (1, 0, 0),             # red
    "forward": (0, 1, 0),                                 # green
    "backward": (1, 0.45, 0),                             # orange
    "left": (0, 0, 1), "right": (0, 1, 1),                # blue / cyan
    "searching": (0.6, 0, 1),                             # purple
    "arm": (1, 1, 0),                                     # yellow while the arm moves
    "manual_idle": (0, 0, 0.4),
    "done": (1, 1, 1),
    "off": (0, 0, 0),
}
BLINK = {"estop": 0.25, "low_battery": 0.5}


class StatusLight:
    def __init__(self, cfg):
        r = cfg["rgb"]
        self.state = "stopped"
        self.rgb = COLOURS["stopped"]
        self._led = None
        self.simulated = True
        if r.get("backend") == "gpio" and not cfg.get("simulate"):
            try:
                from gpiozero import RGBLED
                p = r["pins"]
                self._led = RGBLED(red=p["red"], green=p["green"], blue=p["blue"], active_high=not r.get("common_anode"))
                self.simulated = False
            except Exception as exc:                      # no GPIO library / not a Pi
                print(f"[rgb] GPIO unavailable ({exc}); status light disabled")
        self._lock = threading.Lock()
        self._blink = None
        self._run = True
        threading.Thread(target=self._blinker, daemon=True).start()
        self.set("stopped")

    def _apply(self, colour):
        self.rgb = colour
        if self._led is not None:
            self._led.color = colour

    def set(self, state):
        with self._lock:
            self.state = state
            self._blink = BLINK.get(state)
            colour = COLOURS.get(state, COLOURS["stopped"]) if state != "low_battery" else (1, 0, 0)
            self._apply(colour)

    def _blinker(self):
        on = True
        while self._run:
            period = self._blink
            if period:
                on = not on
                with self._lock:
                    base = COLOURS.get(self.state, (1, 0, 0)) if self.state != "low_battery" else (1, 0, 0)
                    self._apply(base if on else (0, 0, 0))
                time.sleep(period)
            else:
                time.sleep(0.1)

    def close(self):
        self._run = False
        if self._led is not None:
            self._led.off()
            self._led.close()
