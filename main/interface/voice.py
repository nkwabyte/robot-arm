"""Speech input from the webcam's built-in microphone using Vosk (offline).  Recognised text is handed to a
callback; the app turns it into a validated action (so a misheard word can never bypass the safety layer).

    pip install vosk sounddevice
    download a small model, e.g. vosk-model-small-en-us-0.15, into output/models/

If Vosk or the microphone is unavailable the listener simply reports why and the robot keeps working (use the
web page's command box or --console instead).
"""
import json
import queue
import threading

from ..autonomy.commands import GRAMMAR_WORDS
from ..core.settings import resolve


class VoiceListener:
    def __init__(self, cfg, callback):
        self.cfg, self.callback = cfg, callback
        self.v = cfg["voice"]
        self.running = False
        self.status = "disabled"

    def start(self):
        if not self.v.get("enabled"):
            return False
        try:
            import sounddevice as sd
            from vosk import KaldiRecognizer, Model, SetLogLevel
        except ImportError as exc:
            self.status = f"unavailable ({exc.name} not installed)"
            print(f"[voice] {self.status}")
            return False
        model_path = resolve(self.cfg, self.v["vosk_model_path"])
        if not model_path.exists():
            self.status = f"model not found at {model_path}"
            print(f"[voice] {self.status}")
            return False
        SetLogLevel(-1)
        model = Model(str(model_path))
        rate = int(self.v["sample_rate"])
        rec = KaldiRecognizer(model, rate, json.dumps(GRAMMAR_WORDS))   # restricted vocabulary = far fewer errors
        q = queue.Queue()

        def audio_cb(indata, frames, time_info, status):
            q.put(bytes(indata))

        def run():
            try:
                with sd.RawInputStream(samplerate=rate, blocksize=4000, dtype="int16", channels=1,
                                       device=self.v.get("device"), callback=audio_cb):
                    self.status = "listening"
                    while self.running:
                        data = q.get()
                        if rec.AcceptWaveform(data):
                            text = json.loads(rec.Result()).get("text", "").replace("[unk]", "").strip()
                            if text:
                                self.callback(text)
            except Exception as exc:
                self.status = f"stopped: {exc}"
                print(f"[voice] {self.status}")

        self.running = True
        threading.Thread(target=run, daemon=True, name="voice").start()
        return True

    def stop(self):
        self.running = False


class ConsoleInput:
    """Type commands in the terminal (same path as voice): 'turn left', 'stop', 'pick bottle 5' ..."""

    def __init__(self, callback):
        self.callback = callback

    def start(self):
        def run():
            import sys
            for line in sys.stdin:
                line = line.strip()
                if line:
                    self.callback(line)
        threading.Thread(target=run, daemon=True, name="console").start()
