"""Voice I/O for the FEF-AI4SD bot.

Speech-to-text (first one that is installed wins):
  1. Whisper via faster-whisper (recommended on a Pi 5: `tiny.en` / `base.en`, int8)   pip install faster-whisper
  2. openai-whisper                                                                   pip install openai-whisper
  3. Vosk (small offline model, restricted grammar)                                   pip install vosk
Audio is captured with `sounddevice`; a simple energy gate cuts the stream into utterances (no wake word needed
for the short command list, but a phrase is only accepted if the command parser understands it).

Text-to-speech:
  1. Piper (`piper` binary + an .onnx voice, e.g. en_US-lessac-medium)  -> played with `aplay`
  2. espeak-ng / espeak
  3. no audio: the sentence still appears in the dashboard voice console.

Spoken events required by the spec are produced by `Speaker.event(name)`; repeated events are rate limited so the
robot does not keep saying "Obstacle detected" while it waits.

Recognised text NEVER moves the robot directly: it goes to Robot.handle_text -> command parser -> SafetyGuard.
"""
import json
import queue
import shutil
import subprocess
import tempfile
import threading
import time
from collections import deque
from pathlib import Path

from ..core.settings import resolve

EVENT_PHRASES = {
    "mission_started": "Mission started",
    "object_found": "Object found",
    "object_delivered": "Object delivered",
    "mission_complete": "Mission complete",
    "waiting": "Waiting for command",
    "obstacle": "Obstacle detected",
    "estop": "Emergency stop",
    "returning_home": "Returning home",
    "home": "Home position reached",
    "mission_stopped": "Mission stopped",
    "low_battery": "Battery low",
    "edge": "Table edge detected",
    "supply_low": "Power supply low",
}
EVENT_MIN_GAP_S = {"edge": 4.0, "obstacle": 6.0, "object_found": 4.0, "waiting": 20.0}


class Speaker:
    def __init__(self, cfg):
        v = cfg.get("voice", {})
        self.cfg = cfg
        self.enabled = bool(v.get("tts_enabled", True)) and not cfg.get("simulate")
        self.piper_bin = shutil.which(v.get("piper_bin", "piper"))
        self.piper_model = resolve(cfg, v.get("piper_model", "output/models/piper/en_US-lessac-medium.onnx"))
        self.espeak = shutil.which("espeak-ng") or shutil.which("espeak")
        self.aplay = shutil.which("aplay")
        if self.piper_bin and self.piper_model.exists() and self.aplay:
            self.engine = "piper"
        elif self.espeak:
            self.engine = "espeak"
        else:
            self.engine = "none"
        self.history = deque(maxlen=60)          # what was said (shown in the dashboard voice console)
        self._last = {}
        self._q = queue.Queue(maxsize=8)
        threading.Thread(target=self._worker, daemon=True, name="tts").start()

    def say(self, text):
        self.history.append({"t": time.time(), "dir": "out", "text": text, "engine": self.engine})
        if not self.enabled or self.engine == "none":
            return
        try:
            self._q.put_nowait(text)
        except queue.Full:                      # never block the robot because speech is behind
            pass

    def event(self, name):
        now = time.time()
        if now - self._last.get(name, 0.0) < EVENT_MIN_GAP_S.get(name, 1.5):
            return
        self._last[name] = now
        self.say(EVENT_PHRASES.get(name, name))

    def _worker(self):
        while True:
            text = self._q.get()
            try:
                if self.engine == "piper":
                    with tempfile.NamedTemporaryFile(suffix=".wav") as f:
                        subprocess.run([self.piper_bin, "--model", str(self.piper_model), "--output_file", f.name],
                                       input=text.encode(), timeout=20, check=True,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                        subprocess.run([self.aplay, "-q", f.name], timeout=20)
                elif self.engine == "espeak":
                    subprocess.run([self.espeak, "-s", "150", text], timeout=20,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except Exception as exc:            # speech must never break the robot
                print(f"[tts] {self.engine} failed: {exc}")


class SpeechListener:
    """Microphone -> utterances -> text -> callback(text)."""

    def __init__(self, cfg, callback, speaker=None):
        self.cfg, self.callback, self.speaker = cfg, callback, speaker
        self.v = cfg.get("voice", {})
        self.rate = int(self.v.get("sample_rate", 16000))
        self.running = False
        self.status = "disabled"
        self.engine = None
        self._stt = None

    # ------------------------------------------------------------------ engines
    def _load_engine(self):
        want = self.v.get("engine", "whisper")
        size = self.v.get("whisper_model", "tiny.en")
        if want in ("whisper", "auto"):
            try:
                from faster_whisper import WhisperModel
                m = WhisperModel(size, device="cpu", compute_type="int8",
                                 cpu_threads=int(self.v.get("whisper_threads", 4)))
                self._stt = lambda pcm: " ".join(s.text for s in m.transcribe(
                    pcm, language="en", beam_size=1, vad_filter=True)[0]).strip()
                return "faster-whisper " + size
            except ImportError:
                pass
            try:
                import whisper
                m = whisper.load_model(size)
                self._stt = lambda pcm: m.transcribe(pcm, language="en", fp16=False)["text"].strip()
                return "openai-whisper " + size
            except ImportError:
                pass
        try:                                     # fallback: Vosk
            from vosk import KaldiRecognizer, Model, SetLogLevel

            from ..autonomy.commands import GRAMMAR_WORDS
            path = resolve(self.cfg, self.v.get("vosk_model_path", "output/models/vosk-model-small-en-us-0.15"))
            if not path.exists():
                raise FileNotFoundError(path)
            SetLogLevel(-1)
            model = Model(str(path))

            def stt(pcm):
                rec = KaldiRecognizer(model, self.rate, json.dumps(GRAMMAR_WORDS))
                rec.AcceptWaveform((pcm * 32767).astype("int16").tobytes())
                return json.loads(rec.FinalResult()).get("text", "").replace("[unk]", "").strip()
            self._stt = stt
            return "vosk"
        except Exception:
            return None

    # ------------------------------------------------------------------ capture
    def start(self):
        if not self.v.get("enabled"):
            return False
        try:
            import numpy as np
            import sounddevice as sd
        except ImportError as exc:
            self.status = f"unavailable ({exc.name} not installed)"
            print(f"[voice] {self.status}")
            return False
        self.engine = self._load_engine()
        if self.engine is None:
            self.status = "no speech engine installed (faster-whisper / openai-whisper / vosk)"
            print(f"[voice] {self.status}")
            return False
        gate = float(self.v.get("energy_gate", 0.015))
        max_s, tail_s = float(self.v.get("max_utterance_s", 4.0)), float(self.v.get("silence_tail_s", 0.6))
        block = int(self.rate * 0.1)
        q = queue.Queue()

        def audio_cb(indata, frames, time_info, status):
            q.put(indata[:, 0].copy())

        def run():
            try:
                with sd.InputStream(samplerate=self.rate, blocksize=block, dtype="float32", channels=1,
                                    device=self.v.get("device"), callback=audio_cb):
                    self.status = f"listening ({self.engine})"
                    buf, quiet, talking = [], 0.0, False
                    while self.running:
                        x = q.get()
                        loud = float(np.sqrt(np.mean(x * x))) > gate
                        if loud:
                            talking, quiet = True, 0.0
                        if talking:
                            buf.append(x)
                            if not loud:
                                quiet += 0.1
                            if quiet >= tail_s or len(buf) * 0.1 >= max_s:
                                pcm = np.concatenate(buf).astype("float32")
                                buf, quiet, talking = [], 0.0, False
                                if len(pcm) < self.rate * 0.3:
                                    continue
                                t0 = time.time()
                                text = self._stt(pcm)
                                if text:
                                    if self.speaker:
                                        self.speaker.history.append({"t": time.time(), "dir": "in", "text": text,
                                                                     "engine": self.engine,
                                                                     "stt_s": round(time.time() - t0, 2)})
                                    self.callback(text)
            except Exception as exc:
                self.status = f"stopped: {exc}"
                print(f"[voice] {self.status}")

        self.running = True
        threading.Thread(target=run, daemon=True, name="voice").start()
        return True

    def stop(self):
        self.running = False


def piper_model_hint(cfg):
    p = Path(resolve(cfg, cfg.get("voice", {}).get("piper_model", "output/models/piper/en_US-lessac-medium.onnx")))
    return p if p.exists() else None
