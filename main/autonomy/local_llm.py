"""Optional local reasoning (Ollama). Advisory only: it can explain a plan or rephrase an unclear spoken request
into one of the allowed simple commands.  Its output is parsed by the rule-based command parser and then goes
through the safety validator like any other request - it can never send motor or servo commands itself."""
import json

try:
    import requests
except ImportError:                                  # pragma: no cover
    requests = None

ALLOWED_PHRASES = [
    "forward", "backward", "turn left", "turn right", "stop", "pick", "drop", "auto mode", "manual mode",
    "start mission", "pause", "resume", "arm up", "arm down", "open gripper", "close gripper", "status",
]


class LocalReasoner:
    def __init__(self, cfg):
        c = cfg.get("llm", {})
        self.enabled = bool(c.get("ollama_enabled", False)) and requests is not None
        self.url = c.get("ollama_url")
        self.model = c.get("ollama_model", "qwen2.5:1.5b")

    def _chat(self, prompt, timeout=12):
        r = requests.post(self.url, json={"model": self.model, "stream": False,
                                          "messages": [{"role": "user", "content": prompt}]}, timeout=timeout)
        r.raise_for_status()
        return r.json()["message"]["content"].strip()

    def interpret(self, text):
        """Map an unclear request to one allowed phrase, or None."""
        if not self.enabled:
            return None
        prompt = ("You translate a spoken request for a small tabletop robot into ONE phrase from this list, or "
                  f"the word NONE if it does not match: {json.dumps(ALLOWED_PHRASES)}. "
                  f"Reply with the phrase only. Request: {text!r}")
        try:
            out = self._chat(prompt).strip().strip('."\'').lower()
        except Exception:
            return None
        return out if out in ALLOWED_PHRASES else None

    def explain(self, mission_snapshot):
        if not self.enabled:
            return "Local LLM disabled; the deterministic mission planner is in control."
        try:
            return self._chat("In one short sentence, explain what this sorting robot is doing now: "
                              f"{json.dumps(mission_snapshot, default=str)}")
        except Exception as exc:
            return f"LLM unavailable ({type(exc).__name__}); deterministic planner retained."
