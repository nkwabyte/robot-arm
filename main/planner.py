"""AI decision layer: Ollama (Qwen2.5) turns an operator goal or the current situation into HIGH-LEVEL actions.

The model never controls motors or servos. It may only return actions from HIGH_LEVEL_ACTIONS; each one is
checked by `validate_plan` (whitelist, argument types/ranges, rate limit), then executed through
RobotController.request(..., source="ai"), where the SafetyGuard applies all normal rules plus the AI rules
(an "ai" source may not drive, move the arm, or clear an emergency stop).

If Ollama is not running the same console works with a small rule-based planner, so the dashboard is usable
offline and the behaviour is predictable for testing.
"""
import json
import re
import time
from collections import deque

from .commands import parse_command

try:
    import requests
except ImportError:                       # pragma: no cover
    requests = None

HIGH_LEVEL_ACTIONS = {
    "start_mission":  {"args": {"targets": "list[int] optional"}, "doc": "start sorting (all bottles or only targets)"},
    "pause_mission":  {"args": {}, "doc": "pause the mission"},
    "resume_mission": {"args": {}, "doc": "resume a paused mission"},
    "stop_mission":   {"args": {}, "doc": "stop the mission and the motors"},
    "return_home":    {"args": {}, "doc": "drive back to the start position (A* around obstacles)"},
    "pick_object":    {"args": {"number": "int"}, "doc": "sort only this bottle number"},
    "set_mode":       {"args": {"mode": "auto|manual"}, "doc": "switch control mode"},
    "status_report":  {"args": {}, "doc": "speak and show a status summary"},
    "wait":           {"args": {"seconds": "number 0-30"}, "doc": "do nothing for a while"},
}
MAX_STEPS = 4

SYSTEM_PROMPT = (
    "You are the high-level planner of a small sorting robot. It finds bottles labelled with handwritten numbers "
    "and puts each on the platform slot with the same number. You do NOT control motors or servos. Reply ONLY "
    'with JSON: {"plan": [{"action": "<name>", "args": {...}}], "say": "<one short sentence for the operator>"} '
    f"using at most {MAX_STEPS} actions from this list: "
    + json.dumps({k: v["args"] for k, v in HIGH_LEVEL_ACTIONS.items()})
    + ". If the request is unsafe or not possible, return an empty plan and explain in 'say'."
)


def validate_plan(plan, valid_numbers=None):
    """Whitelist + argument check. Returns (clean_steps, rejected[(step, reason)])."""
    clean, rejected = [], []
    if not isinstance(plan, list):
        return [], [(plan, "plan is not a list")]
    for step in plan[:MAX_STEPS]:
        if not isinstance(step, dict) or step.get("action") not in HIGH_LEVEL_ACTIONS:
            rejected.append((step, "not an allowed high-level action"))
            continue
        a, args = step["action"], step.get("args") or {}
        if not isinstance(args, dict):
            rejected.append((step, "args must be an object"))
            continue
        out = {"action": a, "args": {}}
        try:
            if a == "pick_object":
                n = int(args["number"])
                if valid_numbers and n not in valid_numbers:
                    raise ValueError(f"{n} is not a valid bottle number")
                out["args"]["number"] = n
            elif a == "start_mission" and args.get("targets"):
                t = sorted({int(x) for x in args["targets"]})
                if valid_numbers and any(n not in valid_numbers for n in t):
                    raise ValueError("unknown bottle number in targets")
                out["args"]["targets"] = t
            elif a == "set_mode":
                if args.get("mode") not in ("auto", "manual"):
                    raise ValueError("mode must be auto or manual")
                out["args"]["mode"] = args["mode"]
            elif a == "wait":
                out["args"]["seconds"] = max(0.0, min(30.0, float(args.get("seconds", 1))))
        except (KeyError, TypeError, ValueError) as exc:
            rejected.append((step, f"bad arguments: {exc}"))
            continue
        clean.append(out)
    if len(plan) > MAX_STEPS:
        rejected.append((plan[MAX_STEPS:], f"more than {MAX_STEPS} steps"))
    return clean, rejected


def to_controller_action(step):
    """High-level step -> controller action (all validated again by the SafetyGuard)."""
    a, args = step["action"], step["args"]
    return {
        "start_mission": lambda: {"type": "mission", "op": "start", **({"targets": args["targets"]} if args.get("targets") else {})},
        "pause_mission": lambda: {"type": "mission", "op": "pause"},
        "resume_mission": lambda: {"type": "mission", "op": "resume"},
        "stop_mission": lambda: {"type": "mission", "op": "stop"},
        "return_home": lambda: {"type": "mission", "op": "return_home"},
        "pick_object": lambda: {"type": "mission", "op": "start", "targets": [args["number"]]},
        "set_mode": lambda: {"type": "mode", "mode": args["mode"]},
        "status_report": lambda: {"type": "status"},
        "wait": lambda: None,
    }[a]()


def rule_plan(text):
    """Offline planner: understand the same phrases as the voice commands, plus 'sort bottles 1 and 3'."""
    t = text.lower()
    nums = [int(x) for x in re.findall(r"\b(\d{1,2})\b", t)]
    if re.search(r"\b(home|go back|return)\b", t):
        return [{"action": "return_home", "args": {}}], "Returning to the start position."
    if re.search(r"\b(sort|deliver|arrange|pick|fetch|bring)\b", t) and nums:
        if len(nums) == 1:
            return [{"action": "pick_object", "args": {"number": nums[0]}}], f"Sorting bottle {nums[0]} only."
        return [{"action": "start_mission", "args": {"targets": nums}}], f"Sorting bottles {nums}."
    a = parse_command(text)
    if a is None:
        return [], "I can only plan missions: try 'sort all bottles', 'deliver bottle 2', 'return home', 'status'."
    if a["type"] == "mission":
        name = {"start": "start_mission", "pause": "pause_mission", "resume": "resume_mission",
                "stop": "stop_mission"}.get(a["op"], "status_report")
        return [{"action": name, "args": {}}], f"{name.replace('_', ' ').capitalize()}."
    if a["type"] == "mode":
        return [{"action": "set_mode", "args": {"mode": a["mode"]}}], f"Switching to {a['mode']} mode."
    if a["type"] in ("status",):
        return [{"action": "status_report", "args": {}}], "Status report."
    if a["type"] in ("stop", "estop"):
        return [{"action": "stop_mission", "args": {}}], "Stopping."
    return [], "Driving and arm moves are manual-only; the planner does not move motors."


class AIPlanner:
    def __init__(self, cfg):
        c = cfg.get("llm", {})
        self.cfg = cfg
        self.enabled = bool(c.get("ollama_enabled", False)) and requests is not None
        self.url = c.get("ollama_url", "http://127.0.0.1:11434/api/chat")
        self.model = c.get("ollama_model", "qwen2.5:1.5b")
        self.timeout = float(c.get("timeout_s", 20))
        self.min_gap = float(c.get("min_gap_s", 2.0))
        self.log = deque(maxlen=40)
        self._last = 0.0

    @property
    def backend(self):
        return f"ollama:{self.model}" if self.enabled else "rule-based (Ollama disabled)"

    def _ask_llm(self, text, situation):
        msg = [{"role": "system", "content": SYSTEM_PROMPT},
               {"role": "user", "content": f"Robot situation: {json.dumps(situation, default=str)[:1500]}\nOperator: {text}"}]
        r = requests.post(self.url, json={"model": self.model, "stream": False, "format": "json", "messages": msg,
                                          "options": {"temperature": 0.1, "num_predict": 200}}, timeout=self.timeout)
        r.raise_for_status()
        out = json.loads(r.json()["message"]["content"])
        return out.get("plan", []), str(out.get("say", ""))[:200]

    def plan(self, text, situation, valid_numbers=None):
        if time.time() - self._last < self.min_gap:
            return {"ok": False, "reason": "planner busy - wait a moment", "plan": [], "rejected": []}
        self._last = time.time()
        source = self.backend
        try:
            raw, say = self._ask_llm(text, situation) if self.enabled else rule_plan(text)
        except Exception as exc:                       # LLM down / bad JSON: fall back, never guess
            raw, say = rule_plan(text)
            source = f"rule-based (LLM error: {type(exc).__name__})"
        clean, rejected = validate_plan(raw, valid_numbers)
        entry = {"t": time.time(), "input": text, "source": source, "say": say, "plan": clean,
                 "rejected": [{"step": s, "reason": r} for s, r in rejected]}
        self.log.append(entry)
        return {"ok": True, **entry}
