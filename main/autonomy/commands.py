"""Natural-language command parser: turns phrases like "turn left", "go forward 30 centimeters",
"pick bottle five" or "place it on platform 12" into structured action dicts.

The parser is deliberately rule based (fast, offline, predictable).  Its output is only a *request*:
every action still goes through the safety validator before anything moves.
"""
import re

WORD_NUMBERS = {
    "zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7, "eight": 8,
    "nine": 9, "ten": 10, "eleven": 11, "twelve": 12, "thirteen": 13, "fourteen": 14, "fifteen": 15,
    "sixteen": 16, "seventeen": 17, "eighteen": 18, "nineteen": 19, "twenty": 20,
    "to": 2, "too": 2, "for": 4, "ate": 8,       # common speech-recognition confusions in a numeric slot
}
TENS = {"thirty": 30, "forty": 40, "fifty": 50, "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90}


def normalize(text):
    t = text.lower().strip()
    t = re.sub(r"[^a-z0-9 ]", " ", t)
    return re.sub(r"\s+", " ", t).strip()


def _numbers_to_digits(t):
    """Replace number words by digits only where a number is plausible (after bottle/platform/slot/number
    or before a unit), so that 'go for it' is not turned into 'go 4 it'."""
    words = t.split()
    out = []
    for i, w in enumerate(words):
        prev = words[i - 1] if i else ""
        nxt = words[i + 1] if i + 1 < len(words) else ""
        slot_ctx = prev in ("bottle", "platform", "slot", "number", "station", "on", "to") and w in WORD_NUMBERS
        unit_ctx = nxt in ("cm", "centimeters", "centimeter", "degrees", "degree", "seconds", "second", "steps", "step")
        if w in TENS and (slot_ctx or unit_ctx or True):
            if nxt in WORD_NUMBERS and WORD_NUMBERS[nxt] < 10 and nxt not in ("to", "too", "for", "ate"):
                out.append(str(TENS[w] + WORD_NUMBERS[nxt]))
                words[i + 1] = "_"
            else:
                out.append(str(TENS[w]))
        elif w == "_":
            continue
        elif w in WORD_NUMBERS and w not in ("to", "too", "for", "ate") and (slot_ctx or unit_ctx or prev in ("bottle", "platform", "slot", "number")):
            out.append(str(WORD_NUMBERS[w]))
        elif w in ("to", "too", "for", "ate") and prev in ("bottle", "platform", "slot", "number") and nxt == "":
            out.append(str(WORD_NUMBERS[w]))
        elif w in WORD_NUMBERS and unit_ctx:
            out.append(str(WORD_NUMBERS[w]))
        else:
            out.append(w)
    return " ".join(out)


def _amount(t):
    """Return (value, unit) for '30 cm', '45 degrees', '2 seconds', or (None, None)."""
    m = re.search(r"(\d+(?:\.\d+)?)\s*(cm|centimeters?|degrees?|seconds?|steps?)\b", t)
    if not m:
        return None, None
    unit = m.group(2)
    unit = "cm" if unit.startswith(("cm", "centi")) else "deg" if unit.startswith("degree") else \
        "s" if unit.startswith("second") else "steps"
    return float(m.group(1)), unit


def _number_after(t, key):
    m = re.search(rf"\b{key}\s+(?:number\s+)?(\d{{1,2}})\b", t)
    return int(m.group(1)) if m else None


def parse_command(text):
    """Return an action dict or None if nothing was understood."""
    if not text or not text.strip():
        return None
    t = _numbers_to_digits(normalize(text))
    words = set(t.split())

    def has(*phrases):
        return any(re.search(rf"\b{re.escape(p)}\b", t) for p in phrases)

    if has("reset emergency", "clear emergency", "release emergency"):
        return {"type": "clear_estop", "text": text}
    if has("emergency stop", "emergency", "e stop", "estop"):
        return {"type": "estop", "text": text}
    if has("stop mission", "end mission", "abort mission", "cancel mission", "stop the mission"):
        return {"type": "mission", "op": "stop", "text": text}
    if has("return home", "go home", "come home", "come back", "return to base", "go back home"):
        return {"type": "mission", "op": "return_home", "text": text}
    if has("stop", "halt", "freeze", "hold on", "wait", "brake"):
        return {"type": "stop", "text": text}
    if has("pause"):
        return {"type": "mission", "op": "pause", "text": text}
    if has("resume", "continue"):
        return {"type": "mission", "op": "resume", "text": text}
    if has("start mission", "begin mission", "start sorting", "start the mission", "begin", "start"):
        return {"type": "mission", "op": "start", "text": text}
    if has("auto", "automatic", "autonomous", "auto mode"):
        return {"type": "mode", "mode": "auto", "text": text}
    if has("manual", "take control", "manual mode"):
        return {"type": "mode", "mode": "manual", "text": text}
    if has("status", "report", "battery"):
        return {"type": "status", "text": text}
    if has("scan", "radar", "look around"):
        return {"type": "scan", "text": text}

    value, unit = _amount(t)
    if has("pick", "pick up", "grab", "take", "grasp"):
        return {"type": "pick", "number": _number_after(t, "bottle") or _number_after(t, "object")
                or _number_after(t, "number"), "text": text}
    if has("drop", "release", "put down", "place", "let go"):
        return {"type": "drop", "platform": _number_after(t, "platform") or _number_after(t, "slot")
                or _number_after(t, "on") or _number_after(t, "to"), "text": text}
    if has("open") and has("gripper", "hand", "claw"):
        return {"type": "gripper", "state": "open", "text": text}
    if has("close") and has("gripper", "hand", "claw"):
        return {"type": "gripper", "state": "close", "text": text}
    if has("arm") and has("home", "rest", "fold"):
        return {"type": "arm_pose", "pose": "home", "text": text}
    if has("home", "rest position", "fold arm"):
        return {"type": "arm_pose", "pose": "home", "text": text}
    if has("arm up", "raise arm", "lift"):
        return {"type": "arm_pose", "pose": "carry", "text": text}
    if has("arm down", "lower arm", "reach"):
        return {"type": "arm_pose", "pose": "pick_ready", "text": text}

    if has("backward", "backwards", "back", "reverse", "go back", "move back"):
        return _drive("back", value, unit, text)
    if has("forward", "forwards", "ahead", "straight", "advance", "go"):
        return _drive("forward", value, unit, text)
    if has("left", "turn left", "rotate left"):
        return _drive("left", value, unit, text)
    if has("right", "turn right", "rotate right"):
        return _drive("right", value, unit, text)
    return None


def _drive(direction, value, unit, text):
    a = {"type": "drive", "direction": direction, "text": text, "ms": None, "distance_cm": None, "angle_deg": None}
    if value is not None:
        if unit == "cm":
            a["distance_cm"] = value
        elif unit == "deg":
            a["angle_deg"] = value
        elif unit == "s":
            a["ms"] = int(value * 1000)
        elif unit == "steps":
            a["ms"] = int(value * 250)
    return a


# phrases the offline speech recogniser (Vosk) is restricted to -> far better accuracy on a small vocabulary
GRAMMAR_WORDS = [
    "forward", "backward", "back", "reverse", "left", "right", "turn", "go", "move", "ahead", "stop", "halt",
    "pick", "pick up", "grab", "drop", "place", "release", "open", "close", "gripper", "arm", "up", "down",
    "home", "auto", "automatic", "manual", "start", "begin", "pause", "resume", "emergency", "status", "scan",
    "bottle", "platform", "slot", "number", "degrees", "centimeters", "seconds", "on", "the", "to",
    "mission", "report", "object", "return", "come", "mode",
    *[w for w in WORD_NUMBERS if w not in ("to", "too", "for", "ate")], *TENS, "[unk]",
]
