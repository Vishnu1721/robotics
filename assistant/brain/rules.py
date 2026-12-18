"""Offline rule-based brain: keyword intents → (reply, action requests). No network needed.

Used when no LLM key is configured, or when the LLM fails/times out. The action requests it
returns go through exactly the same registry validation as LLM tool calls.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field

from .persona import NAME

NUMBERS = {
    "once": 1,
    "one": 1,
    "twice": 2,
    "two": 2,
    "three": 3,
    "thrice": 3,
    "four": 4,
    "five": 5,
    "six": 6,
    "ten": 10,
}


@dataclass
class Plan:
    text: str
    calls: list[tuple[str, dict]] = field(default_factory=list)


def _arm(t: str) -> dict:
    return {"arm": "left"} if re.search(r"\bleft\b", t) else {}


def _count(t: str) -> int | None:
    m = re.search(r"\b(\d+)\s*(?:times|x)\b", t) or re.search(r"\bwave\s+(\d+)\b", t)
    if m:
        return int(m.group(1))
    for word, n in NUMBERS.items():
        if re.search(rf"\b{word}\b", t):
            return n
    return None


def plan(text: str, user_name: str | None = None) -> Plan:
    t = text.lower().strip()
    hi = f"Hi {user_name}!" if user_name else "Hi there!"

    if re.search(r"\b(stop|cancel|halt|freeze|enough)\b", t):
        return Plan("Okay, stopping.", [("cancel", {})])
    if re.search(r"\bwav(e|ing)\b", t):
        args = _arm(t)
        n = _count(t)
        if n is not None:
            args["times"] = n  # may be out of range → the registry rejects it, we report that
        return Plan(f"Sure, waving{f' {n} times' if n else ''}!", [("wave", args)])
    if re.search(r"\b(raise|lift|put up)\b.*\b(hand|arm)\b|\bhands? up\b", t):
        return Plan("Raising my hand.", [("raise_hand", _arm(t))])
    if re.search(r"\b(lower|put down|rest|relax|arms? down|hands? down)\b", t):
        return Plan("Lowering my arms.", [("lower_hands", {})])
    if re.search(r"\b(hello|hi|hey|greet|good (morning|afternoon|evening)|nice to meet)\b", t):
        return Plan(f"{hi} I'm {NAME}, nice to meet you.", [("greet", _arm(t))])
    if re.search(r"\bjoints?\b", t):
        return Plan("Here are my arm joints.", [("get_joints", {"filter": "shoulder"})])
    if re.search(r"\b(status|what are you doing|are you busy|how are you)\b", t):
        return Plan("Let me check my status.", [("get_status", {})])
    if re.search(r"\bmy name is|call me\b", t) and user_name:
        return Plan(f"Nice to meet you, {user_name}!", [])
    if re.search(r"\b(what can you do|help|abilities)\b", t):
        return Plan("I can greet you, wave, raise or lower a hand, and tell you my status.")
    if re.search(r"\b(walk|run|dance|jump|pick|grab|kick|sit)\b", t):
        return Plan("I can't do that yet, I'm on a stand. I can wave or raise a hand though!")
    return Plan("Sorry, I didn't catch that. Try asking me to wave or raise a hand.")
