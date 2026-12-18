"""Conversation memory: the last N turns plus a few remembered facts (kept in RAM only)."""

from __future__ import annotations

import re
from dataclasses import dataclass, field

# Phrase is case-insensitive; the name itself must be Capitalised ("I am going" is not a name).
_NAME_RE = re.compile(r"\b(?i:my name is|i am|i'm|call me)\s+([A-Z][a-zA-Z'-]{1,30})\b")
_NOT_NAMES = {
    "fine",
    "good",
    "ok",
    "okay",
    "here",
    "back",
    "ready",
    "sorry",
    "not",
    "tired",
    "happy",
}


@dataclass
class Memory:
    max_turns: int = 8  # user+assistant pairs kept for context
    turns: list[dict] = field(
        default_factory=list
    )  # [{"role": "user"|"assistant", "content": str}]
    facts: dict[str, str] = field(default_factory=dict)

    def add(self, role: str, text: str) -> None:
        self.turns.append({"role": role, "content": text})
        excess = len(self.turns) - 2 * self.max_turns
        if excess > 0:
            del self.turns[:excess]
        if role == "user":
            self._learn(text)

    def _learn(self, text: str) -> None:
        m = _NAME_RE.search(text)
        if m and m.group(1).lower() not in _NOT_NAMES:
            self.facts["user_name"] = m.group(1).capitalize()

    def notes(self) -> str:
        return "\n".join(f"- {k}: {v}" for k, v in self.facts.items())

    def messages(self) -> list[dict]:
        """History in chat format; always starts with a user turn (API requirement)."""
        msgs = list(self.turns)
        while msgs and msgs[0]["role"] != "user":
            msgs.pop(0)
        return msgs
