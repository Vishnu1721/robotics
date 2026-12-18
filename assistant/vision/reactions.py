"""Observations → permitted simulated gestures.

Rules fire on *changes* (something appears) and respect a cooldown. Every triggered action goes
through `Brain.run_action` → registry validation → RobotController, exactly like a typed command.
If the robot is busy, the reaction is skipped (logged), never queued.

Default rules (image coordinates; a camera on the robot looks at the scene, so a person on the
image's left stands on the robot's left side):
  person appears          → greet, with the arm on the person's side
  red object appears      → raise_hand ("I see the red object!")
"""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass, field

from .detect import Detection


@dataclass
class Rule:
    name: str
    label: str  # detection label that must APPEAR (absent before, present now)
    action: str  # registry action name
    say: str
    args: Callable[[Detection], dict] = lambda d: {}
    cooldown_s: float = 10.0


def _side_arm(d: Detection) -> dict:
    return {"arm": "left" if d.region == "left" else "right"}


DEFAULT_RULES = [
    Rule("greet_person", "person", "greet", "Hello! Nice to see you.", _side_arm),
    Rule("red_object", "red_object", "raise_hand", "I see a red object!", _side_arm),
]


@dataclass
class ReactionEngine:
    brain: object  # assistant.brain.agent.Brain (uses run_action + controller + log)
    rules: list[Rule] = field(default_factory=lambda: list(DEFAULT_RULES))
    confirm_frames: int = 1  # frames a label must be seen before it counts (2+ for live camera)
    clock: Callable[[], float] = time.monotonic
    _seen: dict[str, int] = field(default_factory=dict)
    _present: set[str] = field(default_factory=set)
    _last_fired: dict[str, float] = field(default_factory=dict)

    def step(self, dets: list[Detection]) -> list[dict]:
        labels = {d.label for d in dets}
        for lab in labels:
            self._seen[lab] = self._seen.get(lab, 0) + 1
        for lab in list(self._seen):
            if lab not in labels:
                self._seen.pop(lab)
        now_present = {lab for lab, n in self._seen.items() if n >= self.confirm_frames}
        appeared = now_present - self._present
        self._present = now_present

        fired = []
        for rule in self.rules:
            if rule.label not in appeared:
                continue
            now = self.clock()
            if now - self._last_fired.get(rule.name, -1e9) < rule.cooldown_s:
                self.brain.log.event("vision.cooldown", rule=rule.name)
                continue
            if self.brain.controller.busy:
                self.brain.log.event("vision.skip_busy", rule=rule.name)
                continue
            target = max((d for d in dets if d.label == rule.label), key=lambda d: d.area)
            res = self.brain.run_action(rule.action, rule.args(target), origin="vision")
            self._last_fired[rule.name] = now
            self.brain.log.event(
                "vision.reaction",
                rule=rule.name,
                action=rule.action,
                target=target.as_dict(),
                ok=res.get("ok"),
            )
            fired.append(
                {
                    "rule": rule.name,
                    "action": rule.action,
                    "say": rule.say,
                    "target": target,
                    "result": res,
                }
            )
        return fired
