"""Allowed-action registry: the ONLY actions anyone (keyboard, LLM, vision, voice) may request.

Every request goes through `validate(name, args)` before anything runs:
  * the action must exist in REGISTRY,
  * only declared arguments, with the right type, inside min/max, from the enum,
  * missing arguments get their defaults.
Gesture actions are then validated a second time by Practice 1 (joint limits, speed limits).

`tool_schemas()` turns the same registry into LLM tool definitions (JSON Schema).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any


class ActionValidationError(ValueError):
    """The requested action or its arguments are not allowed."""


@dataclass(frozen=True)
class Param:
    name: str
    type: str  # "integer" | "number" | "string"
    description: str
    default: Any
    minimum: float | None = None
    maximum: float | None = None
    enum: tuple[str, ...] | None = None

    def schema(self) -> dict:
        s: dict[str, Any] = {"type": self.type, "description": self.description}
        if self.minimum is not None:
            s["minimum"] = self.minimum
        if self.maximum is not None:
            s["maximum"] = self.maximum
        if self.enum:
            s["enum"] = list(self.enum)
        return s

    def check(self, value: Any) -> Any:
        if self.type == "string":
            if not isinstance(value, str):
                raise ActionValidationError(f"{self.name} must be a string")
            if self.enum and value not in self.enum:
                raise ActionValidationError(f"{self.name} must be one of {list(self.enum)}")
            return value
        if isinstance(value, bool) or not isinstance(value, int | float):
            # accept numeric strings from the keyboard ("3"), nothing else
            try:
                value = float(value) if self.type == "number" else int(str(value))
            except (TypeError, ValueError):
                raise ActionValidationError(f"{self.name} must be a {self.type}") from None
        if self.type == "integer":
            if float(value) != int(value):
                raise ActionValidationError(f"{self.name} must be a whole number")
            value = int(value)
        else:
            value = float(value)
            if not math.isfinite(value):
                raise ActionValidationError(f"{self.name} must be finite")
        if self.minimum is not None and value < self.minimum:
            raise ActionValidationError(f"{self.name}={value} is below {self.minimum}")
        if self.maximum is not None and value > self.maximum:
            raise ActionValidationError(f"{self.name}={value} is above {self.maximum}")
        return value


ARM = Param("arm", "string", "which arm to use", "right", enum=("right", "left"))


@dataclass(frozen=True)
class ActionSpec:
    name: str
    description: str
    kind: str  # "gesture" (moves the simulated robot) | "query" (read-only) | "control"
    params: tuple[Param, ...] = ()
    gesture: str | None = None  # Practice 1 gesture name
    fixed: dict = field(default_factory=dict)  # gesture params that callers can't change

    def gesture_params(self, args: dict) -> dict:
        return {**self.fixed, **args}


REGISTRY: dict[str, ActionSpec] = {
    s.name: s
    for s in [
        ActionSpec(
            "greet",
            "Greet someone: raise an arm and wave twice.",
            "gesture",
            (ARM,),
            gesture="greeting",
            fixed={"cycles": 2},
        ),
        ActionSpec(
            "wave",
            "Wave an arm a chosen number of times.",
            "gesture",
            (Param("times", "integer", "number of waves", 3, 1, 5), ARM),
            gesture="greeting",
        ),
        ActionSpec(
            "raise_hand", "Raise one hand and keep it up.", "gesture", (ARM,), gesture="raise_hand"
        ),
        ActionSpec(
            "lower_hands", "Lower both arms back to the rest pose.", "gesture", gesture="home"
        ),
        ActionSpec(
            "get_status", "Report what the robot is doing and the last action result.", "query"
        ),
        ActionSpec(
            "get_joints",
            "List joint angles (rad), limits and velocities.",
            "query",
            (Param("filter", "string", "substring of joint names, e.g. 'right_' or 'elbow'", ""),),
        ),
        ActionSpec(
            "cancel", "Stop the current movement safely (robot holds its position).", "control"
        ),
    ]
}

# Registry argument name → Practice 1 gesture parameter name
_RENAME = {"times": "cycles"}


@dataclass(frozen=True)
class ValidatedCall:
    name: str
    args: dict
    spec: ActionSpec

    def gesture_params(self) -> dict:
        return self.spec.gesture_params({_RENAME.get(k, k): v for k, v in self.args.items()})


def validate(name: str, args: dict | None = None) -> ValidatedCall:
    if name not in REGISTRY:
        raise ActionValidationError(f"action {name!r} is not allowed; allowed: {sorted(REGISTRY)}")
    spec = REGISTRY[name]
    args = dict(args or {})
    known = {p.name for p in spec.params}
    unknown = set(args) - known
    if unknown:
        raise ActionValidationError(f"{name}: unknown argument(s) {sorted(unknown)}")
    clean = {p.name: p.check(args.get(p.name, p.default)) for p in spec.params}
    return ValidatedCall(name, clean, spec)


def tool_schemas() -> list[dict]:
    """Registry as LLM tool definitions (Anthropic Messages API `tools` format)."""
    return [
        {
            "name": s.name,
            "description": s.description,
            "input_schema": {
                "type": "object",
                "properties": {p.name: p.schema() for p in s.params},
                "required": [],
                "additionalProperties": False,
            },
        }
        for s in REGISTRY.values()
    ]
