"""Gesture library: name → keyframes, built per robot from validated parameters.

Gestures (all simulation-only):
  greeting  raise one arm, wave `cycles` times, return to where the arm started
  raise_hand  raise one arm into the wave pose and hold it there
  home        all gesture joints back to 0 rad (model zero pose)

G1 wave pose (verified by rendering + FK, see docs/practice1.md):
  right arm: shoulder_roll −1.3 rad (arm out to the side), shoulder_yaw −1.57 rad (forearm up),
             elbow oscillates around 0 rad by ±amplitude (forearm swings in/out = the wave)
  left arm:  mirrored (roll and yaw signs flipped)
Two-link arm: shoulder 1.2 rad, elbow 0.8 ± amplitude (same pattern as chapter-1 MockRobot.wave).
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

from .adapter import RobotAdapter
from .trajectory import Keyframe


class GestureParamError(ValueError):
    """Invalid gesture parameters (rejected before any motion)."""


@dataclass(frozen=True)
class GestureSpec:
    name: str
    description: str
    defaults: dict
    build: Callable[[RobotAdapter, dict], list[Keyframe]]


def _check_params(params: dict, defaults: dict) -> dict:
    unknown = set(params) - set(defaults)
    if unknown:
        raise GestureParamError(
            f"unknown parameter(s) {sorted(unknown)}; allowed {sorted(defaults)}"
        )
    merged = {**defaults, **params}
    for k, v in merged.items():
        if isinstance(defaults[k], str):
            merged[k] = str(v)
            continue
        try:
            merged[k] = type(defaults[k])(v)
        except (TypeError, ValueError) as e:
            raise GestureParamError(
                f"parameter {k}={v!r} is not a {type(defaults[k]).__name__}"
            ) from e
        if isinstance(merged[k], float) and not math.isfinite(merged[k]):
            raise GestureParamError(f"parameter {k} must be finite")
    return merged


def _wave_params(p: dict) -> None:
    if not 1 <= p["cycles"] <= 10:
        raise GestureParamError("cycles must be 1..10")
    if not 0.05 <= p["amplitude"] <= 0.8:
        raise GestureParamError("amplitude must be 0.05..0.8 rad")
    if not 0.2 <= p["period"] <= 5.0:
        raise GestureParamError("period must be 0.2..5.0 s")
    if p["arm"] not in ("right", "left"):
        raise GestureParamError("arm must be 'right' or 'left'")


# ------------------------------------------------------------------ robot poses
def _g1_wave_pose(arm: str) -> dict[str, float]:
    sign = 1.0 if arm == "right" else -1.0  # left arm mirrors roll/yaw
    return {
        f"{arm}_shoulder_pitch_joint": 0.0,
        f"{arm}_shoulder_roll_joint": -1.3 * sign,
        f"{arm}_shoulder_yaw_joint": -1.57 * sign,
        f"{arm}_elbow_joint": 0.0,
    }


def _pose_for(adapter: RobotAdapter, arm: str) -> tuple[dict[str, float], str]:
    """(wave pose, name of the joint that oscillates)."""
    if adapter.name.startswith("g1"):
        return _g1_wave_pose(arm), f"{arm}_elbow_joint"
    if adapter.name.startswith("two_link"):
        return {"shoulder": 1.2, "elbow": 0.8}, "elbow"
    raise GestureParamError(f"no gesture poses defined for adapter {adapter.name!r}")


def _wave_keyframes(adapter: RobotAdapter, p: dict) -> list[Keyframe]:
    pose, osc = _pose_for(adapter, p["arm"])
    centre, amp, half = pose[osc], p["amplitude"], p["period"] / 2
    frames = [Keyframe(p["raise_s"], pose, "raise")]
    for c in range(p["cycles"]):
        frames.append(Keyframe(half, {osc: centre + amp}, f"wave {c + 1}/{p['cycles']} out"))
        frames.append(Keyframe(half, {osc: centre - amp}, f"wave {c + 1}/{p['cycles']} in"))
    frames.append(Keyframe(half, {osc: centre}, "centre"))
    return frames


def build_greeting(adapter: RobotAdapter, params: dict) -> list[Keyframe]:
    p = _check_params(params, GESTURES["greeting"].defaults)
    _wave_params(p)
    frames = _wave_keyframes(adapter, p)
    pose, _ = _pose_for(adapter, p["arm"])
    start = adapter.read_state().targets  # return to where the arm was commanded before
    frames.append(Keyframe(p["raise_s"], {n: start[n] for n in pose}, "return"))
    return frames


def build_raise_hand(adapter: RobotAdapter, params: dict) -> list[Keyframe]:
    p = _check_params(params, GESTURES["raise_hand"].defaults)
    if p["arm"] not in ("right", "left") or not 0.3 <= p["raise_s"] <= 10:
        raise GestureParamError("arm must be right/left and raise_s 0.3..10 s")
    pose, _ = _pose_for(adapter, p["arm"])
    return [Keyframe(p["raise_s"], pose, "raise")]


def build_home(adapter: RobotAdapter, params: dict) -> list[Keyframe]:
    p = _check_params(params, GESTURES["home"].defaults)
    if not 0.3 <= p["duration_s"] <= 10:
        raise GestureParamError("duration_s must be 0.3..10 s")
    if adapter.name.startswith("g1"):
        names = [n for n in adapter.joint_names if "shoulder" in n or "elbow" in n or "wrist" in n]
    else:
        names = adapter.joint_names
    return [Keyframe(p["duration_s"], dict.fromkeys(names, 0.0), "home")]


GESTURES: dict[str, GestureSpec] = {
    "greeting": GestureSpec(
        "greeting",
        "raise an arm, wave, return",
        # peak elbow speed = 1.875 · 2·amplitude / (period/2) = 2.6 rad/s (< 3 rad/s G1 limit)
        {"cycles": 3, "amplitude": 0.35, "period": 1.0, "arm": "right", "raise_s": 1.2},
        build_greeting,
    ),
    "raise_hand": GestureSpec(
        "raise_hand",
        "raise an arm into the wave pose and hold",
        {"arm": "right", "raise_s": 1.2},
        build_raise_hand,
    ),
    "home": GestureSpec("home", "arm joints back to 0 rad", {"duration_s": 1.5}, build_home),
}
