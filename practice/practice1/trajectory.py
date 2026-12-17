"""Validated joint keyframes and smooth (minimum-jerk) interpolation between them.

A trajectory is a start pose plus keyframes. Each keyframe says "reach these joint targets
(rad) in `duration_s` seconds". Between keyframes every joint follows the minimum-jerk profile
from chapter 1 (zero velocity and acceleration at both ends):

    q(t) = q0 + (q1 − q0)·s(τ),  s(τ) = 10τ³ − 15τ⁴ + 6τ⁵,  τ = t / T

Validation happens BEFORE anything moves:
  * every joint name exists on the adapter,
  * every value is finite and inside the joint limits shrunk by a safety margin (rad),
  * the peak segment speed 1.875·|Δq|/T (min-jerk peak) is ≤ the adapter's max_joint_speed,
  * durations are > 0.
All problems are collected and reported together in TargetValidationError.problems.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

from practice.chapter1.robot import min_jerk

MIN_JERK_PEAK_SPEED_FACTOR = 1.875  # max ds/dτ of the min-jerk profile


class TargetValidationError(ValueError):
    def __init__(self, problems: list[str]):
        shown = "; ".join(problems[:3]) + (
            f" (+{len(problems) - 3} more)" if len(problems) > 3 else ""
        )
        super().__init__(shown)
        self.problems = problems  # full list


@dataclass(frozen=True)
class Keyframe:
    duration_s: float  # time to move from the previous keyframe to this one
    targets: Mapping[str, float]  # rad, subset of joints; others keep their previous value
    label: str = ""


def validate_targets(
    targets: Mapping[str, float],
    limits: Mapping[str, tuple[float, float]],
    margin: float = 0.02,
    where: str = "",
) -> list[str]:
    """Return a list of problems (empty = valid). margin in rad is kept away from each limit."""
    problems = []
    prefix = f"{where}: " if where else ""
    for name, value in targets.items():
        if name not in limits:
            problems.append(f"{prefix}unknown joint {name!r}")
            continue
        try:
            v = float(value)
        except (TypeError, ValueError):
            problems.append(f"{prefix}{name} target {value!r} is not a number")
            continue
        if not math.isfinite(v):
            problems.append(f"{prefix}{name} target is not finite")
            continue
        lo, hi = limits[name]
        if not lo + margin <= v <= hi - margin:
            problems.append(
                f"{prefix}{name} target {v:.3f} rad outside safe range "
                f"[{lo + margin:.3f}, {hi - margin:.3f}]"
            )
    return problems


class JointTrajectory:
    def __init__(
        self,
        start: Mapping[str, float],
        keyframes: list[Keyframe],
        limits: Mapping[str, tuple[float, float]],
        max_speed: float,
        margin: float = 0.02,
    ):
        problems: list[str] = []
        if not keyframes:
            problems.append("trajectory has no keyframes")
        self.joints = sorted({n for k in keyframes for n in k.targets})
        poses = [dict(start)]
        for i, kf in enumerate(keyframes):
            where = f"keyframe {i}" + (f" ({kf.label})" if kf.label else "")
            if not (isinstance(kf.duration_s, int | float) and math.isfinite(kf.duration_s)) or (
                kf.duration_s <= 0
            ):
                problems.append(f"{where}: duration must be > 0 s")
                continue
            bad = validate_targets(kf.targets, limits, margin, where)
            problems += bad
            if bad:
                continue
            pose = dict(poses[-1])
            pose.update({n: float(v) for n, v in kf.targets.items()})
            for n in kf.targets:
                if n in start:
                    speed = MIN_JERK_PEAK_SPEED_FACTOR * abs(pose[n] - poses[-1][n]) / kf.duration_s
                    if speed > max_speed + 1e-9:
                        problems.append(
                            f"{where}: {n} peak speed {speed:.2f} rad/s > limit {max_speed:.2f} rad/s"
                        )
            poses.append(pose)
        if problems:
            raise TargetValidationError(problems)
        self.keyframes = keyframes
        self._poses = poses  # poses[0] = start, poses[i+1] = end of keyframe i
        self._ends = []
        t = 0.0
        for kf in keyframes:
            t += kf.duration_s
            self._ends.append(t)

    @property
    def duration(self) -> float:
        return self._ends[-1]

    def _segment(self, t: float) -> int:
        for i, end in enumerate(self._ends):
            if t < end:
                return i
        return len(self._ends) - 1

    def sample(self, t: float) -> dict[str, float]:
        """Targets (rad) for the trajectory's joints at time t (s), clamped to [0, duration]."""
        t = min(max(t, 0.0), self.duration)
        i = self._segment(t)
        t0 = self._ends[i] - self.keyframes[i].duration_s
        s = min_jerk((t - t0) / self.keyframes[i].duration_s)
        a, b = self._poses[i], self._poses[i + 1]
        return {n: a[n] + s * (b[n] - a[n]) for n in self.joints}

    def phase(self, t: float) -> str:
        i = self._segment(min(max(t, 0.0), self.duration))
        return self.keyframes[i].label or f"segment {i}"

    @property
    def final_pose(self) -> dict[str, float]:
        return {n: self._poses[-1][n] for n in self.joints}
