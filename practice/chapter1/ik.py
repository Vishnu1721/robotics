"""Analytic inverse kinematics for the two-link arm, with unreachable-target handling.

Given a target (x, y) in m, returns joint angles (shoulder, elbow) in rad.

Reachability:
  1. Geometric: the target distance r from the base must satisfy
         reach_min <= r <= reach_max
     where both radii account for the elbow limits (with a fully foldable elbow these are
     |l1 - l2| and l1 + l2).
  2. Joint limits: at least one elbow branch ("down" = elbow > 0 i.e. counter-clockwise
     bend, "up" = elbow < 0) must be within the arm's limits.

Unreachable targets either raise UnreachableTargetError (strict=True, default) or, with
strict=False, are projected to the closest geometrically reachable point and solved there.
The result then reports reachable=False and the residual distance in m.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

from .arm import TwoLinkArm, Vec2, wrap_angle

Elbow = Literal["down", "up"]
_EPS = 1e-12


class UnreachableTargetError(ValueError):
    """Target cannot be reached by the arm (outside workspace or joint limits)."""

    def __init__(self, message: str, target: Vec2, closest: Vec2 | None = None):
        super().__init__(message)
        self.target = target
        self.closest = closest


@dataclass(frozen=True)
class IKResult:
    shoulder: float  # rad
    elbow: float  # rad
    reachable: bool  # True if the exact target is reached
    target: Vec2  # requested target, m
    achieved: Vec2  # FK of the returned angles, m
    error: float  # |target - achieved|, m
    branch: Elbow

    @property
    def angles(self) -> Vec2:
        return (self.shoulder, self.elbow)


def _solve_branch(arm: TwoLinkArm, x: float, y: float, branch: Elbow) -> Vec2:
    r2 = x * x + y * y
    c2 = (r2 - arm.l1**2 - arm.l2**2) / (2 * arm.l1 * arm.l2)
    c2 = max(-1.0, min(1.0, c2))  # numerical safety at the workspace boundary
    s2 = math.sqrt(max(0.0, 1.0 - c2 * c2))
    q2 = math.atan2(s2 if branch == "down" else -s2, c2)
    q1 = math.atan2(y, x) - math.atan2(arm.l2 * math.sin(q2), arm.l1 + arm.l2 * math.cos(q2))
    return wrap_angle(q1), q2


def closest_reachable_point(arm: TwoLinkArm, x: float, y: float) -> Vec2:
    """Project (x, y) radially onto the workspace annulus [reach_min, reach_max] (m)."""
    r = math.hypot(x, y)
    r_clamped = min(max(r, arm.reach_min), arm.reach_max)
    if r < _EPS:  # direction undefined at the origin: pick +x
        return (r_clamped, 0.0)
    k = r_clamped / r
    return (x * k, y * k)


def solve_ik(
    arm: TwoLinkArm,
    x: float,
    y: float,
    prefer: Elbow = "down",
    strict: bool = True,
    tol: float = 1e-9,
) -> IKResult:
    """Solve IK for target (x, y) in m. See module docstring for unreachable handling."""
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError(f"non-finite target: ({x!r}, {y!r})")
    target = (float(x), float(y))
    r = math.hypot(x, y)

    geometric_ok = arm.reach_min - tol <= r <= arm.reach_max + tol
    if not geometric_ok:
        closest = closest_reachable_point(arm, x, y)
        if strict:
            side = "beyond max reach" if r > arm.reach_max else "inside min reach"
            raise UnreachableTargetError(
                f"target ({x:.4f}, {y:.4f}) m at r={r:.4f} m is {side} "
                f"[{arm.reach_min:.4f}, {arm.reach_max:.4f}] m",
                target,
                closest,
            )
        sx, sy = closest
    else:
        sx, sy = x, y

    branches: list[Elbow] = [prefer, "up" if prefer == "down" else "down"]
    for branch in branches:
        q1, q2 = _solve_branch(arm, sx, sy, branch)
        if arm.within_limits(q1, q2):
            achieved = arm.forward_kinematics(q1, q2)[1]
            err = math.dist(achieved, target)
            return IKResult(q1, q2, geometric_ok and err <= 1e-6, target, achieved, err, branch)

    # Geometrically reachable but both branches violate joint limits.
    if strict:
        raise UnreachableTargetError(
            f"target ({x:.4f}, {y:.4f}) m is inside the workspace but violates joint limits",
            target,
        )
    q1, q2 = _solve_branch(arm, sx, sy, prefer)
    q1, q2 = arm.shoulder_limits.clamp(q1), arm.elbow_limits.clamp(q2)
    achieved = arm.forward_kinematics(q1, q2)[1]
    return IKResult(q1, q2, False, target, achieved, math.dist(achieved, target), prefer)
