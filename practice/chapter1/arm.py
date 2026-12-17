"""Planar two-link arm: geometry, joint limits and forward kinematics.

Units (used everywhere in chapter 1):
    angles      rad      (degrees only at user-facing boundaries, via helpers)
    lengths     m
    positions   m        (x, y) in the base frame; x to the right, y up
Conventions:
    shoulder angle q1 is measured from the +x axis, counter-clockwise positive.
    elbow angle q2 is measured relative to link 1 (q2 = 0 means a straight arm).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

Vec2 = tuple[float, float]


class JointLimitError(ValueError):
    """Requested joint angles are outside the arm's joint limits."""


def wrap_angle(a: float) -> float:
    """Wrap an angle in rad to the interval (-pi, pi]."""
    w = math.remainder(a, math.tau)  # result in [-pi, pi]
    return math.pi if w == -math.pi else w


def _check_finite(*values: float) -> None:
    for v in values:
        if not math.isfinite(v):
            raise ValueError(f"non-finite value: {v!r}")


@dataclass(frozen=True)
class JointLimits:
    """Inclusive joint limits in rad."""

    lower: float
    upper: float

    def __post_init__(self) -> None:
        _check_finite(self.lower, self.upper)
        if self.lower >= self.upper:
            raise ValueError("lower limit must be < upper limit")

    def contains(self, q: float, tol: float = 1e-9) -> bool:
        return self.lower - tol <= q <= self.upper + tol

    def clamp(self, q: float) -> float:
        return min(max(q, self.lower), self.upper)


@dataclass
class TwoLinkArm:
    """Two-link planar arm with adjustable shoulder and elbow angles (rad)."""

    l1: float = 0.30  # m, upper arm
    l2: float = 0.25  # m, forearm
    shoulder_limits: JointLimits = field(default_factory=lambda: JointLimits(-math.pi, math.pi))
    elbow_limits: JointLimits = field(default_factory=lambda: JointLimits(-2.8, 2.8))
    shoulder: float = 0.0  # rad
    elbow: float = 0.0  # rad

    def __post_init__(self) -> None:
        _check_finite(self.l1, self.l2)
        if self.l1 <= 0 or self.l2 <= 0:
            raise ValueError("link lengths must be positive (m)")
        self.set_angles(self.shoulder, self.elbow)

    # ----------------------------------------------------------------- state
    @property
    def angles(self) -> Vec2:
        return (self.shoulder, self.elbow)

    def within_limits(self, shoulder: float, elbow: float) -> bool:
        return self.shoulder_limits.contains(shoulder) and self.elbow_limits.contains(elbow)

    def set_angles(self, shoulder: float, elbow: float) -> None:
        """Set joint angles in rad. Raises JointLimitError if outside limits."""
        _check_finite(shoulder, elbow)
        if not self.within_limits(shoulder, elbow):
            raise JointLimitError(
                f"angles (shoulder={shoulder:.4f}, elbow={elbow:.4f}) rad outside limits "
                f"shoulder[{self.shoulder_limits.lower:.3f}, {self.shoulder_limits.upper:.3f}] "
                f"elbow[{self.elbow_limits.lower:.3f}, {self.elbow_limits.upper:.3f}]"
            )
        self.shoulder, self.elbow = float(shoulder), float(elbow)

    def set_angles_deg(self, shoulder_deg: float, elbow_deg: float) -> None:
        """Convenience for humans: degrees in, stored internally as rad."""
        self.set_angles(math.radians(shoulder_deg), math.radians(elbow_deg))

    # ------------------------------------------------------------- workspace
    def _radius(self, elbow: float) -> float:
        """Distance base → end effector (m) for elbow angle (rad); independent of shoulder."""
        r2 = self.l1**2 + self.l2**2 + 2 * self.l1 * self.l2 * math.cos(elbow)
        return math.sqrt(max(0.0, r2))

    @property
    def reach_max(self) -> float:
        """Outer workspace radius in m, given elbow limits (l1 + l2 if the elbow can straighten)."""
        lo, hi = self.elbow_limits.lower, self.elbow_limits.upper
        return self._radius(min(max(0.0, lo), hi))  # elbow angle closest to 0

    @property
    def reach_min(self) -> float:
        """Inner workspace radius in m, given elbow limits.

        |l1 - l2| only if the elbow can fold to ±π. With limits ±2.8 rad it is larger
        (≈ 0.106 m for the default 0.30/0.25 m arm). Assumes the shoulder can point anywhere;
        shoulder limits are checked separately by the IK solver.
        """
        lo, hi = self.elbow_limits.lower, self.elbow_limits.upper
        most_folded = min(math.pi, max(abs(lo), abs(hi)))
        return self._radius(most_folded)

    # ------------------------------------------------------------ kinematics
    def forward_kinematics(
        self, shoulder: float | None = None, elbow: float | None = None
    ) -> tuple[Vec2, Vec2]:
        """Return (elbow_xy, end_effector_xy) in m for the given (or current) angles in rad."""
        q1 = self.shoulder if shoulder is None else shoulder
        q2 = self.elbow if elbow is None else elbow
        _check_finite(q1, q2)
        ex, ey = self.l1 * math.cos(q1), self.l1 * math.sin(q1)
        px = ex + self.l2 * math.cos(q1 + q2)
        py = ey + self.l2 * math.sin(q1 + q2)
        return (ex, ey), (px, py)

    def end_effector(self) -> Vec2:
        return self.forward_kinematics()[1]

    def jacobian(self, shoulder: float | None = None, elbow: float | None = None) -> np.ndarray:
        """2x2 Jacobian d(x, y)/d(q1, q2) in m/rad."""
        q1 = self.shoulder if shoulder is None else shoulder
        q2 = self.elbow if elbow is None else elbow
        s1, c1 = math.sin(q1), math.cos(q1)
        s12, c12 = math.sin(q1 + q2), math.cos(q1 + q2)
        return np.array(
            [
                [-self.l1 * s1 - self.l2 * s12, -self.l2 * s12],
                [self.l1 * c1 + self.l2 * c12, self.l2 * c12],
            ]
        )
