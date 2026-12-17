"""Chapter 1: simulated robot fundamentals (two-link arm, FK/IK, P/PID control, mock actions).

Simulation-only. Units: rad, rad/s, m, s, N·m. See docs/chapter1.md.
"""

from .arm import JointLimitError, JointLimits, TwoLinkArm, wrap_angle
from .control import JointPlant, JointPositionController, PIDController, SimResult, simulate
from .ik import IKResult, UnreachableTargetError, closest_reachable_point, solve_ik
from .robot import ActionResult, MockRobot, TrackingLog

__all__ = [
    "ActionResult",
    "IKResult",
    "JointLimitError",
    "JointLimits",
    "JointPlant",
    "JointPositionController",
    "MockRobot",
    "PIDController",
    "SimResult",
    "TrackingLog",
    "TwoLinkArm",
    "UnreachableTargetError",
    "closest_reachable_point",
    "simulate",
    "solve_ik",
    "wrap_angle",
]
