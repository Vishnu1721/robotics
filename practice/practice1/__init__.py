"""Practice 1: first hands-on hackathon module (simulation-only). See docs/practice1.md.

Units: rad, rad/s, s, m, N·m.
"""

from .actions import (
    ActionExecutor,
    ActionFeedback,
    ActionHandle,
    ActionOutcome,
    ActionState,
)
from .adapter import (
    AdapterError,
    G1SimAdapter,
    RobotAdapter,
    RobotState,
    TwoLinkArmSimAdapter,
    make_adapter,
)
from .gestures import GESTURES, GestureParamError
from .joints import JointInfo, format_joint_table, inspect_joints
from .trajectory import JointTrajectory, Keyframe, TargetValidationError, validate_targets

__all__ = [
    "GESTURES",
    "ActionExecutor",
    "ActionFeedback",
    "ActionHandle",
    "ActionOutcome",
    "ActionState",
    "AdapterError",
    "G1SimAdapter",
    "GestureParamError",
    "JointInfo",
    "JointTrajectory",
    "Keyframe",
    "RobotAdapter",
    "RobotState",
    "TargetValidationError",
    "TwoLinkArmSimAdapter",
    "format_joint_table",
    "inspect_joints",
    "make_adapter",
    "validate_targets",
]
