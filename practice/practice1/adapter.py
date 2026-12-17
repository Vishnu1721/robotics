"""RobotAdapter: one small interface the action layer talks to, whatever the robot is.

    ActionExecutor ──▶ RobotAdapter (abstract)
                         ├── G1SimAdapter         Unitree G1 29-DoF in MuJoCo (pinned base)
                         └── TwoLinkArmSimAdapter  chapter-1 two-link arm (reused)

Every adapter here is simulation-only: `SIMULATION_ONLY = True`, and the executor refuses any
adapter that doesn't declare it. A future hardware adapter would have to implement this same
interface explicitly and deliberately (and is out of scope).

Units: joint positions rad, velocities rad/s, time s.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from collections.abc import Mapping
from dataclasses import dataclass, field

import numpy as np

from practice.chapter1.arm import TwoLinkArm
from practice.chapter1.control import JointPositionController

from .g1_sim import G1MujocoSim
from .joints import JointInfo


class AdapterError(RuntimeError):
    """Raised for invalid adapter usage (unknown joints, non-finite values, ...)."""


@dataclass(frozen=True)
class RobotState:
    time_s: float
    positions: dict[str, float]  # rad
    velocities: dict[str, float]  # rad/s
    targets: dict[str, float]  # rad, currently commanded
    faults: dict[str, str] = field(default_factory=dict)


class RobotAdapter(ABC):
    SIMULATION_ONLY: bool = True
    name: str = "abstract"
    max_joint_speed: float = 3.0  # rad/s, used by trajectory validation

    # ---- description
    @property
    @abstractmethod
    def joint_names(self) -> list[str]: ...

    @abstractmethod
    def joint_limits(self) -> dict[str, tuple[float, float]]: ...

    @property
    @abstractmethod
    def control_dt(self) -> float: ...

    # ---- state / commands
    @abstractmethod
    def read_state(self) -> RobotState: ...

    @abstractmethod
    def _apply_targets(self, targets: dict[str, float]) -> None: ...

    @abstractmethod
    def step(self) -> None:
        """Advance the simulation by one control period."""

    @abstractmethod
    def reset(self) -> None: ...

    def inspect(self) -> list[JointInfo] | None:
        """Detailed joint table, if the backend supports it."""
        return None

    # ---- shared helpers
    def set_joint_targets(self, targets: Mapping[str, float]) -> None:
        """Command position targets (rad) for a subset of joints; others keep their target."""
        known, limits = set(self.joint_names), self.joint_limits()
        clean: dict[str, float] = {}
        for name, value in targets.items():
            if name not in known:
                raise AdapterError(f"unknown joint {name!r}")
            v = float(value)
            if not math.isfinite(v):
                raise AdapterError(f"non-finite target for {name}")
            lo, hi = limits[name]
            if not lo - 1e-9 <= v <= hi + 1e-9:
                raise AdapterError(f"{name} target {v:.4f} rad outside [{lo:.3f}, {hi:.3f}]")
            clean[name] = v
        self._apply_targets(clean)

    def hold_current(self) -> None:
        """Safe stop: command every joint to stay where it is now."""
        limits = self.joint_limits()
        pos = self.read_state().positions
        self._apply_targets({n: min(max(q, limits[n][0]), limits[n][1]) for n, q in pos.items()})

    # Simulated fault injection (for demonstrating timeouts): disable a joint's motor.
    @abstractmethod
    def inject_fault(self, joint: str, kind: str = "motor_off") -> None: ...

    @abstractmethod
    def clear_faults(self) -> None: ...


# ============================================================== Unitree G1 (MuJoCo)
class G1SimAdapter(RobotAdapter):
    name = "g1_sim"
    max_joint_speed = 3.0  # rad/s, conservative for a gesture demo

    def __init__(self, fixed_base: bool = True, gravity_comp: bool = True):
        self.sim = G1MujocoSim(fixed_base=fixed_base, gravity_comp=gravity_comp)
        self._names = list(self.sim.joint_names)
        self._index = {n: i for i, n in enumerate(self._names)}
        self._faults: dict[str, str] = {}

    @property
    def joint_names(self) -> list[str]:
        return list(self._names)

    def joint_limits(self) -> dict[str, tuple[float, float]]:
        return {
            n: (float(self.sim.lower[i]), float(self.sim.upper[i])) for n, i in self._index.items()
        }

    @property
    def control_dt(self) -> float:
        return self.sim.dt

    def read_state(self) -> RobotState:
        q, dq = self.sim.q, self.sim.dq
        return RobotState(
            self.sim.time,
            {n: float(q[i]) for n, i in self._index.items()},
            {n: float(dq[i]) for n, i in self._index.items()},
            {n: float(self.sim.q_des[i]) for n, i in self._index.items()},
            dict(self._faults),
        )

    def _apply_targets(self, targets: dict[str, float]) -> None:
        q_des = self.sim.q_des.copy()
        for n, v in targets.items():
            q_des[self._index[n]] = v
        self.sim.set_targets(q_des)

    def step(self) -> None:
        self.sim.step()

    def reset(self) -> None:
        self.sim.reset()
        self._faults.clear()

    def inspect(self) -> list[JointInfo]:
        return self.sim.joints()

    def inject_fault(self, joint: str, kind: str = "motor_off") -> None:
        if joint not in self._index or kind != "motor_off":
            raise AdapterError(f"unsupported fault {kind!r} on {joint!r}")
        self.sim.motor_enabled[self._index[joint]] = False
        self._faults[joint] = kind

    def clear_faults(self) -> None:
        self.sim.motor_enabled[:] = True
        self._faults.clear()


# ============================================================== chapter-1 two-link arm
class TwoLinkArmSimAdapter(RobotAdapter):
    """Isolated articulated-arm fallback, reusing practice.chapter1 (TwoLinkArm + PID plants)."""

    name = "two_link_arm_sim"
    max_joint_speed = 4.0  # rad/s

    def __init__(self, disturbance: float = 0.0):
        self.arm = TwoLinkArm()
        self._disturbance = disturbance
        self.controller = JointPositionController.default(
            self.arm.shoulder_limits, self.arm.elbow_limits, disturbance=disturbance
        )
        self._faults: dict[str, str] = {}
        self.reset()

    @property
    def joint_names(self) -> list[str]:
        return ["shoulder", "elbow"]

    def joint_limits(self) -> dict[str, tuple[float, float]]:
        s, e = self.arm.shoulder_limits, self.arm.elbow_limits
        return {"shoulder": (s.lower, s.upper), "elbow": (e.lower, e.upper)}

    @property
    def control_dt(self) -> float:
        return self.controller.dt

    def read_state(self) -> RobotState:
        q, dq = self.controller.positions, self.controller.velocities
        return RobotState(
            self.controller.time,
            {"shoulder": float(q[0]), "elbow": float(q[1])},
            {"shoulder": float(dq[0]), "elbow": float(dq[1])},
            {"shoulder": self._targets[0], "elbow": self._targets[1]},
            dict(self._faults),
        )

    def _apply_targets(self, targets: dict[str, float]) -> None:
        self._targets = (
            targets.get("shoulder", self._targets[0]),
            targets.get("elbow", self._targets[1]),
        )

    def step(self) -> None:
        c = self.controller
        if "shoulder" in self._faults or "elbow" in self._faults:
            # motor_off: zero torque on faulted joints, normal PID on the others
            u1 = (
                0.0
                if "shoulder" in self._faults
                else c.shoulder_pid.update(self._targets[0], c.shoulder_plant.q, c.dt)
            )
            u2 = (
                0.0
                if "elbow" in self._faults
                else c.elbow_pid.update(self._targets[1], c.elbow_plant.q, c.dt)
            )
            c.shoulder_plant.step(u1, c.dt)
            c.elbow_plant.step(u2, c.dt)
            c.time += c.dt
        else:
            c.step(self._targets)
        q1, q2 = c.positions
        self.arm.set_angles(self.arm.shoulder_limits.clamp(q1), self.arm.elbow_limits.clamp(q2))

    def reset(self) -> None:
        self.controller.reset((0.0, 0.0))
        self.arm.set_angles(0.0, 0.0)
        self._targets = (0.0, 0.0)
        self._faults.clear()

    def inject_fault(self, joint: str, kind: str = "motor_off") -> None:
        if joint not in self.joint_names or kind != "motor_off":
            raise AdapterError(f"unsupported fault {kind!r} on {joint!r}")
        self._faults[joint] = kind

    def clear_faults(self) -> None:
        self._faults.clear()


def make_adapter(kind: str) -> RobotAdapter:
    kinds = {"g1": G1SimAdapter, "arm": TwoLinkArmSimAdapter}
    if kind not in kinds:
        raise AdapterError(f"unknown robot {kind!r}; choose from {sorted(kinds)}")
    return kinds[kind]()


def positions_array(state: RobotState, names: list[str]) -> np.ndarray:
    return np.array([state.positions[n] for n in names])
