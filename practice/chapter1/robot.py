"""MockRobot: high-level actions (move, wave, home, get_status) on the simulated two-link arm.

Simulation-only by construction: this class has no network, DDS or SDK dependency. Every
"command" is a target fed to the simulated JointPositionController / JointPlant.

Units: angles rad (degrees only in get_status() for readability), angular velocity rad/s,
lengths/positions m, time s, torque N·m.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .arm import TwoLinkArm
from .control import JointPositionController
from .ik import Elbow, UnreachableTargetError, solve_ik

JointTarget = tuple[float, float]


def min_jerk(s: float) -> float:
    """Minimum-jerk time scaling: s in [0, 1] → [0, 1], zero velocity/accel at the ends."""
    s = min(max(s, 0.0), 1.0)
    return s**3 * (10 - 15 * s + 6 * s * s)


@dataclass
class TrackingLog:
    """Target vs actual joint positions recorded during one action."""

    t: np.ndarray  # s, since action start
    target: np.ndarray  # (n, 2) rad: [shoulder, elbow]
    actual: np.ndarray  # (n, 2) rad
    torque: np.ndarray  # (n, 2) N·m

    @property
    def max_abs_error(self) -> float:
        return float(np.max(np.abs(self.target - self.actual))) if len(self.t) else 0.0

    @property
    def final_abs_error(self) -> float:
        return float(np.max(np.abs(self.target[-1] - self.actual[-1]))) if len(self.t) else 0.0


@dataclass
class ActionResult:
    name: str
    success: bool
    message: str = ""
    duration_s: float = 0.0
    final_error_rad: float = 0.0
    log: TrackingLog | None = field(default=None, repr=False)


class MockRobot:
    """A simulated two-link robot arm with high-level actions."""

    MODE = "sim"
    HARDWARE_CONNECTED = False  # there is no code path to hardware

    def __init__(
        self,
        arm: TwoLinkArm | None = None,
        controller: JointPositionController | None = None,
        disturbance: float = 0.0,
        position_tolerance: float = 0.01,  # rad, success threshold for actions
    ):
        self.arm = arm or TwoLinkArm()
        self.controller = controller or JointPositionController.default(
            self.arm.shoulder_limits, self.arm.elbow_limits, disturbance=disturbance
        )
        self.controller.reset(self.arm.angles)
        self.position_tolerance = position_tolerance
        self.target: JointTarget = self.arm.angles
        self.last_action: ActionResult | None = None
        self.history: list[ActionResult] = []

    # --------------------------------------------------------------- core loop
    def _run(
        self, name: str, trajectory: Callable[[float], JointTarget], duration: float
    ) -> ActionResult:
        dt = self.controller.dt
        n = round(duration / dt)
        t = np.arange(n) * dt
        tgt, act, tau = np.empty((n, 2)), np.empty((n, 2)), np.empty((n, 2))
        for k in range(n):
            q_ref = trajectory(t[k])
            tau[k] = self.controller.step(q_ref)
            tgt[k], act[k] = q_ref, self.controller.positions
        # Mirror simulated joint state into the kinematic model (plant enforces the limits).
        q1, q2 = self.controller.positions
        self.arm.set_angles(self.arm.shoulder_limits.clamp(q1), self.arm.elbow_limits.clamp(q2))
        self.target = (float(tgt[-1, 0]), float(tgt[-1, 1])) if n else self.target
        log = TrackingLog(t, tgt, act, tau)
        ok = log.final_abs_error <= self.position_tolerance
        msg = "" if ok else f"final error {log.final_abs_error:.4f} rad > tolerance"
        return self._finish(ActionResult(name, ok, msg, duration, log.final_abs_error, log))

    def _finish(self, result: ActionResult) -> ActionResult:
        self.last_action = result
        self.history.append(result)
        return result

    def _fail(self, name: str, message: str) -> ActionResult:
        return self._finish(ActionResult(name, False, message))

    # ------------------------------------------------------------- actions
    def move_joints(
        self, shoulder: float, elbow: float, duration: float = 1.5, settle: float = 0.5
    ) -> ActionResult:
        """Move both joints (rad) along a minimum-jerk path, then hold for `settle` s."""
        if not all(math.isfinite(v) for v in (shoulder, elbow, duration, settle)):
            return self._fail("move_joints", "non-finite argument")
        if duration <= 0 or settle < 0:
            return self._fail("move_joints", "duration must be > 0 s and settle >= 0 s")
        if not self.arm.within_limits(shoulder, elbow):
            return self._fail(
                "move_joints", f"target ({shoulder:.3f}, {elbow:.3f}) rad outside limits"
            )
        start = self.controller.positions

        def traj(t: float) -> JointTarget:
            s = min_jerk(t / duration)
            return (start[0] + s * (shoulder - start[0]), start[1] + s * (elbow - start[1]))

        return self._run("move_joints", traj, duration + settle)

    def move_to(
        self, x: float, y: float, prefer: Elbow = "down", duration: float = 1.5
    ) -> ActionResult:
        """Move the end effector to (x, y) m via IK. Unreachable targets fail without moving."""
        try:
            sol = solve_ik(self.arm, x, y, prefer=prefer, strict=True)
        except UnreachableTargetError as e:
            return self._fail("move_to", str(e))
        except ValueError as e:
            return self._fail("move_to", str(e))
        res = self.move_joints(sol.shoulder, sol.elbow, duration=duration)
        res.name = "move_to"
        return res

    def home(self) -> ActionResult:
        res = self.move_joints(0.0, 0.0)
        res.name = "home"
        return res

    def wave(
        self,
        cycles: int = 3,
        amplitude: float = 0.4,  # rad, elbow swing about its centre
        frequency: float = 1.0,  # Hz
        pose: JointTarget = (1.2, 0.8),  # rad: arm raised, elbow bent
        return_to_start: bool = True,
    ) -> ActionResult:
        """Raise the arm, swing the elbow sinusoidally `cycles` times, then return.

        Elbow target during the wave: pose[1] + amplitude · sin(2π f t).
        """
        if cycles < 1 or amplitude <= 0 or frequency <= 0:
            return self._fail("wave", "cycles >= 1, amplitude > 0 rad, frequency > 0 Hz required")
        lo, hi = pose[1] - amplitude, pose[1] + amplitude
        if not (self.arm.within_limits(pose[0], lo) and self.arm.within_limits(pose[0], hi)):
            return self._fail("wave", "wave pose ± amplitude exceeds joint limits")

        start = self.controller.positions
        raise_res = self.move_joints(*pose, duration=1.0, settle=0.2)
        if not raise_res.success:
            return self._fail("wave", f"could not reach wave pose: {raise_res.message}")

        period = cycles / frequency
        ramp = 0.5 / frequency  # s, smooth amplitude fade in/out (no target-velocity steps)

        def traj(t: float) -> JointTarget:
            env = min_jerk(t / ramp) * min_jerk((period - t) / ramp)
            return (pose[0], pose[1] + env * amplitude * math.sin(2 * math.pi * frequency * t))

        swing = self._run("wave_swing", traj, period + 0.3)
        logs = [raise_res.log, swing.log]
        if return_to_start:
            back = self.move_joints(*start, duration=1.0, settle=0.3)
            logs.append(back.log)
        # Merge sub-action logs into one continuous wave log.
        merged = self._merge_logs([lg for lg in logs if lg is not None])
        for _ in range(len(logs)):  # replace sub-action history entries with one wave entry
            self.history.pop()
        ok = merged.final_abs_error <= self.position_tolerance
        swing_err = swing.log.max_abs_error if swing.log else math.nan
        return self._finish(
            ActionResult(
                "wave",
                ok,
                f"{cycles} cycles, max swing tracking error {swing_err:.4f} rad",
                float(merged.t[-1] + self.controller.dt),
                merged.final_abs_error,
                merged,
            )
        )

    @staticmethod
    def _merge_logs(logs: list[TrackingLog]) -> TrackingLog:
        t_parts, offset = [], 0.0
        for lg in logs:
            t_parts.append(lg.t + offset)
            offset += (lg.t[-1] + (lg.t[1] - lg.t[0])) if len(lg.t) > 1 else 0.0
        return TrackingLog(
            np.concatenate(t_parts),
            np.concatenate([lg.target for lg in logs]),
            np.concatenate([lg.actual for lg in logs]),
            np.concatenate([lg.torque for lg in logs]),
        )

    # -------------------------------------------------------------- status
    def get_status(self) -> dict[str, Any]:
        """JSON-serialisable snapshot of the simulated robot."""
        (q1, q2), (v1, v2) = self.controller.positions, self.controller.velocities
        x, y = self.arm.forward_kinematics(q1, q2)[1]
        la = self.last_action

        def joint(q: float, v: float, tgt: float) -> dict[str, float]:
            q, v, tgt = float(q), float(v), float(tgt)
            return {
                "position_rad": q,
                "position_deg": math.degrees(q),
                "velocity_rad_s": v,
                "target_rad": tgt,
                "error_rad": tgt - q,
            }

        return {
            "mode": self.MODE,
            "hardware_connected": self.HARDWARE_CONNECTED,
            "sim_time_s": float(self.controller.time),
            "joints": {
                "shoulder": joint(q1, v1, self.target[0]),
                "elbow": joint(q2, v2, self.target[1]),
            },
            "end_effector_m": {"x": float(x), "y": float(y)},
            "link_lengths_m": {"l1": self.arm.l1, "l2": self.arm.l2},
            "last_action": None
            if la is None
            else {
                "name": la.name,
                "success": la.success,
                "message": la.message,
                "duration_s": la.duration_s,
                "final_error_rad": la.final_error_rad,
            },
            "actions_run": len(self.history),
            "units": {
                "angle": "rad",
                "angular_velocity": "rad/s",
                "length": "m",
                "time": "s",
                "torque": "N·m",
            },
        }
