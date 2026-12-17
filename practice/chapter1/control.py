"""Simulated closed-loop joint position control: plant model, P and PID controllers.

Units:
    position q        rad
    velocity qd       rad/s
    torque u          N·m
    inertia I         kg·m²
    damping b         N·m·s/rad
    gains             kp N·m/rad, ki N·m/(rad·s), kd N·m·s/rad
    time t, dt        s

Plant (one joint, decoupled; arm dynamics coupling and gravity are deliberately ignored
and replaced by a constant "load" disturbance torque):

    I · qdd = sat(u) - b · qd + d

integrated with semi-implicit (symplectic) Euler at a fixed step dt. Hard joint stops clamp the
position and zero the velocity. Nothing here talks to hardware: the "motor command" is just a
float applied to this model.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from .arm import JointLimits


# --------------------------------------------------------------------------- plant
@dataclass
class JointPlant:
    inertia: float = 0.05  # kg·m²
    damping: float = 0.10  # N·m·s/rad
    torque_limit: float = 5.0  # N·m, actuator saturation
    disturbance: float = 0.0  # N·m, constant external load (e.g. gravity stand-in)
    limits: JointLimits | None = None  # hard stops, rad
    q: float = 0.0  # rad
    qd: float = 0.0  # rad/s

    def __post_init__(self) -> None:
        if self.inertia <= 0 or self.damping < 0 or self.torque_limit <= 0:
            raise ValueError("inertia > 0, damping >= 0, torque_limit > 0 required")

    def reset(self, q: float = 0.0, qd: float = 0.0) -> None:
        self.q, self.qd = q, qd

    def step(self, u: float, dt: float) -> float:
        """Apply torque u (N·m) for dt (s). Returns the torque actually applied after saturation."""
        if dt <= 0:
            raise ValueError("dt must be > 0 s")
        if not math.isfinite(u):
            raise ValueError(f"non-finite torque command: {u!r}")
        applied = max(-self.torque_limit, min(self.torque_limit, u))
        qdd = (applied - self.damping * self.qd + self.disturbance) / self.inertia
        self.qd += qdd * dt
        self.q += self.qd * dt
        if self.limits is not None and not self.limits.contains(self.q):
            self.q = self.limits.clamp(self.q)
            self.qd = 0.0
        return applied


# ---------------------------------------------------------------------- controllers
@dataclass
class PIDController:
    """PID position controller producing a torque command (N·m).

    - Derivative term: derivative_on="measurement" (default) avoids the "derivative kick" on
      setpoint steps but also damps motion while tracking a moving target. "error" is better for
      smooth trajectories (min-jerk), where there are no steps to kick on. Optional first-order
      low-pass filter with time constant derivative_tau (s).
    - Output is clamped to ±output_limit (N·m).
    - Anti-windup by conditional integration: the integrator is frozen while the output is
      saturated in the direction that would increase saturation.
    A pure P controller is PIDController(kp, 0, 0).
    """

    kp: float
    ki: float = 0.0
    kd: float = 0.0
    output_limit: float = math.inf  # N·m
    derivative_tau: float = 0.0  # s
    derivative_on: str = "measurement"  # "measurement" | "error"
    integral: float = field(default=0.0, init=False)  # rad·s
    _prev_meas: float | None = field(default=None, init=False, repr=False)
    _d_filt: float = field(default=0.0, init=False, repr=False)

    def __post_init__(self) -> None:
        if min(self.kp, self.ki, self.kd) < 0:
            raise ValueError("gains must be non-negative")
        if self.derivative_on not in ("measurement", "error"):
            raise ValueError("derivative_on must be 'measurement' or 'error'")

    @property
    def kind(self) -> str:
        return "P" + ("I" if self.ki else "") + ("D" if self.kd else "")

    def reset(self) -> None:
        self.integral = 0.0
        self._prev_meas = None
        self._d_filt = 0.0

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("dt must be > 0 s")
        error = setpoint - measurement

        # derivative (filtered); _prev_meas stores the previous measurement or error
        signal = -measurement if self.derivative_on == "measurement" else error
        d_raw = 0.0 if self._prev_meas is None else (signal - self._prev_meas) / dt
        self._prev_meas = signal
        alpha = dt / (self.derivative_tau + dt) if self.derivative_tau > 0 else 1.0
        self._d_filt += alpha * (d_raw - self._d_filt)

        candidate_integral = self.integral + error * dt
        u = self.kp * error + self.ki * candidate_integral + self.kd * self._d_filt
        u_sat = max(-self.output_limit, min(self.output_limit, u))
        saturated_same_dir = u != u_sat and (error * u) > 0
        if not saturated_same_dir:
            self.integral = candidate_integral
        else:  # recompute output with frozen integrator
            u = self.kp * error + self.ki * self.integral + self.kd * self._d_filt
            u_sat = max(-self.output_limit, min(self.output_limit, u))
        return u_sat


def p_controller(kp: float, output_limit: float = math.inf) -> PIDController:
    return PIDController(kp=kp, output_limit=output_limit)


# Tuned for the default JointPlant (I=0.05, b=0.1, torque limit 5 N·m).
#   P:   wn = sqrt(kp/I) = 10 rad/s, zeta = b / (2 sqrt(kp I)) = 0.1  → oscillatory, offset d/kp
#   PID: closed loop I s³ + (b+kd) s² + kp s + ki, Routh-stable, zeta ≈ 0.6 for the PD part
DEFAULT_P_GAINS = {"kp": 5.0}
DEFAULT_PID_GAINS = {"kp": 5.0, "ki": 10.0, "kd": 0.5, "derivative_tau": 0.005}
# Stiffer gains for MockRobot trajectory tracking: wn = 20 rad/s, zeta = (b+kd)/(2 sqrt(kp I)) = 0.8,
# Routh: (b+kd)·kp = 32 > I·ki = 1.5 → stable. Derivative on error (targets are smooth).
ROBOT_PID_GAINS = {
    "kp": 20.0,
    "ki": 30.0,
    "kd": 1.5,
    "derivative_tau": 0.002,
    "derivative_on": "error",
}


# ----------------------------------------------------------------------- simulation
Setpoint = Callable[[float], float]


def step_setpoint(value: float, t_step: float = 0.0) -> Setpoint:
    """Step from 0 to value (rad) at t_step (s)."""
    return lambda t: value if t >= t_step else 0.0


@dataclass
class SimResult:
    t: np.ndarray  # s
    target: np.ndarray  # rad
    position: np.ndarray  # rad
    velocity: np.ndarray  # rad/s
    torque: np.ndarray  # N·m (applied, after saturation)
    label: str = ""

    @property
    def error(self) -> np.ndarray:
        return self.target - self.position

    def metrics(self, settle_band: float = 0.02) -> dict[str, float]:
        """Step-response metrics. settle_band is a fraction of the final target."""
        final = float(self.target[-1])
        start = float(self.position[0])
        span = final - start
        out = {
            "final_target_rad": final,
            "final_position_rad": float(self.position[-1]),
            "steady_state_error_rad": float(abs(np.mean(self.error[-max(1, len(self.t) // 20) :]))),
            "iae_rad_s": float(np.trapezoid(np.abs(self.error), self.t)),
            "max_torque_nm": float(np.max(np.abs(self.torque))),
        }
        if abs(span) > 1e-9:
            frac = (self.position - start) / span
            out["overshoot_pct"] = float(max(0.0, (np.max(frac) - 1.0) * 100.0))
            idx_10 = np.argmax(frac >= 0.1) if np.any(frac >= 0.1) else None
            idx_90 = np.argmax(frac >= 0.9) if np.any(frac >= 0.9) else None
            out["rise_time_s"] = (
                float(self.t[idx_90] - self.t[idx_10])
                if idx_10 is not None and idx_90 is not None
                else math.inf
            )
            outside = np.abs(self.position - final) > settle_band * abs(span)
            if not outside[-1]:
                last_out = np.nonzero(outside)[0]
                out["settling_time_s"] = (
                    float(self.t[last_out[-1] + 1]) if len(last_out) else float(self.t[0])
                )
            else:
                out["settling_time_s"] = math.inf
        return out


def simulate(
    controller: PIDController,
    plant: JointPlant,
    setpoint: Setpoint,
    duration: float = 3.0,
    dt: float = 0.001,
    label: str = "",
) -> SimResult:
    """Run a closed loop (controller → simulated plant) for duration s at step dt s."""
    if duration <= 0 or dt <= 0:
        raise ValueError("duration and dt must be > 0 s")
    n = round(duration / dt) + 1
    t = np.arange(n) * dt
    target, pos, vel, tau = (np.empty(n) for _ in range(4))
    controller.reset()
    for k in range(n):
        sp = setpoint(t[k])
        u = controller.update(sp, plant.q, dt)
        target[k], pos[k], vel[k] = sp, plant.q, plant.qd
        tau[k] = plant.step(u, dt)
    return SimResult(t, target, pos, vel, tau, label or controller.kind)


# -------------------------------------------------------- two-joint arm controller
@dataclass
class JointPositionController:
    """Closed-loop position control of both arm joints (shoulder, elbow) in simulation.

    Each joint has an independent PID and an independent JointPlant (decoupled model).
    """

    shoulder_pid: PIDController
    elbow_pid: PIDController
    shoulder_plant: JointPlant
    elbow_plant: JointPlant
    dt: float = 0.001  # s
    time: float = 0.0  # s

    @classmethod
    def default(cls, shoulder_limits: JointLimits, elbow_limits: JointLimits, **plant_kw):
        def pid() -> PIDController:
            return PIDController(**ROBOT_PID_GAINS, output_limit=5.0)

        return cls(
            pid(),
            pid(),
            JointPlant(limits=shoulder_limits, **plant_kw),
            JointPlant(limits=elbow_limits, **plant_kw),
        )

    @property
    def positions(self) -> tuple[float, float]:
        return (self.shoulder_plant.q, self.elbow_plant.q)

    @property
    def velocities(self) -> tuple[float, float]:
        return (self.shoulder_plant.qd, self.elbow_plant.qd)

    def reset(self, q: tuple[float, float] = (0.0, 0.0)) -> None:
        self.shoulder_plant.reset(q[0])
        self.elbow_plant.reset(q[1])
        self.shoulder_pid.reset()
        self.elbow_pid.reset()
        self.time = 0.0

    def step(self, target: tuple[float, float]) -> tuple[float, float]:
        """One control period: compute torques and advance both simulated joints."""
        u1 = self.shoulder_pid.update(target[0], self.shoulder_plant.q, self.dt)
        u2 = self.elbow_pid.update(target[1], self.elbow_plant.q, self.dt)
        a1 = self.shoulder_plant.step(u1, self.dt)
        a2 = self.elbow_plant.step(u2, self.dt)
        self.time += self.dt
        return (a1, a2)
