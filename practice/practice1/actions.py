"""Action layer: states, feedback, cancellation, invalid-action handling, simulated timeouts.

Lifecycle (one action at a time per executor):

    submit() ──invalid──▶ REJECTED                 (nothing moved)
       │
       ▼
    PENDING ──run()──▶ RUNNING ──trajectory done & error ≤ tolerance──▶ SUCCEEDED
                          │──cancel() / Ctrl+C ─────────────────────▶ CANCELLED  ┐
                          │──sim time > timeout_s ──────────────────▶ TIMED_OUT  ├─ safe stop:
                          └──adapter/simulation error ──────────────▶ FAILED     ┘  hold position

* Time is SIMULATED time (s), so timeouts and progress are deterministic and independent of the
  computer's speed. realtime=True only adds sleeps so a viewer can be watched.
* Feedback (phase, progress 0..1, tracking error) is delivered at `feedback_hz` via a callback.
* After the trajectory ends there is a settle phase: SUCCEEDED once every gesture joint is within
  `tolerance` rad of its final target; if that doesn't happen before the timeout → TIMED_OUT
  (e.g. a simulated motor fault, see RobotAdapter.inject_fault).
* Safe stop = command all joints to hold their current measured position for `stop_hold_s`.
"""

from __future__ import annotations

import itertools
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from .adapter import AdapterError, RobotAdapter
from .gestures import GESTURES, GestureParamError, GestureSpec
from .trajectory import JointTrajectory, TargetValidationError


class ActionState(str, Enum):
    PENDING = "PENDING"
    RUNNING = "RUNNING"
    SUCCEEDED = "SUCCEEDED"
    FAILED = "FAILED"
    CANCELLED = "CANCELLED"
    TIMED_OUT = "TIMED_OUT"
    REJECTED = "REJECTED"

    @property
    def terminal(self) -> bool:
        return self not in (ActionState.PENDING, ActionState.RUNNING)


@dataclass(frozen=True)
class ActionFeedback:
    action_id: int
    name: str
    state: ActionState
    phase: str
    progress: float  # 0..1 of the planned trajectory duration
    elapsed_s: float  # simulated seconds since start
    tracking_error_rad: float  # max |target − actual| over gesture joints, now


@dataclass
class ActionLog:
    joints: list[str]
    t: list[float] = field(default_factory=list)  # s since action start
    target: list[list[float]] = field(default_factory=list)  # rad
    actual: list[list[float]] = field(default_factory=list)  # rad

    def arrays(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        return np.array(self.t), np.array(self.target), np.array(self.actual)


@dataclass
class ActionOutcome:
    action_id: int
    name: str
    state: ActionState
    message: str
    params: dict
    timeout_s: float | None = None
    planned_duration_s: float = 0.0
    elapsed_s: float = 0.0
    max_tracking_error_rad: float = 0.0
    final_error_rad: float = 0.0
    feedback_count: int = 0
    transitions: list[tuple[str, float]] = field(default_factory=list)  # (state, sim time)
    log: ActionLog | None = field(default=None, repr=False)

    def summary(self) -> dict:
        return {
            "id": self.action_id,
            "name": self.name,
            "state": self.state.value,
            "message": self.message,
            "params": self.params,
            "timeout_s": self.timeout_s,
            "planned_duration_s": round(self.planned_duration_s, 3),
            "elapsed_s": round(self.elapsed_s, 3),
            "max_tracking_error_rad": round(self.max_tracking_error_rad, 4),
            "final_error_rad": round(self.final_error_rad, 4),
            "feedback_count": self.feedback_count,
            "transitions": self.transitions,
        }


class ActionHandle:
    def __init__(self, action_id: int, name: str, params: dict, timeout_s: float | None):
        self.id, self.name, self.params, self.timeout_s = action_id, name, params, timeout_s
        self.state = ActionState.PENDING
        self.trajectory: JointTrajectory | None = None
        self.outcome: ActionOutcome | None = None
        self._cancel = threading.Event()
        self.cancel_reason = ""

    def cancel(self, reason: str = "cancel requested") -> None:
        """Thread-safe; takes effect at the next control tick."""
        self.cancel_reason = reason
        self._cancel.set()

    @property
    def cancel_requested(self) -> bool:
        return self._cancel.is_set()


FeedbackCb = Callable[[ActionFeedback], None]
TickCb = Callable[[], None]


class ActionExecutor:
    def __init__(
        self,
        adapter: RobotAdapter,
        gestures: dict[str, GestureSpec] | None = None,
        feedback_hz: float = 10.0,
        tolerance: float = 0.05,  # rad
        default_timeout_margin_s: float = 2.0,
        stop_hold_s: float = 0.3,
    ):
        if not getattr(adapter, "SIMULATION_ONLY", False):
            raise AdapterError("ActionExecutor only accepts simulation-only adapters")
        self.adapter = adapter
        self.gestures = gestures if gestures is not None else GESTURES
        self.feedback_hz = feedback_hz
        self.tolerance = tolerance
        self.default_timeout_margin_s = default_timeout_margin_s
        self.stop_hold_s = stop_hold_s
        self.history: list[ActionOutcome] = []
        self._ids = itertools.count(1)
        self._active: ActionHandle | None = None
        self._lock = threading.Lock()

    @property
    def busy(self) -> bool:
        return self._active is not None

    # ----------------------------------------------------------------- submit
    def submit(
        self, name: str, params: dict | None = None, timeout_s: float | None = None
    ) -> ActionHandle:
        """Validate and plan. Invalid requests come back already REJECTED (robot untouched)."""
        params = dict(params or {})
        h = ActionHandle(next(self._ids), name, params, timeout_s)
        sim_t = self.adapter.read_state().time_s
        try:
            with self._lock:
                if self._active is not None:
                    raise GestureParamError(f"busy: action {self._active.id} is still running")
            if name not in self.gestures:
                raise GestureParamError(
                    f"unknown action {name!r}; available: {sorted(self.gestures)}"
                )
            if timeout_s is not None and not (isinstance(timeout_s, int | float) and timeout_s > 0):
                raise GestureParamError("timeout_s must be > 0 s")
            frames = self.gestures[name].build(self.adapter, params)
            h.trajectory = JointTrajectory(
                self.adapter.read_state().targets,
                frames,
                self.adapter.joint_limits(),
                self.adapter.max_joint_speed,
            )
        except (GestureParamError, TargetValidationError, AdapterError) as e:
            h.state = ActionState.REJECTED
            h.outcome = ActionOutcome(
                h.id,
                name,
                ActionState.REJECTED,
                str(e),
                params,
                timeout_s,
                transitions=[(ActionState.REJECTED.value, sim_t)],
            )
            self.history.append(h.outcome)
            return h
        if h.timeout_s is None:
            h.timeout_s = h.trajectory.duration + self.default_timeout_margin_s
        return h

    # -------------------------------------------------------------------- run
    def run(
        self,
        h: ActionHandle,
        on_feedback: FeedbackCb | None = None,
        on_tick: TickCb | None = None,
        realtime: bool = False,
        cancel_after_s: float | None = None,
    ) -> ActionOutcome:
        if h.state is ActionState.REJECTED:
            return h.outcome
        if h.state is not ActionState.PENDING:
            raise RuntimeError(f"action {h.id} already {h.state.value}")
        with self._lock:
            if self._active is not None:
                h.state = ActionState.REJECTED
                h.outcome = ActionOutcome(h.id, h.name, h.state, "busy", h.params, h.timeout_s)
                self.history.append(h.outcome)
                return h.outcome
            self._active = h
        try:
            return self._run(h, on_feedback, on_tick, realtime, cancel_after_s)
        finally:
            with self._lock:
                self._active = None

    def execute(
        self, name: str, params: dict | None = None, timeout_s: float | None = None, **run_kw
    ) -> ActionOutcome:
        return self.run(self.submit(name, params, timeout_s), **run_kw)

    def _run(self, h, on_feedback, on_tick, realtime, cancel_after_s) -> ActionOutcome:
        ad, traj = self.adapter, h.trajectory
        dt = ad.control_dt
        joints = traj.joints
        final = traj.final_pose
        t_start = ad.read_state().time_s
        out = ActionOutcome(
            h.id,
            h.name,
            ActionState.RUNNING,
            "",
            h.params,
            h.timeout_s,
            planned_duration_s=traj.duration,
            log=ActionLog(joints),
        )
        out.transitions = [
            (ActionState.PENDING.value, t_start),
            (ActionState.RUNNING.value, t_start),
        ]
        h.state = ActionState.RUNNING
        fb_every = max(1, round(1.0 / (self.feedback_hz * dt)))
        log_every = max(1, round(0.01 / dt))  # log at 100 Hz
        tick = 0
        wall0 = time.perf_counter()
        end_state, message = None, ""

        try:
            while True:
                elapsed = ad.read_state().time_s - t_start
                if (
                    cancel_after_s is not None
                    and elapsed >= cancel_after_s
                    and not h.cancel_requested
                ):
                    h.cancel(f"simulated cancel at {cancel_after_s:.2f} s")
                if h.cancel_requested:
                    end_state, message = ActionState.CANCELLED, h.cancel_reason
                    break
                if elapsed > h.timeout_s:
                    in_motion = elapsed < traj.duration
                    end_state = ActionState.TIMED_OUT
                    message = (
                        f"timeout {h.timeout_s:.2f} s reached during motion (planned {traj.duration:.2f} s)"
                        if in_motion
                        else f"timeout {h.timeout_s:.2f} s: joints did not settle within "
                        f"{self.tolerance} rad (error {self._error(final, joints):.3f} rad)"
                    )
                    break
                if elapsed >= traj.duration and self._error(final, joints) <= self.tolerance:
                    end_state = ActionState.SUCCEEDED
                    message = f"completed in {elapsed:.2f} s"
                    break

                targets = traj.sample(elapsed)
                ad.set_joint_targets(targets)
                ad.step()
                tick += 1

                st = ad.read_state()
                err = max(abs(targets[n] - st.positions[n]) for n in joints)
                out.max_tracking_error_rad = max(out.max_tracking_error_rad, err)
                if tick % log_every == 0:
                    out.log.t.append(st.time_s - t_start)
                    out.log.target.append([targets[n] for n in joints])
                    out.log.actual.append([st.positions[n] for n in joints])
                if on_feedback and tick % fb_every == 0:
                    out.feedback_count += 1
                    on_feedback(
                        ActionFeedback(
                            h.id,
                            h.name,
                            ActionState.RUNNING,
                            traj.phase(elapsed) if elapsed < traj.duration else "settling",
                            min(1.0, elapsed / traj.duration),
                            elapsed,
                            err,
                        )
                    )
                if on_tick:
                    on_tick()
                if realtime:
                    lag = (st.time_s - t_start) - (time.perf_counter() - wall0)
                    if lag > 0:
                        time.sleep(lag)
        except KeyboardInterrupt:
            end_state, message = ActionState.CANCELLED, "interrupted by user (Ctrl+C)"
        except (AdapterError, FloatingPointError, ValueError) as e:
            end_state, message = ActionState.FAILED, f"execution error: {e}"

        if end_state is not ActionState.SUCCEEDED:
            self._safe_stop(on_tick)
        h.state = end_state
        now = ad.read_state().time_s
        out.state, out.message = end_state, message
        out.elapsed_s = now - t_start
        out.final_error_rad = self._error(final, joints)
        out.transitions.append((end_state.value, now))
        if on_feedback:
            on_feedback(
                ActionFeedback(
                    h.id,
                    h.name,
                    end_state,
                    "done",
                    min(1.0, out.elapsed_s / traj.duration),
                    out.elapsed_s,
                    out.final_error_rad,
                )
            )
        h.outcome = out
        self.history.append(out)
        return out

    def _error(self, final: dict[str, float], joints: list[str]) -> float:
        pos = self.adapter.read_state().positions
        return max(abs(final[n] - pos[n]) for n in joints)

    def _safe_stop(self, on_tick: TickCb | None) -> None:
        """Controlled stop: hold the current measured position (no sudden jump to a target).

        If the simulation itself is broken (the reason for a FAILED action), stepping it again may
        raise too; that must not hide the original failure, so errors here are swallowed.
        """
        try:
            self.adapter.hold_current()
            for _ in range(max(1, round(self.stop_hold_s / self.adapter.control_dt))):
                self.adapter.step()
                if on_tick:
                    on_tick()
        except (AdapterError, FloatingPointError, ValueError, KeyboardInterrupt):
            pass
