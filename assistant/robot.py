"""RobotController: runs validated actions on the simulated robot (reuses Practice 1).

    controller = RobotController()                  # G1 MuJoCo sim (fixed base), simulation only
    result = controller.execute(validate("wave", {"times": 2}))   # returns immediately
    controller.wait()                                # optional: block until the gesture ends
    controller.cancel()                              # safe stop (hold position)

Gestures run in a background thread (Practice 1 ActionExecutor), so the caller (keyboard,
voice, vision) stays responsive and can cancel. Queries (status, joints) answer immediately.
A lock serialises simulator access between the action thread and status readers.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from typing import Any

from practice.practice1.actions import ActionExecutor, ActionFeedback, ActionOutcome, ActionState
from practice.practice1.adapter import RobotAdapter, make_adapter
from practice.practice1.cli import status_dict

from .log import EventLog
from .registry import ValidatedCall


class RobotController:
    def __init__(
        self,
        robot: str = "g1",
        realtime: bool = True,
        log: EventLog | None = None,
        on_event: Callable[[str, dict], None] | None = None,
        adapter: RobotAdapter | None = None,
    ):
        self.adapter = adapter or make_adapter(robot)
        if not self.adapter.SIMULATION_ONLY:  # defence in depth (executor checks too)
            raise RuntimeError("only simulation adapters are allowed")
        self.executor = ActionExecutor(self.adapter)
        self.realtime = realtime
        self.watchdog_factor = 2.0
        self.log = log or EventLog()
        self.on_event = on_event
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._handle = None
        self.last_outcome: ActionOutcome | None = None
        orig_step = self.adapter.step

        def locked_step() -> None:
            with self._lock:
                orig_step()

        self.adapter.step = locked_step  # type: ignore[method-assign]

    # ------------------------------------------------------------------ helpers
    def _emit(self, name: str, **data: Any) -> None:
        self.log.event(name, **data)
        if self.on_event:
            self.on_event(name, data)

    @property
    def busy(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    # ---------------------------------------------------------------- execution
    def execute(self, call: ValidatedCall) -> dict:
        """Run a validated registry call. Gestures start in the background."""
        kind = call.spec.kind
        if kind == "query":
            if call.name == "get_status":
                return {"ok": True, "status": self.status()}
            return {"ok": True, "joints": self.joints(call.args.get("filter", ""))}
        if kind == "control":  # cancel
            return {"ok": True, "cancelled": self.cancel("requested")}
        return self.start_gesture(call)

    def start_gesture(self, call: ValidatedCall) -> dict:
        if self.busy:
            return {"ok": False, "error": "busy: another gesture is running (cancel it first)"}
        h = self.executor.submit(call.spec.gesture, call.gesture_params())
        if h.state is ActionState.REJECTED:
            self._emit("action.rejected", action=call.name, reason=h.outcome.message)
            return {"ok": False, "error": h.outcome.message}
        self._handle = h
        self._emit(
            "action.started",
            action=call.name,
            action_id=h.id,
            args=call.args,
            planned_s=round(h.trajectory.duration, 2),
        )
        last_phase = {"p": None}

        def feedback(fb: ActionFeedback) -> None:
            if fb.phase != last_phase["p"] and not fb.state.terminal:
                last_phase["p"] = fb.phase
                self._emit(
                    "action.phase",
                    action_id=fb.action_id,
                    phase=fb.phase,
                    progress=round(fb.progress, 2),
                )

        def worker() -> None:
            o = self.executor.run(h, on_feedback=feedback, realtime=self.realtime)
            watchdog.cancel()
            self.last_outcome = o
            self._emit(
                "action.finished",
                action=call.name,
                action_id=o.action_id,
                state=o.state.value,
                message=o.message,
                elapsed_s=round(o.elapsed_s, 2),
                max_err_rad=round(o.max_tracking_error_rad, 3),
            )
            if o.state is ActionState.FAILED:  # recovery: simulation is suspect → fresh state
                with self._lock:
                    self.adapter.reset()
                self._emit("recovery.reset", action_id=o.action_id, reason=o.message)

        # Wall-clock watchdog: the executor's timeout uses simulated time; if the simulation
        # itself stalls, this still stops the action (planned duration × 2 + 5 s).
        def overrun() -> None:
            if h.state is ActionState.RUNNING:
                h.cancel("watchdog: wall-clock overrun")
                self._emit("watchdog.cancel", action_id=h.id, limit_s=round(limit_s, 1))

        limit_s = self.watchdog_factor * h.trajectory.duration + 5.0
        watchdog = threading.Timer(limit_s, overrun)
        watchdog.daemon = True
        self._thread = threading.Thread(target=worker, name=f"action-{h.id}", daemon=True)
        self._thread.start()
        watchdog.start()
        return {
            "ok": True,
            "started": call.name,
            "action_id": h.id,
            "duration_s": round(h.trajectory.duration, 2),
        }

    def wait(self, timeout: float | None = None) -> ActionOutcome | None:
        t = self._thread
        if t is not None:
            t.join(timeout)
        return self.last_outcome

    def cancel(self, reason: str = "cancel requested") -> bool:
        if self.busy and self._handle is not None:
            self._handle.cancel(reason)
            self._emit("action.cancel_requested", action_id=self._handle.id, reason=reason)
            return True
        return False

    # ------------------------------------------------------------------ queries
    def status(self) -> dict:
        with self._lock:
            s = status_dict(self.adapter, self.executor)
        s["busy"] = self.busy
        return s

    def joints(self, name_filter: str = "") -> list[dict]:
        with self._lock:
            info = self.adapter.inspect()
            if info is None:  # two-link arm: build rows from RobotState
                st, lim = self.adapter.read_state(), self.adapter.joint_limits()
                return [
                    {
                        "name": n,
                        "position_rad": round(st.positions[n], 4),
                        "velocity_rad_s": round(st.velocities[n], 4),
                        "lower": lim[n][0],
                        "upper": lim[n][1],
                    }
                    for n in self.adapter.joint_names
                    if name_filter in n
                ]
        return [
            {
                "index": j.index,
                "name": j.name,
                "position_rad": round(j.position, 4),
                "velocity_rad_s": round(j.velocity, 4),
                "lower": round(j.lower, 3),
                "upper": round(j.upper, 3),
                "torque_nm": round(j.actuator_force, 3),
            }
            for j in info
            if name_filter.lower() in j.name.lower()
        ]

    def close(self) -> None:
        self.cancel("shutdown")
        self.wait(5)
