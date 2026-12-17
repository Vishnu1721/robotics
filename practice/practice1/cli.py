"""Practice 1 CLI: inspect state, request simulated gestures, view outcomes. Simulation-only.

Interactive shell (default):
    uv run python -m practice.practice1.cli                 # G1 (MuJoCo, fixed-base gantry)
    uv run python -m practice.practice1.cli --robot arm     # chapter-1 two-link arm

One-shot commands:
    uv run python -m practice.practice1.cli joints --filter right_
    uv run python -m practice.practice1.cli gestures
    uv run python -m practice.practice1.cli run greeting --set cycles=2 --plot out/greet.png
    uv run python -m practice.practice1.cli run greeting --cancel-after 1.5
    uv run python -m practice.practice1.cli run greeting --timeout 1.0
    uv run python -m practice.practice1.cli run greeting --fault right_shoulder_roll_joint
    uv run python -m practice.practice1.cli run dance             # → REJECTED (unknown action)
    uv run python -m practice.practice1.cli run greeting --snapshots out/greet_frames.png
"""

from __future__ import annotations

import argparse
import cmd
import json
import math
import shlex
import sys
from pathlib import Path

from .actions import ActionExecutor, ActionFeedback, ActionOutcome, ActionState
from .adapter import AdapterError, RobotAdapter, make_adapter
from .joints import format_joint_table

ICON = {
    ActionState.SUCCEEDED: "✅",
    ActionState.CANCELLED: "🛑",
    ActionState.TIMED_OUT: "⏱️ ",
    ActionState.REJECTED: "🚫",
    ActionState.FAILED: "❌",
}
DEFAULT_OUT = Path(__file__).parent / "output"


# ----------------------------------------------------------------------- helpers
def parse_kv(items: list[str]) -> dict:
    out = {}
    for it in items:
        if "=" not in it:
            raise ValueError(f"expected key=value, got {it!r}")
        k, v = it.split("=", 1)
        out[k.strip()] = v.strip()
    return out


def joints_text(
    adapter: RobotAdapter, name_filter: str | None = None, degrees: bool = False
) -> str:
    info = adapter.inspect()
    if info is not None:
        return format_joint_table(info, name_filter, degrees)
    st, lim = adapter.read_state(), adapter.joint_limits()
    conv = math.degrees if degrees else (lambda v: v)
    lines = [f"{'idx':>3}  {'joint':<10} {'pos':>9} {'vel':>9} {'lower':>8} {'upper':>8}"]
    for i, n in enumerate(adapter.joint_names):
        if name_filter and name_filter not in n:
            continue
        lines.append(
            f"{i:>3}  {n:<10} {conv(st.positions[n]):>9.4f} {conv(st.velocities[n]):>9.4f} "
            f"{conv(lim[n][0]):>8.3f} {conv(lim[n][1]):>8.3f}"
        )
    lines.append(f"units: {'deg, deg/s' if degrees else 'rad, rad/s'}")
    return "\n".join(lines)


def status_dict(adapter: RobotAdapter, ex: ActionExecutor) -> dict:
    st = adapter.read_state()
    last = ex.history[-1].summary() if ex.history else None
    moving = {n: round(v, 4) for n, v in st.positions.items() if abs(v) > 1e-3}
    d = {
        "robot": adapter.name,
        "simulation_only": adapter.SIMULATION_ONLY,
        "sim_time_s": round(st.time_s, 3),
        "busy": ex.busy,
        "faults": st.faults,
        "joints_away_from_zero_rad": moving,
        "actions_run": len(ex.history),
        "last_action": last,
    }
    if hasattr(adapter, "sim"):
        d["pelvis_height_m"] = round(adapter.sim.pelvis_height, 3)
        d["fixed_base"] = adapter.sim.fixed_base
    return d


class FeedbackPrinter:
    def __init__(self, quiet: bool = False):
        self.quiet = quiet
        self.last_phase = None

    def __call__(self, fb: ActionFeedback) -> None:
        if self.quiet:
            return
        if fb.state.terminal:
            print()
            return
        bar = "█" * int(fb.progress * 20) + "·" * (20 - int(fb.progress * 20))
        print(
            f"\r  [{bar}] {fb.progress * 100:5.1f}%  t={fb.elapsed_s:5.2f}s  "
            f"{fb.phase:<18} err={fb.tracking_error_rad:.3f} rad",
            end="",
            flush=True,
        )


def print_outcome(o: ActionOutcome) -> None:
    s = o.summary()
    print(f"{ICON.get(o.state, '')} {o.state.value}: {o.name} (#{o.action_id}). {o.message}")
    if o.state is not ActionState.REJECTED:
        print(
            f"   planned {s['planned_duration_s']} s · elapsed {s['elapsed_s']} s · "
            f"max tracking err {s['max_tracking_error_rad']} rad · final err {s['final_error_rad']} rad "
            f"· feedback msgs {s['feedback_count']}"
        )
    print("   transitions: " + " → ".join(f"{st}@{t:.2f}s" for st, t in o.transitions))


def run_action(
    adapter: RobotAdapter,
    ex: ActionExecutor,
    name: str,
    params: dict,
    timeout: float | None = None,
    cancel_after: float | None = None,
    realtime: bool = False,
    quiet: bool = False,
    snapshots: Path | None = None,
) -> ActionOutcome:
    rec = None
    if snapshots is not None:
        if not hasattr(adapter, "sim"):
            raise AdapterError("snapshots are only available for the G1 MuJoCo robot")
        from .visualize import G1SnapshotRecorder

        rec = G1SnapshotRecorder(adapter)
        rec.capture()
    h = ex.submit(name, params, timeout)
    o = ex.run(
        h,
        on_feedback=FeedbackPrinter(quiet),
        realtime=realtime,
        cancel_after_s=cancel_after,
        on_tick=rec.on_tick if rec else None,
    )
    if rec:
        rec.capture()
        print(f"   snapshots: {rec.save_contact_sheet(snapshots)} ({len(rec.frames)} frames)")
        rec.close()
    return o


# ------------------------------------------------------------------- interactive
class Shell(cmd.Cmd):
    intro = (
        "Practice 1 simulated robot shell (simulation only; no hardware). Type 'help' or '?'.\n"
        "Try:  status · joints right_ · gestures · do greeting · do greeting cancel_after=1.5 · "
        "do greeting timeout=1 · fault right_shoulder_roll_joint · do raise_hand · plot"
    )

    def __init__(self, robot: str, realtime: bool = True):
        super().__init__()
        self.realtime = realtime
        self._switch(robot)

    def _switch(self, robot: str) -> None:
        self.robot = robot
        self.adapter = make_adapter(robot)
        self.ex = ActionExecutor(self.adapter)
        self.prompt = f"[{self.adapter.name}] > "

    def emptyline(self) -> bool:
        return False

    def onecmd(self, line: str) -> bool:
        try:
            return super().onecmd(line)
        except (ValueError, AdapterError) as e:
            print(f"error: {e}")
            return False

    # -- inspection
    def do_status(self, _arg: str) -> None:
        "status: robot, sim time, faults, last action"
        print(json.dumps(status_dict(self.adapter, self.ex), indent=2, default=str))

    def do_joints(self, arg: str) -> None:
        "joints [filter] [deg]: joint table, e.g. 'joints right_', 'joints elbow deg'"
        parts = shlex.split(arg)
        deg = "deg" in parts
        flt = next((p for p in parts if p != "deg"), None)
        print(joints_text(self.adapter, flt, deg))

    def do_gestures(self, _arg: str) -> None:
        "gestures: list available gestures with default parameters"
        for g in self.ex.gestures.values():
            print(f"  {g.name:<11} {g.description:<34} defaults: {g.defaults}")

    def do_history(self, _arg: str) -> None:
        "history: all actions with their final state"
        for o in self.ex.history:
            print(f"  #{o.action_id:<3} {o.name:<11} {o.state.value:<10} {o.message}")

    # -- actions
    def do_do(self, arg: str) -> None:
        """do <gesture> [key=value ...] [timeout=S] [cancel_after=S]
        e.g. do greeting cycles=2 amplitude=0.3 · do greeting arm=left · do greeting timeout=1
        Press Ctrl+C while it runs to cancel."""
        parts = shlex.split(arg)
        if not parts:
            print("usage: do <gesture> [key=value ...]")
            return
        kv = parse_kv(parts[1:])
        timeout = float(kv.pop("timeout")) if "timeout" in kv else None
        cancel_after = float(kv.pop("cancel_after")) if "cancel_after" in kv else None
        o = run_action(self.adapter, self.ex, parts[0], kv, timeout, cancel_after, self.realtime)
        print_outcome(o)

    def do_fault(self, arg: str) -> None:
        "fault <joint> | fault clear: simulate a motor that produces no torque"
        if arg.strip() == "clear":
            self.adapter.clear_faults()
            print("faults cleared")
        elif arg.strip():
            self.adapter.inject_fault(arg.strip())
            print(f"simulated motor_off on {arg.strip()}")
        else:
            print(self.adapter.read_state().faults or "no faults")

    def do_plot(self, arg: str) -> None:
        "plot [path]: save target-vs-actual plot of the most recent action that moved (PNG)"
        moved = [o for o in self.ex.history if o.log is not None and o.log.t]
        if not moved:
            print("no executed actions with motion yet")
            return
        from .visualize import plot_outcome

        o = moved[-1]
        path = (
            Path(arg.strip()) if arg.strip() else DEFAULT_OUT / f"action_{o.action_id}_{o.name}.png"
        )
        print(f"saved {plot_outcome(o, path)}")

    def do_realtime(self, arg: str) -> None:
        "realtime on|off: pace simulation to wall-clock time (on = you can Ctrl+C mid-gesture)"
        self.realtime = arg.strip() != "off"
        print(f"realtime {'on' if self.realtime else 'off'}")

    def do_reset(self, _arg: str) -> None:
        "reset: reset the simulation to the zero pose"
        self.adapter.reset()
        print("reset")

    def do_robot(self, arg: str) -> None:
        "robot g1|arm: switch simulated robot (resets state and history)"
        self._switch(arg.strip() or "g1")
        print(f"now using {self.adapter.name}")

    # -- chapter-1 kinematics helpers (two-link arm only)
    def do_fk(self, arg: str) -> None:
        "fk <shoulder_rad> <elbow_rad>: two-link arm forward kinematics → (x, y) m"
        from practice.chapter1.arm import TwoLinkArm

        q1, q2 = map(float, shlex.split(arg))
        (ex_, ey), (px, py) = TwoLinkArm().forward_kinematics(q1, q2)
        print(f"elbow ({ex_:.4f}, {ey:.4f}) m · end effector ({px:.4f}, {py:.4f}) m")

    def do_ik(self, arg: str) -> None:
        "ik <x_m> <y_m>: two-link arm inverse kinematics (reports unreachable targets)"
        from practice.chapter1.arm import TwoLinkArm
        from practice.chapter1.ik import UnreachableTargetError, solve_ik

        x, y = map(float, shlex.split(arg))
        try:
            r = solve_ik(TwoLinkArm(), x, y)
            print(f"shoulder {r.shoulder:.4f} rad, elbow {r.elbow:.4f} rad ({r.branch} branch)")
        except UnreachableTargetError as e:
            print(f"unreachable: {e} (closest reachable point {e.closest})")

    def do_quit(self, _arg: str) -> bool:
        "quit: leave the shell"
        return True

    do_exit = do_quit
    do_EOF = do_quit


# -------------------------------------------------------------------------- main
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--robot", choices=["g1", "arm"], default="g1")
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("shell", help="interactive shell (default)")
    j = sub.add_parser("joints", help="print joint table")
    j.add_argument("--filter")
    j.add_argument("--deg", action="store_true")
    j.add_argument("--json", action="store_true")
    sub.add_parser("gestures", help="list gestures")
    sub.add_parser("status", help="print status JSON")
    r = sub.add_parser("run", help="run one gesture")
    r.add_argument("gesture")
    r.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE")
    r.add_argument("--timeout", type=float)
    r.add_argument("--cancel-after", type=float, help="simulate a cancel after S sim-seconds")
    r.add_argument("--fault", help="simulate motor_off on this joint first")
    r.add_argument("--realtime", action="store_true")
    r.add_argument("--plot", type=Path, help="save target-vs-actual PNG")
    r.add_argument("--snapshots", type=Path, help="G1 only: save a contact sheet PNG of frames")
    r.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)

    if args.cmd in (None, "shell"):
        try:
            Shell(args.robot).cmdloop()
        except KeyboardInterrupt:
            print("\nbye")
        return 0

    adapter = make_adapter(args.robot)
    ex = ActionExecutor(adapter)
    if args.cmd == "joints":
        if args.json:
            info = adapter.inspect()
            rows = [i.as_dict() for i in info] if info else status_dict(adapter, ex)
            print(json.dumps(rows, indent=2))
        else:
            print(joints_text(adapter, args.filter, args.deg))
        return 0
    if args.cmd == "gestures":
        for g in ex.gestures.values():
            print(f"{g.name:<11} {g.description:<34} defaults: {g.defaults}")
        return 0
    if args.cmd == "status":
        print(json.dumps(status_dict(adapter, ex), indent=2))
        return 0

    # run
    if args.fault:
        adapter.inject_fault(args.fault)
        print(f"simulated motor_off on {args.fault}")
    o = run_action(
        adapter,
        ex,
        args.gesture,
        parse_kv(args.set),
        args.timeout,
        args.cancel_after,
        args.realtime,
        quiet=args.json,
        snapshots=args.snapshots,
    )
    if args.plot and o.log is not None and o.log.t:
        from .visualize import plot_outcome

        print(f"   plot: {plot_outcome(o, args.plot)}")
    if args.json:
        print(json.dumps(o.summary(), indent=2))
    else:
        print_outcome(o)
    return 0 if o.state is ActionState.SUCCEEDED else 2


if __name__ == "__main__":
    sys.exit(main())
