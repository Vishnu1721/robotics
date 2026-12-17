"""Chapter 1 demo: generate all figures and print a metrics summary. Simulation only.

uv run python -m practice.chapter1.demo                    # → practice/chapter1/output/
uv run python -m practice.chapter1.demo --out <dir> --show # also open windows
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib

from .arm import TwoLinkArm
from .control import (
    DEFAULT_P_GAINS,
    DEFAULT_PID_GAINS,
    JointPlant,
    PIDController,
    simulate,
    step_setpoint,
)
from .ik import solve_ik
from .robot import MockRobot

DEFAULT_OUT = Path(__file__).parent / "output"


def run(out: Path, show: bool = False) -> dict:
    if not show:
        matplotlib.use("Agg")
    from . import plotting  # import after backend selection

    out.mkdir(parents=True, exist_ok=True)
    arm = TwoLinkArm()
    summary: dict = {"units": {"angle": "rad", "length": "m", "time": "s", "torque": "N·m"}}

    # 1. Forward kinematics
    configs = [(0.0, 0.0), (math.pi / 4, math.pi / 3), (math.pi / 2, -math.pi / 2), (2.5, 1.2)]
    plotting.plot_forward_kinematics(arm, configs).savefig(
        out / "01_forward_kinematics.png", dpi=120
    )

    # 2. Inverse kinematics incl. unreachable targets
    targets = [(0.35, 0.20), (-0.20, 0.30), (0.0, 0.54), (0.70, 0.30), (0.02, 0.01)]
    ik_results = [solve_ik(arm, x, y, strict=False) for x, y in targets]
    plotting.plot_inverse_kinematics(arm, ik_results).savefig(
        out / "02_inverse_kinematics.png", dpi=120
    )
    summary["ik"] = [
        {"target_m": r.target, "reachable": r.reachable, "angles_rad": r.angles, "error_m": r.error}
        for r in ik_results
    ]

    # 3. P vs PID step response under a constant load disturbance
    load = -0.5  # N·m
    step = step_setpoint(1.0, 0.1)  # rad
    runs = []
    for label, gains in (("P", DEFAULT_P_GAINS), ("PID", DEFAULT_PID_GAINS)):
        ctrl = PIDController(**gains, output_limit=5.0)
        runs.append(simulate(ctrl, JointPlant(disturbance=load), step, duration=6.0, label=label))
    plotting.plot_step_responses(runs).savefig(out / "03_p_vs_pid_step.png", dpi=120)
    summary["control"] = {r.label: r.metrics() for r in runs}

    # 4. Mock robot: move_to, wave, get_status
    robot = MockRobot()
    mv = robot.move_to(0.30, 0.30)
    plotting.plot_tracking(mv.log, "move_to(0.30, 0.30) m").savefig(
        out / "04_move_to_tracking.png", dpi=120
    )
    bad = robot.move_to(1.0, 1.0)
    wv = robot.wave(cycles=3)
    plotting.plot_tracking(wv.log, "wave(cycles=3)").savefig(out / "05_wave_tracking.png", dpi=120)
    plotting.plot_wave_path(arm, wv.log).savefig(out / "06_wave_path.png", dpi=120)
    summary["actions"] = {
        "move_to": {"success": mv.success, "final_error_rad": mv.final_error_rad},
        "move_to_unreachable": {"success": bad.success, "message": bad.message},
        "wave": {"success": wv.success, "message": wv.message, "duration_s": wv.duration_s},
    }
    summary["status"] = robot.get_status()
    (out / "summary.json").write_text(json.dumps(summary, indent=2, default=float))

    if show:
        import matplotlib.pyplot as plt

        plt.show()
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()
    s = run(args.out, args.show)
    print(json.dumps({k: s[k] for k in ("control", "actions")}, indent=2, default=float))
    print(f"\nFigures written to {args.out}")


if __name__ == "__main__":
    main()
