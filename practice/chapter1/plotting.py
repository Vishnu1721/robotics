"""Matplotlib visualisations for chapter 1. Axes are labelled with units (m, rad, s, N·m).

Every function returns a matplotlib Figure. Callers decide whether to show or save it. Use a
non-interactive backend (e.g. `matplotlib.use("Agg")`) for headless runs and tests.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.figure import Figure

from .arm import TwoLinkArm, Vec2
from .control import SimResult
from .ik import IKResult
from .robot import TrackingLog


def _draw_workspace(ax, arm: TwoLinkArm) -> None:
    th = np.linspace(0, 2 * np.pi, 361)
    for r, ls in ((arm.reach_max, "--"), (arm.reach_min, ":")):
        ax.plot(r * np.cos(th), r * np.sin(th), ls, color="0.6", lw=1)
    lim = arm.reach_max * 1.15
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")


def _draw_arm(ax, arm: TwoLinkArm, q: Vec2, color: str = "C0", label: str | None = None, alpha=1.0):
    (ex, ey), (px, py) = arm.forward_kinematics(*q)
    ax.plot([0, ex, px], [0, ey, py], "-o", color=color, lw=3, ms=6, alpha=alpha, label=label)
    ax.plot(px, py, "s", color=color, ms=8, alpha=alpha)


def plot_forward_kinematics(arm: TwoLinkArm, configs: Sequence[Vec2]) -> Figure:
    """Draw the arm in several (shoulder, elbow) configurations (rad), plus the workspace."""
    fig, ax = plt.subplots(figsize=(6, 6))
    _draw_workspace(ax, arm)
    for i, q in enumerate(configs):
        px, py = arm.forward_kinematics(*q)[1]
        _draw_arm(
            ax,
            arm,
            q,
            color=f"C{i % 10}",
            label=f"q=({q[0]:+.2f}, {q[1]:+.2f}) rad → ({px:+.3f}, {py:+.3f}) m",
        )
    ax.plot(0, 0, "k^", ms=10)
    ax.set_title("Two-link arm: forward kinematics")
    ax.legend(loc="lower left", fontsize=7)
    fig.tight_layout()
    return fig


def plot_inverse_kinematics(arm: TwoLinkArm, results: Sequence[IKResult]) -> Figure:
    """Show IK solutions; unreachable targets are marked with an X and their projection."""
    fig, ax = plt.subplots(figsize=(6, 6))
    _draw_workspace(ax, arm)
    for i, res in enumerate(results):
        c = f"C{i % 10}"
        _draw_arm(ax, arm, res.angles, color=c, alpha=0.9 if res.reachable else 0.4)
        tx, ty = res.target
        if res.reachable:
            ax.plot(tx, ty, "o", mfc="none", mec=c, ms=14, mew=2, label=f"reachable ({res.branch})")
        else:
            ax.plot(
                tx, ty, "x", color="red", ms=12, mew=3, label=f"unreachable, err {res.error:.3f} m"
            )
            ax.plot([tx, res.achieved[0]], [ty, res.achieved[1]], "r:", lw=1)
    ax.set_title("Inverse kinematics (○ reached, ✕ unreachable → closest point)")
    ax.legend(loc="lower left", fontsize=7)
    fig.tight_layout()
    return fig


def plot_step_responses(results: Sequence[SimResult]) -> Figure:
    """Target vs actual joint position (rad) and applied torque (N·m) for several controllers."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax1.plot(results[0].t, results[0].target, "k--", lw=1.5, label="target")
    for r in results:
        m = r.metrics()
        ax1.plot(
            r.t,
            r.position,
            lw=1.5,
            label=f"{r.label}: ss err {m['steady_state_error_rad']:.3f} rad, "
            f"overshoot {m.get('overshoot_pct', 0):.0f}%",
        )
        ax2.plot(r.t, r.torque, lw=1, label=r.label)
    ax1.set_ylabel("joint position [rad]")
    ax1.set_title("Closed-loop joint position control: target vs actual")
    ax1.legend(fontsize=8)
    ax1.grid(True, alpha=0.3)
    ax2.set_ylabel("applied torque [N·m]")
    ax2.set_xlabel("time [s]")
    ax2.legend(fontsize=8)
    ax2.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_tracking(log: TrackingLog, title: str = "Joint tracking") -> Figure:
    """Target vs actual for both joints (rad) from a MockRobot action log."""
    fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    for j, name in enumerate(("shoulder", "elbow")):
        axes[j].plot(log.t, log.target[:, j], "k--", lw=1.5, label="target")
        axes[j].plot(log.t, log.actual[:, j], lw=1.5, color=f"C{j}", label="actual")
        axes[j].set_ylabel(f"{name} [rad]")
        axes[j].legend(fontsize=8, loc="upper right")
        axes[j].grid(True, alpha=0.3)
    err = log.target - log.actual
    axes[2].plot(log.t, err[:, 0], label="shoulder error")
    axes[2].plot(log.t, err[:, 1], label="elbow error")
    axes[2].set_ylabel("error [rad]")
    axes[2].set_xlabel("time [s]")
    axes[2].legend(fontsize=8)
    axes[2].grid(True, alpha=0.3)
    axes[0].set_title(
        f"{title} (max |error| {log.max_abs_error:.4f} rad = "
        f"{math.degrees(log.max_abs_error):.2f}°)"
    )
    fig.tight_layout()
    return fig


def plot_wave_path(arm: TwoLinkArm, log: TrackingLog, every: int = 100) -> Figure:
    """End-effector path (m) during an action, with arm snapshots every `every` samples."""
    fig, ax = plt.subplots(figsize=(6, 6))
    _draw_workspace(ax, arm)
    pts = np.array([arm.forward_kinematics(*q)[1] for q in log.actual])
    tgt = np.array([arm.forward_kinematics(*q)[1] for q in log.target])
    ax.plot(tgt[:, 0], tgt[:, 1], "k--", lw=1, label="target path")
    ax.plot(pts[:, 0], pts[:, 1], "C3", lw=1.5, label="actual path")
    for q in log.actual[::every]:
        _draw_arm(ax, arm, tuple(q), color="C0", alpha=0.15)
    ax.set_title("wave(): end-effector path")
    ax.legend(loc="lower left", fontsize=8)
    fig.tight_layout()
    return fig
