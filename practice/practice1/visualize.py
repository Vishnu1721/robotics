"""Visual outputs written to files: target-vs-actual plots and offscreen G1 snapshots.

Matplotlib (the `viz` extra) is needed for plots. Snapshots use mujoco.Renderer (offscreen, no
window) and Pillow, which matplotlib already pulls in.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .actions import ActionOutcome


def plot_outcome(outcome: ActionOutcome, path: Path | str) -> Path:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if outcome.log is None or not outcome.log.t:
        raise ValueError(f"action {outcome.action_id} ({outcome.state.value}) has no motion log")
    t, tgt, act = outcome.log.arrays()
    n = len(outcome.log.joints)
    fig, axes = plt.subplots(n + 1, 1, figsize=(9, 1.9 * (n + 1)), sharex=True)
    for i, name in enumerate(outcome.log.joints):
        axes[i].plot(t, tgt[:, i], "k--", lw=1.4, label="target")
        axes[i].plot(t, act[:, i], lw=1.4, color=f"C{i}", label="actual")
        axes[i].set_ylabel(f"{name.replace('_joint', '')}\n[rad]", fontsize=8)
        axes[i].grid(alpha=0.3)
        axes[i].legend(fontsize=7, loc="upper right")
    err = np.abs(tgt - act).max(axis=1)
    axes[-1].plot(t, err, color="C3")
    axes[-1].set_ylabel("max |error|\n[rad]", fontsize=8)
    axes[-1].set_xlabel("simulated time since action start [s]")
    axes[-1].grid(alpha=0.3)
    axes[0].set_title(
        f"action {outcome.action_id} '{outcome.name}': {outcome.state.value}: {outcome.message}",
        fontsize=9,
    )
    fig.tight_layout()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


class G1SnapshotRecorder:
    """Collects offscreen front-view frames of a G1 adapter every `every_s` simulated seconds."""

    def __init__(self, adapter, every_s: float = 0.5, size: int = 240):
        import mujoco

        self.adapter = adapter
        self.sim = adapter.sim
        self.renderer = mujoco.Renderer(self.sim.model, size, size)
        self.cam = mujoco.MjvCamera()
        self.cam.lookat[:] = [0.0, 0.0, 1.1]
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 2.2, 180.0, -5.0
        self.every = max(1, round(every_s / self.sim.dt))
        self.frames: list[np.ndarray] = []
        self._ticks = 0

    def capture(self) -> None:
        self.renderer.update_scene(self.sim.data, self.cam)
        self.frames.append(self.renderer.render().copy())

    def on_tick(self) -> None:
        self._ticks += 1
        if self._ticks % self.every == 0:
            self.capture()

    def save_contact_sheet(self, path: Path | str, cols: int = 6) -> Path:
        from PIL import Image

        if not self.frames:
            self.capture()
        h, w, _ = self.frames[0].shape
        rows = (len(self.frames) + cols - 1) // cols
        sheet = Image.new("RGB", (w * min(cols, len(self.frames)), h * rows), "white")
        for i, f in enumerate(self.frames):
            sheet.paste(Image.fromarray(f), ((i % cols) * w, (i // cols) * h))
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        sheet.save(path)
        return path

    def close(self) -> None:
        self.renderer.close()
