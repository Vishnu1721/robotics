"""Live MuJoCo viewer for the practice-1 G1 gestures (fixed-base gantry). Simulation-only.

macOS needs `mjpython` for the passive viewer:
    uv run mjpython -m practice.practice1.viewer                       # greeting, then hold
    uv run mjpython -m practice.practice1.viewer --gesture greeting --set cycles=5 arm=left
    uv run mjpython -m practice.practice1.viewer --cancel-after 2.0      # watch a cancel + safe stop

Close the window to quit. The terminal shows the same feedback and outcome as the CLI.
"""

from __future__ import annotations

import argparse
import time

from .actions import ActionExecutor
from .adapter import G1SimAdapter
from .cli import FeedbackPrinter, parse_kv, print_outcome


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--gesture", default="greeting")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE")
    ap.add_argument("--timeout", type=float)
    ap.add_argument("--cancel-after", type=float)
    args = ap.parse_args()

    import mujoco.viewer

    adapter = G1SimAdapter()
    ex = ActionExecutor(adapter)
    sim = adapter.sim
    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        viewer.cam.lookat[:] = [0, 0, 1.1]
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.6, 180, -10
        ticks = {"n": 0}

        def sync() -> None:
            ticks["n"] += 1
            if ticks["n"] % 10 == 0 and viewer.is_running():  # ~50 Hz redraw
                viewer.sync()

        time.sleep(0.5)
        h = ex.submit(args.gesture, parse_kv(args.set), args.timeout)
        o = ex.run(
            h,
            on_feedback=FeedbackPrinter(),
            on_tick=sync,
            realtime=True,
            cancel_after_s=args.cancel_after,
        )
        print_outcome(o)
        print("holding pose; close the viewer window to exit")
        while viewer.is_running():
            adapter.step()
            viewer.sync()
            time.sleep(adapter.control_dt)


if __name__ == "__main__":
    main()
