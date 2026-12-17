#!/usr/bin/env python3
"""Cross-process check: vendor Unitree G1 simulator ⇄ your unitree_sdk2py client, on macOS loopback.

    uv run python scripts/sim_bridge_check.py [--seconds 4]

Process A: practice.practice1.launch_unitree_sim --headless (vendor bridge, DDS domain 1, lo0)
Process B: this script, using robotics.unitree_compat.sim_channel_init(): subscribes rt/lowstate.

Read-only: never publishes rt/lowcmd. Exit code 0 if B received G1 LowState messages from A.
This is the setup you'd use to develop low-level Python code on a Mac before touching a robot.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--seconds", type=float, default=4.0)
    args = ap.parse_args()

    from robotics.unitree_compat import sim_channel_init

    sim_channel_init()  # domain 1, lo0, macOS shims
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    got: list[LowState_] = []
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lambda m: got.append(m), 10)

    sim = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "practice.practice1.launch_unitree_sim",
            "--headless",
            "--seconds",
            str(args.seconds),
        ],
        cwd=ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    t0 = time.monotonic()
    first_at = None
    while sim.poll() is None and time.monotonic() - t0 < args.seconds + 30:
        if got and first_at is None:
            first_at = time.monotonic() - t0
        time.sleep(0.05)
    if sim.poll() is None:
        sim.kill()
    sim_out = sim.stdout.read() if sim.stdout else ""
    n = len(got)
    q0 = got[-1].motor_state[0].q if got else None
    print("Cross-process vendor-sim check (domain 1, loopback)")
    print(f"  simulator exit code      {sim.returncode}")
    print(f"  LowState msgs received   {n}")
    print(f"  first message after      {first_at if first_at is None else round(first_at, 2)} s")
    print(f"  last motor_state[0].q    {q0}")
    ok = n > 0 and sim.returncode == 0
    if not ok:
        print(sim_out[-1500:])
    print("RESULT:", "PASS" if ok else "FAIL")
    sys.stdout.flush()
    import os

    os._exit(0 if ok else 1)  # DDS threads are non-daemon; exit hard once done


if __name__ == "__main__":
    main()
