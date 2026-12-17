"""robotics.unitree_compat: macOS shims + simulation-only DDS channel init."""

import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from robotics import unitree_compat as uc

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("kwargs", [{"domain": 0}, {"interface": "en0"}, {"interface": "enp3s0"}])
def test_sim_channel_init_refuses_robot_settings(kwargs):
    with pytest.raises(ValueError):
        uc.sim_channel_init(**kwargs)


def test_recurrent_thread_shim_runs_and_stops():
    hits = []
    t = uc._RecurrentThread(interval=0.01, target=lambda: hits.append(time.monotonic()), name="t")
    t.Start()
    time.sleep(0.12)
    t.Wait(1.0)
    n = len(hits)
    time.sleep(0.05)
    assert 5 <= n <= 20 and len(hits) == n  # ran at ~100 Hz, then stopped
    assert not any(th.name == "t" for th in threading.enumerate())


@pytest.mark.skipif(sys.platform != "darwin", reason="shim is macOS-only")
def test_shim_makes_vendor_thread_module_importable_on_macos():
    pytest.importorskip("unitree_sdk2py")
    code = (
        "from robotics.unitree_compat import install_macos_shims; assert install_macos_shims();"
        "from unitree_sdk2py.utils.thread import RecurrentThread; print(RecurrentThread.__module__)"
    )
    r = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        timeout=60,
        cwd=ROOT,
        check=False,
    )
    assert r.returncode == 0, r.stderr
    assert "robotics.unitree_compat" in r.stdout


@pytest.mark.skipif(sys.platform != "darwin", reason="uses macOS loopback lo0")
def test_cross_process_vendor_sim_bridge():
    pytest.importorskip("unitree_sdk2py")
    r = subprocess.run(
        [sys.executable, "scripts/sim_bridge_check.py", "--seconds", "3"],
        capture_output=True,
        text=True,
        timeout=120,
        cwd=ROOT,
        check=False,
    )
    assert r.returncode == 0, r.stdout[-1500:] + r.stderr[-1500:]
    assert "RESULT: PASS" in r.stdout
