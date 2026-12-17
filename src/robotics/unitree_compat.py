"""Run unitree_sdk2py code on macOS against a *simulator*, safely.

Two problems this solves (both verified on this Mac):

1. ``unitree_sdk2py.utils.thread.RecurrentThread`` uses Linux ``timerfd_create``. Every Unitree
   low-level / arm-SDK Python example (G1, R1, H2) imports it, so they crash on macOS.
   ``install_macos_shims()`` swaps in an equivalent ``time.sleep``-paced thread (in memory only).
2. All Unitree examples call ``ChannelFactoryInitialize(0, iface)``: DDS domain 0 is the REAL
   robot domain. ``sim_channel_init()`` refuses domain 0 and pins DDS to loopback.

Usage in your own script::

    from robotics.unitree_compat import sim_channel_init
    sim_channel_init()          # domain 1, lo0, shims installed; then use unitree_sdk2py normally

Simulation-only. Nothing here can reach a robot: loopback interface + non-zero domain.
"""

from __future__ import annotations

import os
import sys
import threading
import time
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LOOPBACK_DDS_XML = ROOT / "simulation/cyclonedds_lo0.xml"
REAL_ROBOT_DOMAIN = 0
SIM_DOMAIN = 1


class _RecurrentThread:
    """Drop-in for unitree_sdk2py.utils.thread.RecurrentThread (interval, target, name; Start/Wait)."""

    def __init__(self, interval=1.0, target=None, name=None, args=(), kwargs=None):
        self._interval, self._target = interval, target
        self._args, self._kwargs = args, kwargs or {}
        self._quit = threading.Event()
        self._thread = threading.Thread(target=self._loop, name=name, daemon=True)

    def _loop(self):
        nxt = time.monotonic()
        while not self._quit.is_set():
            try:
                self._target(*self._args, **self._kwargs)
            except Exception as e:  # noqa: BLE001 (mirror vendor behaviour: log and continue)
                print(f"[RecurrentThread shim] target raised {e!r}")
            if self._interval and self._interval > 0:
                nxt += self._interval
                self._quit.wait(max(0.0, nxt - time.monotonic()))

    def Start(self):
        self._thread.start()

    def Wait(self, timeout=None):
        self._quit.set()
        self._thread.join(timeout)


def install_macos_shims() -> bool:
    """Install the RecurrentThread shim on macOS. Returns True if installed (no-op on Linux)."""
    if sys.platform != "darwin":
        return False
    name = "unitree_sdk2py.utils.thread"
    if getattr(sys.modules.get(name), "_RBL_SHIM", False):
        return True
    import unitree_sdk2py.utils as utils_pkg  # importing the package does not load thread.py

    shim = types.ModuleType(name)
    shim.RecurrentThread = _RecurrentThread
    shim._RBL_SHIM = True
    sys.modules[name] = shim
    utils_pkg.thread = shim
    return True


def sim_channel_init(domain: int = SIM_DOMAIN, interface: str | None = None) -> None:
    """ChannelFactoryInitialize for simulation: non-zero domain, loopback only, macOS shims."""
    if domain == REAL_ROBOT_DOMAIN:
        raise ValueError("DDS domain 0 is the real-robot domain; simulation uses 1")
    interface = interface or ("lo0" if sys.platform == "darwin" else "lo")
    if interface not in ("lo", "lo0"):
        raise ValueError(f"simulation must use the loopback interface, not {interface!r}")
    os.environ.setdefault("CYCLONEDDS_URI", LOOPBACK_DDS_XML.as_uri())
    install_macos_shims()
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(domain, interface)
