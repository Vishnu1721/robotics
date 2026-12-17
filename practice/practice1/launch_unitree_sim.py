"""Launch the EXISTING Unitree MuJoCo simulator (sdk/unitree_mujoco/simulate_python) for G1.

The vendor files are reused unmodified. This wrapper only:
  * injects a `config` module (ROBOT="g1", absolute scene path, DOMAIN_ID=1, INTERFACE="lo0",
    joystick off), since the vendor config hard-codes go2 / "lo" (the Linux loopback name),
  * stubs `pygame`, which the vendor bridge imports at module level even with the joystick off
    (pygame is not installed; it is never called when USE_JOYSTICK=0),
  * pins Cyclone DDS to the macOS loopback (simulation/cyclonedds_lo0.xml).

Modes
  GUI (vendor viewer; on macOS the passive viewer needs `mjpython`):
      uv run mjpython -m practice.practice1.launch_unitree_sim --gui
  Headless check (no window). Loads the model, starts the vendor UnitreeSdk2Bridge, steps
  physics, and verifies that rt/lowstate (unitree_hg LowState_) is received on DDS domain 1:
      uv run python -m practice.practice1.launch_unitree_sim --headless --seconds 2

Simulation-only: DDS domain 1 on loopback only. This script never publishes rt/lowcmd.
In the vendor simulator nothing balances the robot, so G1 falls over unless a controller
(e.g. a policy) is connected. ENABLE_ELASTIC_BAND (`--band`) hangs it from a virtual spring.
"""

from __future__ import annotations

import argparse
import os
import runpy
import sys
import time
import types
from pathlib import Path

from robotics.unitree_compat import install_macos_shims

ROOT = Path(__file__).resolve().parents[2]
SIM_DIR = ROOT / "sdk/unitree_mujoco/simulate_python"
G1_SCENE = ROOT / "sdk/unitree_mujoco/unitree_robots/g1/scene.xml"
DDS_XML = ROOT / "simulation/cyclonedds_lo0.xml"
SIM_DOMAIN = 1


def prepare(band: bool = False) -> types.ModuleType:
    """Inject config + pygame stub and the loopback DDS config. Returns the config module."""
    if not SIM_DIR.exists():
        raise FileNotFoundError(f"{SIM_DIR} missing. Run scripts/fetch_sdks.sh")
    os.environ.setdefault("CYCLONEDDS_URI", DDS_XML.as_uri())
    cfg = types.ModuleType("config")
    cfg.ROBOT = "g1"
    cfg.ROBOT_SCENE = str(G1_SCENE)
    cfg.DOMAIN_ID = SIM_DOMAIN  # never 0 (real-robot domain)
    cfg.INTERFACE = "lo0"  # macOS loopback; vendor default "lo" is the Linux name
    cfg.USE_JOYSTICK = 0
    cfg.JOYSTICK_TYPE = "xbox"
    cfg.JOYSTICK_DEVICE = 0
    cfg.PRINT_SCENE_INFORMATION = True
    cfg.ENABLE_ELASTIC_BAND = band
    cfg.SIMULATE_DT = 0.005
    cfg.VIEWER_DT = 0.02
    sys.modules["config"] = cfg
    if "pygame" not in sys.modules:
        try:
            import pygame  # noqa: F401
        except ImportError:
            sys.modules["pygame"] = types.ModuleType("pygame")  # joystick disabled → unused
    install_macos_shims()  # macOS: RecurrentThread uses Linux timerfd (see robotics.unitree_compat)
    if str(SIM_DIR) not in sys.path:
        sys.path.insert(0, str(SIM_DIR))
    return cfg


def run_gui(band: bool) -> None:
    prepare(band)
    os.chdir(SIM_DIR)  # vendor script resolves relative assets from here
    runpy.run_path(str(SIM_DIR / "unitree_mujoco.py"), run_name="__main__")


def run_headless(seconds: float = 2.0, verbose: bool = True) -> dict:
    """Run the vendor bridge without a viewer and verify LowState arrives over DDS."""
    cfg = prepare()
    import mujoco
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    model = mujoco.MjModel.from_xml_path(cfg.ROBOT_SCENE)
    data = mujoco.MjData(model)
    model.opt.timestep = cfg.SIMULATE_DT

    ChannelFactoryInitialize(cfg.DOMAIN_ID, cfg.INTERFACE)
    from unitree_sdk2py_bridge import UnitreeSdk2Bridge  # vendor bridge, unmodified

    received: list[LowState_] = []
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lambda msg: received.append(msg), 10)

    bridge = UnitreeSdk2Bridge(model, data)
    if verbose:
        bridge.PrintSceneInformation()

    steps = int(seconds / model.opt.timestep)
    t0 = time.perf_counter()
    for _ in range(steps):
        mujoco.mj_step(model, data)
        time.sleep(model.opt.timestep)  # vendor thread publishes in wall-clock time
    wall = time.perf_counter() - t0
    last = received[-1] if received else None
    result = {
        "model": cfg.ROBOT_SCENE,
        "nq": model.nq,
        "nu": model.nu,
        "njnt": model.njnt,
        "nsensor": model.nsensor,
        "domain": cfg.DOMAIN_ID,
        "interface": cfg.INTERFACE,
        "sim_seconds": steps * model.opt.timestep,
        "wall_seconds": round(wall, 2),
        "lowstate_msgs": len(received),
        "lowstate_motor0_q": float(last.motor_state[0].q) if last else None,
        "pelvis_z_end_m": float(data.qpos[2]),
    }
    return result


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--gui", action="store_true", help="vendor viewer (use mjpython on macOS)")
    mode.add_argument("--headless", action="store_true", help="no window; verify DDS LowState")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--band", action="store_true", help="enable vendor elastic band (GUI)")
    args = ap.parse_args()
    if args.gui:
        run_gui(args.band)
    else:
        res = run_headless(args.seconds)
        print("\nHeadless Unitree G1 simulator check:")
        for k, v in res.items():
            print(f"  {k:<20} {v}")
        ok = res["lowstate_msgs"] > 0 and res["nu"] == 29
        print("\nRESULT:", "PASS" if ok else "FAIL")
        # The vendor bridge starts non-daemon DDS threads; exit hard once the check is done.
        sys.stdout.flush()
        os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
