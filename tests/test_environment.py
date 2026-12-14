"""Environment smoke tests. Simulation-only: no robot connection, no motor commands."""

import importlib.util
import sys
from pathlib import Path

import pytest
from pydantic import ValidationError

from robotics.config import Settings

ROOT = Path(__file__).resolve().parents[1]


def test_python_is_311_in_project_venv():
    assert sys.version_info[:2] == (3, 11)
    assert Path(sys.prefix).resolve() == (ROOT / ".venv").resolve()


@pytest.mark.parametrize(
    "mod", ["numpy", "scipy", "anyio", "httpx", "websockets", "tenacity", "pydantic", "dotenv"]
)
def test_core_imports(mod):
    assert importlib.util.find_spec(mod) is not None


def test_settings_default_to_sim(monkeypatch):
    monkeypatch.delenv("ROBOT_MODE", raising=False)
    s = Settings(_env_file=None)
    assert s.robot_mode == "sim"
    assert s.unitree_domain_id == 1


def test_settings_reject_real_robot(monkeypatch):
    with pytest.raises(ValidationError):
        Settings(_env_file=None, robot_mode="real")
    with pytest.raises(ValidationError):
        Settings(_env_file=None, unitree_domain_id=0)


async def test_async_runtime():
    import anyio.lowlevel

    await anyio.lowlevel.checkpoint()


@pytest.mark.skipif(importlib.util.find_spec("mujoco") is None, reason="sim extra not installed")
def test_mujoco_loads_unitree_g1_passively():
    import mujoco

    scene = ROOT / "sdk/unitree_mujoco/unitree_robots/g1/scene_29dof.xml"
    if not scene.exists():
        pytest.skip("unitree_mujoco not fetched")
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    for _ in range(50):  # passive physics only; ctrl stays zero
        mujoco.mj_step(m, d)
    assert m.nu > 0 and (d.ctrl == 0).all()
