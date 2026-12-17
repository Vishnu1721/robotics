"""Practice 1: G1 MuJoCo model, launcher, joint inspection, fixed-base sim (simulation-only)."""

import ast
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from practice.practice1.g1_sim import G1_KD, G1_KP, G1_SCENE, G1MujocoSim, load_g1_model
from practice.practice1.joints import (
    format_joint_table,
    inspect_joints,
    unactuated_joints,
)

ROOT = Path(__file__).resolve().parents[1]
VENDOR_G1_EXAMPLE = ROOT / "sdk/unitree_sdk2_python/example/g1/low_level/g1_low_level_example.py"

pytestmark = pytest.mark.skipif(not G1_SCENE.exists(), reason="unitree_mujoco not fetched")


def _vendor_g1_joint_index() -> dict[str, int]:
    """Parse class G1JointIndex from Unitree's own example (no import, no execution)."""
    tree = ast.parse(VENDOR_G1_EXAMPLE.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "G1JointIndex")
    return {
        s.targets[0].id: s.value.value
        for s in cls.body
        if isinstance(s, ast.Assign) and isinstance(s.value, ast.Constant)
    }


def _camel(name: str) -> str:
    return "".join(p.capitalize() for p in name.removesuffix("_joint").split("_"))


# ------------------------------------------------------------------ launcher
@pytest.mark.skipif(sys.platform != "darwin", reason="launcher uses lo0 (macOS loopback)")
def test_existing_unitree_simulator_launches_headless_and_publishes_lowstate():
    pytest.importorskip("unitree_sdk2py")
    r = subprocess.run(
        [
            sys.executable,
            "-m",
            "practice.practice1.launch_unitree_sim",
            "--headless",
            "--seconds",
            "1",
        ],
        capture_output=True,
        text=True,
        timeout=120,
        cwd=ROOT,
        check=False,
    )
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    assert "RESULT: PASS" in r.stdout
    msgs = int(re.search(r"lowstate_msgs\s+(\d+)", r.stdout).group(1))
    assert msgs > 50
    assert re.search(r"domain\s+1\b", r.stdout) and re.search(r"interface\s+lo0", r.stdout)


def test_launcher_never_publishes_lowcmd_and_uses_sim_domain():
    src = (ROOT / "practice/practice1/launch_unitree_sim.py").read_text()
    code = "\n".join(ln for ln in src.splitlines() if not ln.lstrip().startswith("#"))
    assert "ChannelPublisher" not in code
    assert "SIM_DOMAIN = 1" in code and 'cfg.INTERFACE = "lo0"' in code


# --------------------------------------------------------------- model load
def test_vendor_g1_model_loads():
    m = mujoco.MjModel.from_xml_path(str(G1_SCENE))
    assert (m.nu, m.njnt, m.nq) == (29, 30, 36)
    assert m.joint(0).name == "floating_base_joint"


def test_fixed_base_variant_removes_free_joint_only():
    m = load_g1_model(fixed_base=True, lift_m=0.1)
    assert (m.nu, m.njnt, m.nq) == (29, 29, 29)
    assert "floating_base_joint" not in [m.joint(i).name for i in range(m.njnt)]


# ---------------------------------------------------------- joint inspection
def test_joint_order_matches_unitree_g1_joint_index():
    sim = G1MujocoSim()
    vendor = _vendor_g1_joint_index()
    joints = inspect_joints(sim.model, sim.data)
    assert len(joints) == 29
    for j in joints:
        assert vendor[_camel(j.name)] == j.index, j.name


def test_joint_info_fields_and_units():
    sim = G1MujocoSim()
    joints = sim.joints()
    for j in joints:
        assert j.type == "hinge" and j.limited and j.lower < j.upper
        assert j.position == pytest.approx(0.0) and j.velocity == pytest.approx(0.0)
        assert j.ctrl_min < 0 < j.ctrl_max
    knee = next(j for j in joints if j.name == "left_knee_joint")
    assert (knee.lower, knee.upper) == pytest.approx((-0.087267, 2.8798), abs=1e-3)
    assert knee.near_limit  # 0 rad is within 5% of its lower limit


def test_joint_table_filter_and_degrees():
    sim = G1MujocoSim()
    txt = format_joint_table(sim.joints(), "right_elbow")
    assert "right_elbow_joint" in txt and "left_elbow" not in txt and "1 of 29" in txt
    assert "deg" in format_joint_table(sim.joints(), degrees=True).splitlines()[0]


def test_unactuated_joints_reports_floating_base():
    m = mujoco.MjModel.from_xml_path(str(G1_SCENE))
    assert unactuated_joints(m) == [(0, "floating_base_joint", "free")]


# ---------------------------------------------------------------- simulation
def test_gains_match_unitree_example():
    src = VENDOR_G1_EXAMPLE.read_text()

    def parse(name):
        body = re.search(rf"^{name} = \[(.*?)\]", src, re.DOTALL | re.MULTILINE).group(1)
        return [float(x) for x in re.findall(r"[-\d.]+", re.sub(r"#.*", "", body))]

    assert parse("Kp") == list(G1_KP)
    assert parse("Kd") == list(G1_KD)


def test_fixed_base_holds_zero_pose_and_is_lifted():
    sim = G1MujocoSim()
    sim.step(1000)  # 2 s
    assert np.abs(sim.q).max() < 1e-3
    assert sim.pelvis_height == pytest.approx(0.893, abs=1e-3)
    assert sim.data.ncon == 0  # feet clear of the floor (gantry)


def test_floating_base_falls_without_balance_controller():
    sim = G1MujocoSim(fixed_base=False)
    z0 = sim.pelvis_height
    sim.step(1000)
    assert sim.pelvis_height < z0 - 0.3  # documents the limitation


def test_gravity_compensation_removes_sag():
    tgt = np.zeros(29)
    tgt[23], tgt[24] = -1.3, -1.57  # right shoulder roll / yaw: arm out to the side
    errs = {}
    for gc in (False, True):
        sim = G1MujocoSim(gravity_comp=gc)
        sim.set_targets(tgt)
        sim.step(1500)
        errs[gc] = np.abs(sim.q - tgt).max()
    assert errs[False] > 0.3  # PD alone: waist sags ~0.46 rad
    assert errs[True] < 0.03


def test_motor_off_joint_drops_under_gravity():
    sim = G1MujocoSim()
    tgt = np.zeros(29)
    tgt[23], tgt[24] = -1.3, -1.57
    sim.set_targets(tgt)
    sim.step(1000)
    assert sim.q[23] == pytest.approx(-1.3, abs=0.03)
    sim.motor_enabled[23] = False
    sim.step(1000)
    assert sim.q[23] > -0.3  # fell back toward the body


def test_set_targets_validation_and_clipping():
    sim = G1MujocoSim()
    with pytest.raises(ValueError):
        sim.set_targets(np.zeros(5))
    with pytest.raises(ValueError):
        sim.set_targets(np.full(29, np.nan))
    sim.set_targets(np.full(29, 100.0))
    assert np.all(sim.q_des <= sim.upper)
