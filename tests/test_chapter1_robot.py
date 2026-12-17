"""Chapter 1: MockRobot high-level actions, status, plotting and simulation-only guarantees."""

import ast
import json
import math
from pathlib import Path

import numpy as np
import pytest

from practice.chapter1 import MockRobot, TwoLinkArm
from practice.chapter1.robot import min_jerk

CH1 = Path(__file__).resolve().parents[1] / "practice/chapter1"


@pytest.fixture
def robot() -> MockRobot:
    return MockRobot()


def test_min_jerk_profile():
    assert min_jerk(0.0) == 0.0 and min_jerk(1.0) == 1.0 and min_jerk(0.5) == pytest.approx(0.5)
    assert min_jerk(-1.0) == 0.0 and min_jerk(2.0) == 1.0


def test_move_joints_reaches_target(robot):
    res = robot.move_joints(0.8, -0.6)
    assert res.success, res.message
    assert robot.arm.angles == pytest.approx((0.8, -0.6), abs=0.01)
    assert res.log.target.shape == res.log.actual.shape == (len(res.log.t), 2)


def test_move_joints_rejects_out_of_limit_and_does_not_move(robot):
    before = robot.controller.positions
    res = robot.move_joints(0.0, 3.0)
    assert not res.success and "outside limits" in res.message
    assert robot.controller.positions == before


def test_move_to_reachable_point(robot):
    res = robot.move_to(0.30, 0.30)
    assert res.success
    assert robot.arm.end_effector() == pytest.approx((0.30, 0.30), abs=5e-3)  # m


def test_move_to_unreachable_fails_without_moving(robot):
    robot.move_joints(0.3, 0.3)
    before = robot.controller.positions
    res = robot.move_to(1.0, 1.0)
    assert not res.success and "beyond max reach" in res.message
    assert robot.controller.positions == before
    assert robot.get_status()["last_action"]["success"] is False


def test_move_under_load_still_converges():
    r = MockRobot(disturbance=-0.5)
    res = r.move_joints(1.0, 0.5)
    assert res.success, res.message


def test_wave_oscillates_elbow_and_returns(robot):
    start = robot.controller.positions
    res = robot.wave(cycles=3, amplitude=0.4, frequency=1.0)
    assert res.success, res.message
    assert robot.controller.positions == pytest.approx(start, abs=0.01)
    at_pose = np.isclose(res.log.target[:, 0], 1.2)  # swing segment: shoulder held at pose
    elbow_target = res.log.target[at_pose, 1]
    assert elbow_target.max() == pytest.approx(0.8 + 0.4, abs=0.02)
    assert elbow_target.min() == pytest.approx(0.8 - 0.4, abs=0.02)
    # count peaks of the swing (sign changes of the derivative while at wave pose)
    elbow_actual = res.log.actual[:, 1]
    peaks = np.sum(
        (elbow_actual[1:-1] > elbow_actual[:-2])
        & (elbow_actual[1:-1] > elbow_actual[2:])
        & (elbow_actual[1:-1] > 0.95)
    )
    assert peaks == 3
    assert res.log.max_abs_error < 0.1  # rad, tracking during the swing
    assert len(robot.history) == 1 and robot.history[0].name == "wave"


@pytest.mark.parametrize(
    "kwargs", [{"cycles": 0}, {"amplitude": 0.0}, {"frequency": -1.0}, {"amplitude": 2.5}]
)
def test_wave_rejects_invalid_arguments(robot, kwargs):
    before = robot.controller.positions
    res = robot.wave(**kwargs)
    assert not res.success
    assert robot.controller.positions == before


def test_home(robot):
    robot.move_joints(1.0, 1.0)
    assert robot.home().success
    assert robot.arm.angles == pytest.approx((0.0, 0.0), abs=0.01)


def test_get_status_contents_units_and_json(robot):
    s0 = robot.get_status()
    assert s0["last_action"] is None and s0["actions_run"] == 0
    robot.move_joints(math.pi / 4, 0.5)
    s = robot.get_status()
    json.dumps(s)  # serialisable, no numpy types
    assert s["mode"] == "sim"
    assert s["hardware_connected"] is False
    assert s["units"]["angle"] == "rad" and s["units"]["length"] == "m"
    sh = s["joints"]["shoulder"]
    assert sh["position_rad"] == pytest.approx(math.pi / 4, abs=0.01)
    assert sh["position_deg"] == pytest.approx(math.degrees(sh["position_rad"]))
    assert type(sh["position_rad"]) is float
    ee = TwoLinkArm().forward_kinematics(sh["position_rad"], s["joints"]["elbow"]["position_rad"])[
        1
    ]
    assert (s["end_effector_m"]["x"], s["end_effector_m"]["y"]) == pytest.approx(ee)
    assert s["last_action"]["name"] == "move_joints" and s["last_action"]["success"]
    assert s["sim_time_s"] == pytest.approx(2.0)


def test_non_finite_arguments_rejected(robot):
    assert not robot.move_joints(math.nan, 0.0).success
    assert not robot.move_to(math.inf, 0.0).success


# ----------------------------------------------------- simulation-only guarantee
FORBIDDEN_IMPORTS = {
    "unitree_sdk2py",
    "cyclonedds",
    "socket",
    "serial",
    "requests",
    "httpx",
    "websockets",
    "rclpy",
    "limxsdk",
}


@pytest.mark.parametrize("path", sorted(CH1.glob("*.py")), ids=lambda p: p.name)
def test_chapter1_has_no_hardware_or_network_imports(path):
    tree = ast.parse(path.read_text())
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported |= {a.name.split(".")[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
            imported.add(node.module.split(".")[0])
    assert not (imported & FORBIDDEN_IMPORTS)


# ------------------------------------------------------------------ plotting
def test_plots_render_to_files(tmp_path):
    pytest.importorskip("matplotlib")
    import matplotlib

    matplotlib.use("Agg")
    from practice.chapter1 import demo

    summary = demo.run(tmp_path)
    pngs = sorted(p.name for p in tmp_path.glob("*.png"))
    assert pngs == [
        "01_forward_kinematics.png",
        "02_inverse_kinematics.png",
        "03_p_vs_pid_step.png",
        "04_move_to_tracking.png",
        "05_wave_tracking.png",
        "06_wave_path.png",
    ]
    assert all((tmp_path / p).stat().st_size > 10_000 for p in pngs)
    assert summary["actions"]["move_to"]["success"]
    assert not summary["actions"]["move_to_unreachable"]["success"]
    assert summary["actions"]["wave"]["success"]
    assert json.loads((tmp_path / "summary.json").read_text())["status"]["mode"] == "sim"
