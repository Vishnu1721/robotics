"""Practice 1: RobotAdapter, trajectories, gestures, action states/feedback/cancel/timeout, CLI."""

import ast
import json
import threading
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")

from practice.practice1 import (
    ActionExecutor,
    ActionState,
    AdapterError,
    G1SimAdapter,
    JointTrajectory,
    Keyframe,
    RobotAdapter,
    TargetValidationError,
    TwoLinkArmSimAdapter,
    cli,
    validate_targets,
)
from practice.practice1.g1_sim import G1_SCENE

ROOT = Path(__file__).resolve().parents[1]
needs_g1 = pytest.mark.skipif(not G1_SCENE.exists(), reason="unitree_mujoco not fetched")


@pytest.fixture(params=["arm", pytest.param("g1", marks=needs_g1)])
def adapter(request) -> RobotAdapter:
    return G1SimAdapter() if request.param == "g1" else TwoLinkArmSimAdapter()


@pytest.fixture
def arm() -> TwoLinkArmSimAdapter:
    return TwoLinkArmSimAdapter()


# --------------------------------------------------------------------- adapter
def test_adapter_is_abstract():
    with pytest.raises(TypeError):
        RobotAdapter()


def test_adapter_interface(adapter):
    assert adapter.SIMULATION_ONLY is True
    names, lim = adapter.joint_names, adapter.joint_limits()
    assert set(names) == set(lim) and all(lo < hi for lo, hi in lim.values())
    st = adapter.read_state()
    assert set(st.positions) == set(names) == set(st.velocities) == set(st.targets)
    t0 = st.time_s
    adapter.step()
    assert adapter.read_state().time_s == pytest.approx(t0 + adapter.control_dt)


@pytest.mark.parametrize("bad", [{"nope": 0.0}, {"elbow": float("nan")}, {"elbow": 99.0}])
def test_set_joint_targets_rejects_and_keeps_previous(arm, bad):
    before = arm.read_state().targets
    with pytest.raises(AdapterError):
        arm.set_joint_targets(bad)
    assert arm.read_state().targets == before


def test_executor_refuses_non_simulation_adapter(arm):
    arm.SIMULATION_ONLY = False
    with pytest.raises(AdapterError):
        ActionExecutor(arm)


def test_unknown_fault_rejected(adapter):
    with pytest.raises(AdapterError):
        adapter.inject_fault("not_a_joint")


# ------------------------------------------------------------------ trajectory
LIM = {"a": (-1.0, 1.0), "b": (-2.0, 2.0)}


def test_validate_targets_collects_problems():
    probs = validate_targets({"a": 5.0, "b": float("inf"), "c": 0.0, "d": "x"}, LIM | {"d": (0, 1)})
    assert len(probs) == 4
    assert validate_targets({"a": 0.5}, LIM) == []
    assert validate_targets({"a": 0.99}, LIM, margin=0.02)  # inside limit but inside margin


def test_trajectory_min_jerk_endpoints_and_zero_velocity():
    tr = JointTrajectory(
        {"a": 0.0, "b": 0.0},
        [Keyframe(1.0, {"a": 0.5}, "up"), Keyframe(1.0, {"a": -0.5, "b": 1.0}, "down")],
        LIM,
        max_speed=10.0,
    )
    assert tr.duration == 2.0
    assert tr.sample(0.0) == {"a": 0.0, "b": 0.0}
    assert tr.sample(1.0)["a"] == pytest.approx(0.5)
    assert tr.sample(5.0) == pytest.approx({"a": -0.5, "b": 1.0})  # clamped past the end
    h = 1e-4
    for t in (1e-4, 1.0, 2.0 - 1e-4):  # velocity ~0 at keyframes
        v = (tr.sample(t + h)["a"] - tr.sample(t - h)["a"]) / (2 * h)
        assert abs(v) < 1e-2
    assert tr.phase(0.5) == "up" and tr.phase(1.5) == "down"
    ts = np.linspace(0, 2, 2001)  # continuity
    a = np.array([tr.sample(t)["a"] for t in ts])
    assert np.max(np.abs(np.diff(a))) < 0.002


def test_trajectory_rejects_speed_duration_limits():
    with pytest.raises(TargetValidationError) as e:
        JointTrajectory(
            {"a": 0.0},
            [
                Keyframe(0.1, {"a": 0.9}),
                Keyframe(0.0, {"a": 0.0}),
                Keyframe(1.0, {"a": 3.0}),
                Keyframe(1.0, {"zz": 0.0}),
            ],
            LIM,
            max_speed=2.0,
        )
    p = e.value.problems
    assert len(p) == 4
    assert any("peak speed" in x for x in p) and any("duration" in x for x in p)
    assert any("outside safe range" in x for x in p) and any("unknown joint" in x for x in p)
    assert "(+1 more)" in str(e.value)


# -------------------------------------------------------------------- gestures
@needs_g1
@pytest.mark.parametrize("side", ["right", "left"])
def test_g1_wave_pose_puts_hand_above_elbow(side):
    import mujoco

    ad = G1SimAdapter()
    ex = ActionExecutor(ad)
    assert ex.execute("raise_hand", {"arm": side}).state is ActionState.SUCCEEDED
    d = ad.sim.data
    mujoco.mj_forward(ad.sim.model, d)
    hand = d.body(f"{side}_wrist_yaw_link").xpos
    elbow = d.body(f"{side}_elbow_link").xpos
    shoulder = d.body(f"{side}_shoulder_pitch_link").xpos
    assert hand[2] > elbow[2] + 0.1  # forearm points up
    assert abs(elbow[1]) > abs(shoulder[1]) + 0.1  # upper arm out to the side
    assert np.sign(hand[1]) == (-1 if side == "right" else 1)  # robot's right is −y


# --------------------------------------------------------------------- actions
def test_greeting_succeeds_with_feedback(adapter):
    ex = ActionExecutor(adapter)
    fb = []
    o = ex.execute("greeting", on_feedback=fb.append)
    assert o.state is ActionState.SUCCEEDED, o.message
    assert o.final_error_rad < ex.tolerance
    assert o.max_tracking_error_rad < 0.15
    running = [f for f in fb if f.state is ActionState.RUNNING]
    assert len(running) == o.feedback_count >= 50  # 10 Hz over 5.9 s
    progress = [f.progress for f in running]
    assert progress == sorted(progress) and progress[-1] == pytest.approx(1.0, abs=0.02)
    assert fb[-1].state is ActionState.SUCCEEDED
    assert [s for s, _ in o.transitions] == ["PENDING", "RUNNING", "SUCCEEDED"]
    assert {"raise", "return"} <= {f.phase for f in running}
    # returned to start pose
    assert max(abs(v) for v in adapter.read_state().positions.values()) < 0.05


def test_cancel_after_sim_time_then_safe_stop(adapter):
    ex = ActionExecutor(adapter)
    o = ex.execute("greeting", cancel_after_s=1.5)
    assert o.state is ActionState.CANCELLED and "1.50" in o.message
    assert o.elapsed_s == pytest.approx(1.5 + ex.stop_hold_s, abs=0.01)
    st = adapter.read_state()
    assert max(abs(v) for v in st.velocities.values()) < 0.2  # came to rest holding position
    assert st.targets == pytest.approx(st.positions, abs=0.05)


def test_cancel_from_feedback_callback(arm):
    ex = ActionExecutor(arm)
    h = ex.submit("greeting")

    def cb(f):
        if f.progress > 0.3:
            h.cancel("operator pressed stop")

    o = ex.run(h, on_feedback=cb)
    assert o.state is ActionState.CANCELLED and o.message == "operator pressed stop"
    assert 0.3 < o.elapsed_s / o.planned_duration_s < 0.5


def test_cancel_from_another_thread_realtime(arm):
    ex = ActionExecutor(arm)
    h = ex.submit("greeting")
    threading.Timer(0.3, h.cancel, args=("thread cancel",)).start()
    o = ex.run(h, realtime=True)
    assert o.state is ActionState.CANCELLED and o.message == "thread cancel"
    assert o.elapsed_s < 1.5


def test_keyboard_interrupt_cancels(arm, monkeypatch):
    ex = ActionExecutor(arm)
    orig, calls = arm.step, {"n": 0}

    def step():
        calls["n"] += 1
        if calls["n"] == 200:
            raise KeyboardInterrupt
        orig()

    monkeypatch.setattr(arm, "step", step)
    o = ex.execute("greeting")
    assert o.state is ActionState.CANCELLED and "Ctrl+C" in o.message


def test_timeout_during_motion(adapter):
    ex = ActionExecutor(adapter)
    o = ex.execute("greeting", timeout_s=1.0)
    assert o.state is ActionState.TIMED_OUT and "during motion" in o.message
    assert o.elapsed_s == pytest.approx(1.0 + ex.stop_hold_s, abs=0.01)


def test_timeout_when_motor_fault_prevents_settling(adapter):
    joint = "right_shoulder_roll_joint" if adapter.name.startswith("g1") else "shoulder"
    adapter.inject_fault(joint)
    assert adapter.read_state().faults == {joint: "motor_off"}
    o = ActionExecutor(adapter).execute("raise_hand")
    assert o.state is ActionState.TIMED_OUT and "did not settle" in o.message
    adapter.clear_faults()
    assert ActionExecutor(adapter).execute("raise_hand").state is ActionState.SUCCEEDED


@pytest.mark.parametrize(
    ("name", "params", "timeout", "fragment"),
    [
        ("dance", {}, None, "unknown action"),
        ("greeting", {"amplitude": 2.0}, None, "amplitude"),
        ("greeting", {"cycles": "lots"}, None, "not a int"),
        ("greeting", {"color": "red"}, None, "unknown parameter"),
        ("greeting", {"period": 0.3}, None, "peak speed"),
        ("greeting", {"arm": "middle"}, None, "arm must be"),
        ("greeting", {}, -1.0, "timeout_s"),
        ("home", {"duration_s": 0.0}, None, "duration_s"),
    ],
)
def test_invalid_actions_rejected_without_motion(adapter, name, params, timeout, fragment):
    ex = ActionExecutor(adapter)
    before = adapter.read_state()
    o = ex.execute(name, params, timeout)
    assert o.state is ActionState.REJECTED and fragment in o.message
    after = adapter.read_state()
    assert after.time_s == before.time_s and after.positions == before.positions
    assert ex.history[-1] is o


def test_busy_executor_rejects_second_action(arm):
    ex = ActionExecutor(arm)
    seen = {}

    def cb(f):
        if "second" not in seen and f.progress > 0.1:
            seen["second"] = ex.execute("home")

    first = ex.execute("greeting", on_feedback=cb)
    assert first.state is ActionState.SUCCEEDED
    assert seen["second"].state is ActionState.REJECTED and "busy" in seen["second"].message


def test_simulation_error_reports_failed(arm, monkeypatch):
    def boom():
        raise FloatingPointError("simulation diverged")

    monkeypatch.setattr(arm, "step", boom)
    o = ActionExecutor(arm).execute("greeting")
    assert o.state is ActionState.FAILED and "diverged" in o.message


def test_handle_cannot_run_twice(arm):
    ex = ActionExecutor(arm)
    h = ex.submit("home")
    ex.run(h)
    with pytest.raises(RuntimeError):
        ex.run(h)


def test_outcome_summary_is_json(arm):
    o = ActionExecutor(arm).execute("greeting", {"cycles": 1})
    s = json.loads(json.dumps(o.summary()))
    assert s["state"] == "SUCCEEDED" and s["params"] == {"cycles": 1}


# ------------------------------------------------------------------------- CLI
def test_cli_joints_and_gestures(capsys):
    assert cli.main(["--robot", "arm", "joints"]) == 0
    assert "shoulder" in capsys.readouterr().out
    assert cli.main(["gestures"]) == 0
    assert "greeting" in capsys.readouterr().out


@needs_g1
def test_cli_g1_joints_json(capsys):
    assert cli.main(["joints", "--json"]) == 0
    rows = json.loads(capsys.readouterr().out)
    assert len(rows) == 29 and rows[25]["name"] == "right_elbow_joint"


def test_cli_run_outcomes_exit_codes(capsys, tmp_path):
    pytest.importorskip("matplotlib")
    png = tmp_path / "g.png"
    assert (
        cli.main(["--robot", "arm", "run", "greeting", "--set", "cycles=1", "--plot", str(png)])
        == 0
    )
    assert png.stat().st_size > 10_000
    assert cli.main(["--robot", "arm", "run", "dance"]) == 2
    assert "REJECTED" in capsys.readouterr().out
    assert cli.main(["--robot", "arm", "run", "greeting", "--cancel-after", "1", "--json"]) == 2
    out = capsys.readouterr().out
    assert json.loads(out[out.index("{") :])["state"] == "CANCELLED"


@needs_g1
def test_cli_g1_snapshots(tmp_path, capsys):
    pytest.importorskip("PIL")
    sheet = tmp_path / "frames.png"
    assert cli.main(["run", "raise_hand", "--snapshots", str(sheet)]) == 0
    assert sheet.stat().st_size > 10_000


def test_interactive_shell_commands(capsys, tmp_path):
    pytest.importorskip("matplotlib")
    sh = cli.Shell("arm", realtime=False)
    for line in [
        "status",
        "joints",
        "gestures",
        "do greeting cycles=1",
        "do dance",
        "fault shoulder",
        "fault",
        "fault clear",
        f"plot {tmp_path / 'p.png'}",
        "history",
        "fk 0 0",
        "ik 1 1",
        "ik 0.3 0.2",
        "do",
        "do greeting cycles",
    ]:
        sh.onecmd(line)
    out = capsys.readouterr().out
    assert "SUCCEEDED" in out and "REJECTED" in out and "unreachable" in out
    assert "end effector (0.5500, 0.0000) m" in out and "error: expected key=value" in out
    assert (tmp_path / "p.png").exists()
    assert sh.onecmd("quit") is True


# ---------------------------------------------------------------- safety/static
FORBIDDEN = {"socket", "requests", "httpx", "websockets", "rclpy", "limxsdk", "serial"}


@pytest.mark.parametrize(
    "path", sorted((ROOT / "practice/practice1").glob("*.py")), ids=lambda p: p.name
)
def test_practice1_has_no_network_or_hardware_imports(path):
    tree = ast.parse(path.read_text())
    mods = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            mods |= {a.name.split(".")[0] for a in n.names}
        elif isinstance(n, ast.ImportFrom) and n.module and n.level == 0:
            mods.add(n.module.split(".")[0])
    assert not mods & FORBIDDEN
    if path.name != "launch_unitree_sim.py":  # only the vendor-sim launcher touches DDS
        assert not mods & {"unitree_sdk2py", "cyclonedds"}


# ------------------------------------------------------------- docs integrity
def test_sdk_paths_cited_in_practice1_doc_exist():
    import re

    doc = (ROOT / "docs/practice1.md").read_text()
    paths = {p.rstrip("/.,") for p in re.findall(r"`(sdk/[^`\s…]+)`", doc)}
    assert len(paths) >= 20
    missing = sorted(p for p in paths if not (ROOT / p).exists())
    assert not missing, missing
