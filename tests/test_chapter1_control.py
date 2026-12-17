"""Chapter 1: simulated joint plant, P and PID control (units: rad, rad/s, N·m, s)."""

import math

import numpy as np
import pytest

from practice.chapter1 import JointLimits, JointPlant, PIDController, simulate
from practice.chapter1.control import (
    DEFAULT_P_GAINS,
    DEFAULT_PID_GAINS,
    ROBOT_PID_GAINS,
    JointPositionController,
    step_setpoint,
)

LOAD = -0.5  # N·m constant disturbance


def run(gains, disturbance=0.0, target=1.0, duration=10.0, **ctrl_kw):
    ctrl = PIDController(**gains, output_limit=5.0, **ctrl_kw)
    return simulate(ctrl, JointPlant(disturbance=disturbance), step_setpoint(target), duration)


# --------------------------------------------------------------------- plant
def test_plant_at_rest_stays_at_rest():
    p = JointPlant(q=0.3)
    for _ in range(1000):
        p.step(0.0, 0.001)
    assert p.q == pytest.approx(0.3) and p.qd == pytest.approx(0.0)


def test_plant_torque_saturation():
    p = JointPlant(torque_limit=2.0)
    assert p.step(100.0, 0.001) == 2.0
    assert p.step(-100.0, 0.001) == -2.0


def test_plant_terminal_velocity_matches_physics():
    p = JointPlant(inertia=0.05, damping=0.1)
    for _ in range(20000):  # 20 s at 1 kHz
        p.step(1.0, 0.001)
    assert p.qd == pytest.approx(1.0 / 0.1, rel=1e-3)  # u / b rad/s


def test_plant_hard_stop():
    p = JointPlant(limits=JointLimits(-0.5, 0.5))
    for _ in range(5000):
        p.step(5.0, 0.001)
    assert p.q == pytest.approx(0.5) and p.qd == 0.0


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_plant_rejects_non_finite_torque(bad):
    with pytest.raises(ValueError):
        JointPlant().step(bad, 0.001)


def test_plant_rejects_bad_parameters():
    with pytest.raises(ValueError):
        JointPlant(inertia=0.0)
    with pytest.raises(ValueError):
        JointPlant().step(0.0, 0.0)


# ---------------------------------------------------------------- controller
def test_p_controller_output_is_kp_times_error():
    c = PIDController(kp=3.0)
    assert c.kind == "P"
    assert c.update(1.0, 0.25, 0.001) == pytest.approx(2.25)


def test_pid_kind_and_negative_gains():
    assert PIDController(1, 1, 1).kind == "PID"
    with pytest.raises(ValueError):
        PIDController(kp=-1.0)
    with pytest.raises(ValueError):
        PIDController(kp=1.0, derivative_on="bogus")


def test_output_clamped():
    c = PIDController(kp=100.0, output_limit=5.0)
    assert c.update(1.0, 0.0, 0.001) == 5.0
    assert c.update(-1.0, 0.0, 0.001) == -5.0


def test_anti_windup_freezes_integrator_while_saturated():
    c = PIDController(kp=10.0, ki=100.0, output_limit=1.0)
    for _ in range(1000):
        c.update(1.0, 0.0, 0.001)  # output saturated the whole time
    assert c.integral == pytest.approx(0.0)


def test_derivative_on_measurement_has_no_setpoint_kick():
    c = PIDController(kp=0.0, kd=1.0)
    c.update(0.0, 0.0, 0.001)
    assert c.update(1.0, 0.0, 0.001) == pytest.approx(0.0)  # setpoint step, measurement unchanged
    c2 = PIDController(kp=0.0, kd=1.0, derivative_on="error")
    c2.update(0.0, 0.0, 0.001)
    assert c2.update(1.0, 0.0, 0.001) == pytest.approx(1000.0)  # kick when on error


def test_reset_clears_state():
    c = PIDController(kp=1.0, ki=1.0, kd=1.0)
    for _ in range(10):
        c.update(1.0, 0.0, 0.01)
    c.reset()
    assert c.integral == 0.0
    assert c.update(1.0, 0.0, 0.01) == pytest.approx(1.0 + 0.01)  # kp·e + ki·e·dt, no D yet


# ------------------------------------------------------ closed-loop behaviour
def test_p_control_without_load_converges():
    m = run(DEFAULT_P_GAINS, duration=15.0).metrics()
    assert m["steady_state_error_rad"] < 1e-3


def test_p_control_with_load_has_steady_state_error_d_over_kp():
    m = run(DEFAULT_P_GAINS, disturbance=LOAD, duration=15.0).metrics()
    expected = abs(LOAD) / DEFAULT_P_GAINS["kp"]  # 0.1 rad
    assert m["steady_state_error_rad"] == pytest.approx(expected, rel=0.02)


def test_pid_eliminates_steady_state_error_under_load():
    m = run(DEFAULT_PID_GAINS, disturbance=LOAD, duration=6.0).metrics()
    assert m["steady_state_error_rad"] < 1e-4
    assert m["settling_time_s"] < 2.0


def test_pid_beats_p_on_overshoot_and_iae():
    p = run(DEFAULT_P_GAINS, disturbance=LOAD, duration=6.0).metrics()
    pid = run(DEFAULT_PID_GAINS, disturbance=LOAD, duration=6.0).metrics()
    assert pid["overshoot_pct"] < p["overshoot_pct"]
    assert pid["iae_rad_s"] < p["iae_rad_s"]
    assert math.isinf(p["settling_time_s"]) or p["settling_time_s"] > pid["settling_time_s"]


def test_robot_gains_are_well_damped_on_a_raw_step():
    # Robot gains are tuned for smooth min-jerk targets; a raw step is the worst case
    # (derivative-on-error kick, torque saturation, slow integral tail ~0.6 s).
    m = run(ROBOT_PID_GAINS, target=0.5, duration=4.0).metrics()
    assert m["overshoot_pct"] < 15
    assert m["settling_time_s"] < 1.5
    assert m["steady_state_error_rad"] < 5e-4


def test_simulation_is_deterministic_and_shapes_consistent():
    a = run(DEFAULT_PID_GAINS, disturbance=LOAD, duration=1.0)
    b = run(DEFAULT_PID_GAINS, disturbance=LOAD, duration=1.0)
    assert np.array_equal(a.position, b.position)
    n = len(a.t)
    assert n == 1001
    assert all(len(x) == n for x in (a.target, a.position, a.velocity, a.torque))
    assert np.all(np.abs(a.torque) <= 5.0 + 1e-12)


def test_simulate_rejects_bad_timing():
    with pytest.raises(ValueError):
        simulate(PIDController(1.0), JointPlant(), step_setpoint(1.0), duration=0.0)


def test_joint_position_controller_tracks_both_joints():
    lim = JointLimits(-math.pi, math.pi)
    jc = JointPositionController.default(lim, lim)
    jc.reset((0.0, 0.0))
    for _ in range(4000):  # 4 s of raw step targets at 1 kHz
        jc.step((0.5, -0.7))
    assert jc.positions == pytest.approx((0.5, -0.7), abs=1e-3)
    assert jc.time == pytest.approx(4.0)
