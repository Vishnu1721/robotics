"""Chapter 1: arm model, forward kinematics, inverse kinematics (units: rad, m)."""

import math

import numpy as np
import pytest

from practice.chapter1 import (
    JointLimitError,
    JointLimits,
    TwoLinkArm,
    UnreachableTargetError,
    closest_reachable_point,
    solve_ik,
    wrap_angle,
)

L1, L2 = 0.30, 0.25


@pytest.fixture
def arm() -> TwoLinkArm:
    return TwoLinkArm(l1=L1, l2=L2)


# ------------------------------------------------------------------ arm / FK
@pytest.mark.parametrize(
    ("q", "expected"),
    [
        ((0.0, 0.0), (L1 + L2, 0.0)),
        ((math.pi / 2, 0.0), (0.0, L1 + L2)),
        ((0.0, math.pi / 2), (L1, L2)),
        ((math.pi / 2, -math.pi / 2), (L2, L1)),
        ((math.pi, 0.0), (-(L1 + L2), 0.0)),
    ],
)
def test_forward_kinematics_known_poses(arm, q, expected):
    _, ee = arm.forward_kinematics(*q)
    assert ee == pytest.approx(expected, abs=1e-12)


def test_forward_kinematics_elbow_position(arm):
    elbow, _ = arm.forward_kinematics(math.pi / 3, 0.7)
    assert elbow == pytest.approx((L1 * math.cos(math.pi / 3), L1 * math.sin(math.pi / 3)))
    assert math.hypot(*elbow) == pytest.approx(L1)


def test_adjustable_angles_and_degree_helper(arm):
    arm.set_angles(0.5, -1.0)
    assert arm.angles == (0.5, -1.0)
    arm.set_angles_deg(90, 45)
    assert arm.angles == pytest.approx((math.pi / 2, math.pi / 4))  # stored in rad
    assert arm.end_effector() == pytest.approx(arm.forward_kinematics(math.pi / 2, math.pi / 4)[1])


def test_joint_limits_enforced(arm):
    with pytest.raises(JointLimitError):
        arm.set_angles(0.0, 3.0)  # elbow limit is ±2.8 rad
    assert arm.angles == (0.0, 0.0)  # unchanged after rejected command


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_non_finite_angles_rejected(arm, bad):
    with pytest.raises(ValueError):
        arm.set_angles(bad, 0.0)


def test_invalid_arm_parameters():
    with pytest.raises(ValueError):
        TwoLinkArm(l1=0.0)
    with pytest.raises(ValueError):
        JointLimits(1.0, -1.0)


def test_jacobian_matches_finite_differences(arm):
    q = np.array([0.4, 1.1])
    jac = arm.jacobian(*q)
    h = 1e-7
    num = np.zeros((2, 2))
    for j in range(2):
        dq = np.zeros(2)
        dq[j] = h
        p_plus = np.array(arm.forward_kinematics(*(q + dq))[1])
        p_minus = np.array(arm.forward_kinematics(*(q - dq))[1])
        num[:, j] = (p_plus - p_minus) / (2 * h)
    assert jac == pytest.approx(num, abs=1e-6)


@pytest.mark.parametrize("a", [0.0, 1.0, -1.0, math.pi, -math.pi, 7.0, -7.0, 100.0])
def test_wrap_angle_range(a):
    w = wrap_angle(a)
    assert -math.pi < w <= math.pi
    assert math.cos(w) == pytest.approx(math.cos(a))
    assert math.sin(w) == pytest.approx(math.sin(a), abs=1e-9)


# ----------------------------------------------------------------------- IK
@pytest.mark.parametrize("prefer", ["down", "up"])
def test_ik_round_trip_random_reachable_targets(arm, prefer):
    rng = np.random.default_rng(0)
    for _ in range(200):
        r = rng.uniform(arm.reach_min + 1e-3, arm.reach_max - 1e-3)
        th = rng.uniform(-math.pi, math.pi)
        x, y = r * math.cos(th), r * math.sin(th)
        res = solve_ik(arm, x, y, prefer=prefer)
        assert res.reachable
        assert res.branch == prefer
        assert arm.forward_kinematics(*res.angles)[1] == pytest.approx((x, y), abs=1e-9)
        assert res.error < 1e-9


def test_ik_branches_are_mirror_solutions(arm):
    down = solve_ik(arm, 0.3, 0.2, prefer="down")
    up = solve_ik(arm, 0.3, 0.2, prefer="up")
    assert down.elbow > 0 > up.elbow
    assert down.elbow == pytest.approx(-up.elbow)


def test_ik_workspace_boundary_full_stretch(arm):
    res = solve_ik(arm, 0.0, arm.reach_max)
    assert res.reachable
    assert res.angles == pytest.approx((math.pi / 2, 0.0), abs=1e-9)


@pytest.mark.parametrize(
    ("target", "why"),
    [
        ((1.0, 1.0), "beyond max reach"),
        ((0.6, 0.0), "beyond max reach"),
        ((0.01, 0.0), "inside min reach"),
    ],
)
def test_ik_unreachable_strict_raises(arm, target, why):
    with pytest.raises(UnreachableTargetError, match=why) as exc:
        solve_ik(arm, *target)
    assert exc.value.target == target
    cx, cy = exc.value.closest
    assert arm.reach_min - 1e-12 <= math.hypot(cx, cy) <= arm.reach_max + 1e-12


def test_ik_unreachable_non_strict_returns_closest_point(arm):
    res = solve_ik(arm, 1.0, 0.0, strict=False)
    assert not res.reachable
    assert res.achieved == pytest.approx((arm.reach_max, 0.0), abs=1e-9)
    assert res.error == pytest.approx(1.0 - arm.reach_max, abs=1e-9)


def test_ik_target_at_origin_non_strict(arm):
    res = solve_ik(arm, 0.0, 0.0, strict=False)
    assert not res.reachable
    assert math.hypot(*res.achieved) == pytest.approx(arm.reach_min, abs=1e-9)


def test_workspace_radii_account_for_elbow_limits(arm):
    # default elbow limits ±2.8 rad: cannot fold fully, so inner radius > |l1 - l2|
    expected_min = math.sqrt(L1**2 + L2**2 + 2 * L1 * L2 * math.cos(2.8))
    assert arm.reach_min == pytest.approx(expected_min)
    assert arm.reach_min > abs(L1 - L2)
    assert arm.reach_max == pytest.approx(L1 + L2)
    full = TwoLinkArm(l1=L1, l2=L2, elbow_limits=JointLimits(-math.pi, math.pi))
    assert full.reach_min == pytest.approx(abs(L1 - L2))
    # can't straighten; must start inside its own limits
    bent = TwoLinkArm(l1=L1, l2=L2, elbow_limits=JointLimits(0.5, 2.0), elbow=1.0)
    assert bent.reach_max == pytest.approx(math.sqrt(L1**2 + L2**2 + 2 * L1 * L2 * math.cos(0.5)))


def test_target_between_fold_radius_and_elbow_limited_radius(arm):
    r = 0.08  # m: > |l1-l2| = 0.05 but < elbow-limited reach_min ≈ 0.106
    with pytest.raises(UnreachableTargetError, match="inside min reach"):
        solve_ik(arm, r, 0.0)
    full = TwoLinkArm(l1=L1, l2=L2, elbow_limits=JointLimits(-math.pi, math.pi))
    assert solve_ik(full, r, 0.0).reachable


def test_closest_reachable_point_is_radial_projection(arm):
    assert closest_reachable_point(arm, 3.0, 4.0) == pytest.approx((0.33, 0.44))
    assert closest_reachable_point(arm, 0.2, 0.1) == pytest.approx((0.2, 0.1))  # already inside


def test_ik_falls_back_to_other_branch_when_preferred_violates_limits():
    arm = TwoLinkArm(l1=L1, l2=L2, elbow_limits=JointLimits(-2.8, 0.0))  # elbow may only bend "up"
    res = solve_ik(arm, 0.3, 0.2, prefer="down")
    assert res.branch == "up"
    assert res.reachable


def test_ik_reachable_geometrically_but_violates_limits():
    arm = TwoLinkArm(l1=L1, l2=L2, shoulder_limits=JointLimits(-0.1, 0.1))
    with pytest.raises(UnreachableTargetError, match="joint limits"):
        solve_ik(arm, -0.3, 0.2)
    res = solve_ik(arm, -0.3, 0.2, strict=False)
    assert not res.reachable
    assert arm.within_limits(*res.angles)


def test_ik_rejects_non_finite_target(arm):
    with pytest.raises(ValueError):
        solve_ik(arm, math.nan, 0.1)
