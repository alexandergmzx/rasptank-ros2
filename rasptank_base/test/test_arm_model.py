"""Exhaustive tests for arm_model — every interlock clause, clamping,
unknown names, shaping, mimic expansion. Gate G8 re-proves the clauses
against ground truth in both backends; this suite proves the shared logic
they all run."""
import math

import pytest

from rasptank_base.arm_model import (
    ArmModel, CommandResult, JOINT_LIMITS, JOINT_ORDER,
    MIMIC_JOINT, RATE_MAX, TAU,
)


def settle(m, seconds=5.0, dt=0.02):
    for _ in range(int(seconds / dt)):
        m.step(dt)
    return m


# ---- clause 1: starts disabled, drops (never queues) ----------------
def test_starts_disabled():
    assert ArmModel().enabled is False


def test_command_while_disabled_is_dropped_not_queued():
    m = ArmModel()
    r = m.handle_command(['shoulder_joint'], [1.0])
    assert r == CommandResult(False, 'arm disabled (interlock)', ())
    settle(m)
    assert m.echo()[1][JOINT_ORDER.index('shoulder_joint')] == 0.0
    # clause 4: enabling later does NOT resurrect the dropped command
    m.handle_enable(True)
    settle(m)
    assert m.echo()[1][JOINT_ORDER.index('shoulder_joint')] == 0.0


def test_echo_keeps_broadcasting_held_pose_while_disabled():
    m = ArmModel(initial={'elbow_joint': 1.366})
    names, pos = m.echo()
    assert pos[names.index('elbow_joint')] == pytest.approx(1.366)


# ---- clause 2: enabled commands track --------------------------------
def test_enabled_command_tracks_to_target():
    m = ArmModel()
    m.handle_enable(True)
    r = m.handle_command(['shoulder_joint', 'arm_base_joint'], [0.5, -0.4])
    assert r.accepted and r.unknown_names == ()
    settle(m)
    names, pos = m.echo()
    assert pos[names.index('shoulder_joint')] == pytest.approx(0.5, abs=1e-3)
    assert pos[names.index('arm_base_joint')] == pytest.approx(-0.4, abs=1e-3)
    assert m.settled()


def test_partial_subset_leaves_other_joints_alone():
    m = ArmModel(initial={'elbow_joint': 1.0})
    m.handle_enable(True)
    m.handle_command(['arm_base_joint'], [0.3])
    settle(m)
    names, pos = m.echo()
    assert pos[names.index('elbow_joint')] == pytest.approx(1.0)


# ---- clause 3: disable mid-motion freezes ----------------------------
def test_disable_mid_motion_freezes_at_shaped_setpoint():
    m = ArmModel()
    m.handle_enable(True)
    m.handle_command(['shoulder_joint'], [1.2])
    m.step(0.05)                       # partway there
    partway = m.echo()[1][JOINT_ORDER.index('shoulder_joint')]
    assert 0.0 < partway < 1.2
    m.handle_enable(False)
    settle(m)                          # shaper keeps running; target frozen
    frozen = m.echo()[1][JOINT_ORDER.index('shoulder_joint')]
    assert frozen == pytest.approx(partway, abs=1e-6)


# ---- clause 4: re-enable without fresh command -> no motion ----------
def test_reenable_without_command_no_motion():
    m = ArmModel()
    m.handle_enable(True)
    m.handle_command(['shoulder_joint'], [1.2])
    m.step(0.05)
    m.handle_enable(False)
    held = m.echo()[1][JOINT_ORDER.index('shoulder_joint')]
    m.handle_enable(True)
    settle(m)
    assert m.echo()[1][JOINT_ORDER.index('shoulder_joint')] == pytest.approx(held, abs=1e-6)


# ---- validation ------------------------------------------------------
def test_unknown_names_reported_and_dropped():
    m = ArmModel()
    m.handle_enable(True)
    r = m.handle_command(['bogus_joint', 'elbow_joint'], [9.9, 0.5])
    assert r.accepted and r.unknown_names == ('bogus_joint',)
    settle(m)
    assert m.echo()[1][JOINT_ORDER.index('elbow_joint')] == pytest.approx(0.5, abs=1e-3)


def test_all_unknown_is_rejected():
    m = ArmModel()
    m.handle_enable(True)
    r = m.handle_command(['bogus'], [1.0])
    assert not r.accepted and r.unknown_names == ('bogus',)


def test_length_mismatch_rejected():
    m = ArmModel()
    m.handle_enable(True)
    assert not m.handle_command(['elbow_joint'], [0.1, 0.2]).accepted


def test_targets_clamped_to_vendor_limits():
    m = ArmModel()
    m.handle_enable(True)
    m.handle_command(list(JOINT_LIMITS), [99.0] * len(JOINT_LIMITS))
    settle(m, seconds=10.0)
    names, pos = m.echo()
    for n, (lo, hi) in JOINT_LIMITS.items():
        assert pos[names.index(n)] == pytest.approx(hi, abs=1e-3), n


def test_initial_pose_clamped():
    m = ArmModel(initial={'gripper_joint': -5.0})
    names, pos = m.echo()
    assert pos[names.index('gripper_joint')] == 0.0  # lower limit


# ---- shaping ---------------------------------------------------------
def test_rate_limit_bounds_slew():
    m = ArmModel()
    m.handle_enable(True)
    m.handle_command(['elbow_joint'], [1.366])
    dt = 0.01
    prev = 0.0
    for _ in range(200):
        pos = m.step(dt)['elbow_joint']
        assert abs(pos - prev) <= RATE_MAX * dt + 1e-12
        prev = pos


def test_first_order_lag_time_constant():
    m = ArmModel()
    m.handle_enable(True)
    m.handle_command(['arm_base_joint'], [0.1])   # small step: lag-dominated
    m.step(TAU)                                    # one tau in a single step
    got = m.echo()[1][JOINT_ORDER.index('arm_base_joint')]
    assert got == pytest.approx(0.1 * (1 - math.exp(-1)), rel=1e-6)


def test_zero_or_negative_dt_is_a_noop():
    m = ArmModel()
    m.handle_enable(True)
    m.handle_command(['elbow_joint'], [1.0])
    before = m.step(0.0)
    assert before == m.step(-1.0)


# ---- outputs ---------------------------------------------------------
def test_mimic_expanded_in_echo_only():
    m = ArmModel()
    m.handle_enable(True)
    m.handle_command(['gripper_joint'], [0.6])
    settle(m)
    names, pos = m.echo()
    assert names[-1] == MIMIC_JOINT
    assert pos[names.index(MIMIC_JOINT)] == pytest.approx(-pos[names.index('gripper_joint')])
    assert len(m.servo_target()) == len(JOINT_ORDER)  # no mimic on the seam


def test_mimic_is_not_commandable():
    m = ArmModel()
    m.handle_enable(True)
    r = m.handle_command([MIMIC_JOINT], [0.3])
    assert not r.accepted and r.unknown_names == (MIMIC_JOINT,)


def test_servo_target_canonical_order():
    m = ArmModel(initial={'shoulder_joint': 0.5})
    assert m.servo_target() == [0.0, 0.5, 0.0, 0.0, 0.0]
