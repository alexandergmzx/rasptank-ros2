"""Offline tests for the twist->tracks mixing. No robot, no ROS graph.

Each test names the hazard: a wrong sign here is a robot lunging the wrong
way on hardware day, discovered with tracks ON A BENCH because these tests
pinned the intended semantics first.
"""
import math

import pytest

from rasptank_base.drive import DriveConfig, mix

CFG = DriveConfig()


# ------------------------------------------------------------------ sign matrix

def test_pure_forward_drives_both_tracks_forward():
    c = mix(0.2, 0.0, 0.0, CFG)
    assert c.left > 0 and c.right > 0
    assert c.left == pytest.approx(c.right), 'straight means symmetric'


def test_pure_reverse_drives_both_tracks_backward():
    c = mix(-0.1, 0.0, 0.0, CFG)
    assert c.left < 0 and c.right < 0


def test_positive_wz_is_ccw_left_turn():
    # REP-103: +z yaw is CCW viewed from above -> RIGHT track speeds up.
    # [provisional until hardware] — but the SOFTWARE convention is pinned here.
    c = mix(0.2, 0.0, 1.0, CFG)
    assert c.right > c.left


def test_pivot_ccw_spins_tracks_opposite():
    c = mix(0.0, 0.0, 1.0, CFG)
    assert c.right > 0 > c.left
    assert c.right == pytest.approx(-c.left)


def test_pivot_cw_mirrors():
    c = mix(0.0, 0.0, -1.0, CFG)
    assert c.left > 0 > c.right


# ------------------------------------------------------------------- clamping

def test_overspeed_clamps_to_full_effort():
    # The governor caps at max_speed already; the bridge must survive it lying.
    c = mix(10 * CFG.max_speed, 0.0, 0.0, CFG)
    assert c.left == 1.0 and c.right == 1.0


def test_overyaw_clamps():
    c = mix(0.0, 0.0, 100.0, CFG)
    assert c.right == 1.0 and c.left == -1.0


def test_combined_saturation_stays_in_bounds():
    c = mix(CFG.max_speed, 0.0, CFG.max_yaw, CFG)
    assert -1.0 <= c.left <= 1.0 and -1.0 <= c.right <= 1.0


def test_at_cap_forward_is_full_effort():
    c = mix(CFG.max_speed, 0.0, 0.0, CFG)
    assert c.left == pytest.approx(1.0) and c.right == pytest.approx(1.0)


# ------------------------------------------------------------------ fail closed

def test_nan_zeroes_everything():
    for bad in (float('nan'), float('inf'), -float('inf')):
        c = mix(bad, 0.0, 0.0, CFG)
        assert c.left == 0.0 and c.right == 0.0 and c.fault


def test_nan_yaw_zeroes_everything():
    c = mix(0.1, 0.0, float('nan'), CFG)
    assert c.left == 0.0 and c.right == 0.0 and c.fault


# ---------------------------------------------------------------- lateral drop

def test_lateral_is_dropped_and_flagged():
    c = mix(0.2, 0.5, 0.0, CFG)
    straight = mix(0.2, 0.0, 0.0, CFG)
    assert c.dropped_lateral
    assert c.left == straight.left and c.right == straight.right, \
        'vy must not leak into track efforts'


def test_no_lateral_no_flag():
    assert not mix(0.2, 0.0, 0.0, CFG).dropped_lateral


# --------------------------------------------------------------- trim + invert

def test_trim_scales_one_side():
    cfg = DriveConfig(trim_left=0.9)
    c = mix(0.2, 0.0, 0.0, cfg)
    assert c.left == pytest.approx(0.9 * c.right / cfg.trim_right)


def test_invert_flips_only_its_side():
    cfg = DriveConfig(invert_left=True)
    c = mix(0.2, 0.0, 0.0, cfg)
    assert c.left < 0 < c.right, \
        'invert_left absorbs a backwards-wired motor without touching right'


# ------------------------------------------------------------------- deadband

def test_min_effort_boosts_tiny_commands():
    cfg = DriveConfig(min_effort=0.3)
    c = mix(0.01, 0.0, 0.0, cfg)
    assert c.left == pytest.approx(0.3) and c.right == pytest.approx(0.3)


def test_min_effort_preserves_sign():
    cfg = DriveConfig(min_effort=0.3)
    c = mix(-0.01, 0.0, 0.0, cfg)
    assert c.left == pytest.approx(-0.3)


def test_min_effort_leaves_zero_at_zero():
    cfg = DriveConfig(min_effort=0.3)
    c = mix(0.0, 0.0, 0.0, cfg)
    assert c.left == 0.0 and c.right == 0.0, \
        'a stiction floor must never turn "stop" into creep'
