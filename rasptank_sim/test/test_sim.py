"""Tests for the simulated RaspTank hardware layer.

The bar, inherited from the yahboomcar_sim suite: not "does it move
plausibly" but "does it reproduce the properties the architecture DECIDED"
— no odometry, latching-conservative motor layer, tracks that cannot
strafe, occlusion sectors that default to nothing because OI-02 is
unmeasured.
"""
import math

import numpy as np
import pytest

from rasptank_sim.arena import (C1_RANGE_MAX, apply_occluders, default_arena,
                                parse_sectors, raycast, segments_room)
from rasptank_sim.physics import (TrackState, apply_command, imu_sample, step,
                                  walk_bias)


# ------------------------------------------------------------------- geometry
def test_scan_from_centre_of_square_room_sees_four_walls():
    r = raycast((0.0, 0.0), 0.0, segments_room(4.0, 4.0))
    assert np.isfinite(r).all()          # 12 m range: every wall of a 4x4 room
    assert r.min() == pytest.approx(2.0, abs=0.02)
    assert r.max() == pytest.approx(math.hypot(2, 2), abs=0.05)


def test_scan_rotates_with_the_robot_not_with_the_world():
    segs = default_arena()
    a = raycast((0.5, 0.3), 0.0, segs)
    b = raycast((0.5, 0.3), math.pi / 2, segs)
    assert sorted(a[np.isfinite(a)])[:20] == pytest.approx(
        sorted(b[np.isfinite(b)])[:20], abs=0.05)


def test_beams_that_hit_nothing_are_inf_not_range_max():
    """range_max instead of inf would invent a 12 m cylindrical wall a scan
    matcher would happily lock onto."""
    r = raycast((0.0, 0.0), 0.0, segments_room(30.0, 30.0))
    assert np.isinf(r).all()
    assert not (r == C1_RANGE_MAX).any()


# ------------------------------------------------------------------ occlusion
def test_occlusion_defaults_are_empty_because_unmeasured():
    """OI-02: the posts' angles are not measured. An invented default sector
    would be a number without provenance wearing code's clothes."""
    assert parse_sectors([]) == []


def test_occlusion_raw_sees_the_post_filtered_removes_it():
    n = 360
    ranges = np.full(n, 5.0)
    sectors = [(10.0, 20.0, 0.12)]           # a post dead in a 10-degree sector
    raw = apply_occluders(ranges, sectors, 'raw')
    filt = apply_occluders(ranges, sectors, 'filtered')
    mask = np.zeros(n, bool)
    angles = -180.0 + np.arange(n) * 1.0
    mask[(angles >= 10.0) & (angles <= 20.0)] = True
    assert raw[mask] == pytest.approx(0.12)              # C1 sees the post
    assert np.isinf(filt[mask]).all()                    # chain removes it
    assert (raw[~mask] == 5.0).all() and (filt[~mask] == 5.0).all()


def test_occlusion_sector_may_wrap_the_seam():
    n = 360
    ranges = np.full(n, 5.0)
    out = apply_occluders(ranges, [(170.0, -170.0, 0.2)], 'filtered')
    angles = -180.0 + np.arange(n) * 1.0
    wrapped = (angles >= 170.0) | (angles <= -170.0)
    assert np.isinf(out[wrapped]).all()
    assert (out[~wrapped] == 5.0).all()


def test_malformed_sector_list_is_an_error_not_a_truncation():
    with pytest.raises(ValueError):
        parse_sectors([10.0, 20.0])          # not a multiple of 3


# -------------------------------------------------------------------- physics
def test_no_odometry_state_exists():
    """D-05: no encoders, no odometry — a state field for what wheels believe
    would be modelling a sensor the robot does not have."""
    s = TrackState()
    assert not any(f.startswith('odom') for f in vars(s))


def test_slip_attenuates_the_body_not_the_command():
    s = TrackState()
    s2, ex, _ = step(s, 0.4, 0.0, dt=1.0, slip=0.75)
    assert ex == 0.4                              # executed (commanded) rate
    assert s2.x == pytest.approx(0.1)             # body moved a quarter of it


def test_tracks_cannot_strafe_vy_is_dropped_not_scaled():
    vx, wz = apply_command(0.1, 0.9, 0.0)
    assert (vx, wz) == (0.1, 0.0)


def test_command_caps_bind():
    vx, wz = apply_command(9.0, 0.0, -9.0, max_speed=0.5, max_yaw=2.0)
    assert (vx, wz) == (0.5, -2.0)


# ------------------------------------------------------------------------ IMU
def test_imu_gyro_carries_the_bias_raw():
    """D-06: downstream owns bias handling; the sim must not pre-subtract."""
    rng = np.random.default_rng(0)
    gz, _, _, _ = imu_sample(rng, wz_body=0.0, bias=0.05, gyro_noise=0.0)
    assert gz == pytest.approx(0.05)


def test_imu_witnesses_the_body_rate_not_the_track_rate():
    rng = np.random.default_rng(0)
    # Caller applies slip before passing wz_body — the node does this.
    gz, _, _, _ = imu_sample(rng, wz_body=1.0 * (1.0 - 1.0), bias=0.0,
                             gyro_noise=0.0)
    assert gz == 0.0        # tracks spinning in place; the chassis is still


def test_bias_walk_is_off_by_default():
    rng = np.random.default_rng(0)
    assert walk_bias(rng, 0.02, 0.0, 0.01) == 0.02
