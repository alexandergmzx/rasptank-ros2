"""MPU6050 driver + node tests, all on the scripted I2C mock. No hardware.

What these can and cannot prove: they pin the driver's register protocol,
scale math, bias capture, covariance honesty and fault behavior — against the
DATASHEET's numbers. Whether the physical sensor agrees is P0's job; the
node stays [implemented, UNVERIFIED on hardware] no matter how green this is.
"""
import math
import os

import pytest

os.environ.setdefault('ROS_DOMAIN_ID', '74')
os.environ.setdefault('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')

from rasptank_sensors.i2c_bus import ScriptedI2cBus  # noqa: E402
from rasptank_sensors.mpu6050 import (ACCEL_SCALE, ACCEL_XOUT_H, CONFIG,
                                      GYRO_CONFIG, GYRO_SCALE, I2C_ADDR,
                                      PWR_MGMT_1, SMPLRT_DIV, WHO_AM_I,
                                      ImuSample, Mpu6050, Mpu6050Error,
                                      gyro_stats, moved_during_capture,
                                      sample_rate_divider,
                                      scripted_stationary_bus)


# ------------------------------------------------------------------ rate math

def test_divider_hits_exact_rates():
    assert sample_rate_divider(100.0) == (9, 100.0)
    assert sample_rate_divider(50.0) == (19, 50.0)


def test_divider_reports_achievable_rate_not_requested():
    div, achieved = sample_rate_divider(75.0)
    assert div == 12
    assert achieved == pytest.approx(1000.0 / 13)     # 76.9 Hz, NOT 75
    assert achieved != 75.0, \
        'a loop timed to the requested rate would double-serve stale samples'


def test_divider_rejects_impossible_rates():
    for bad in (0.0, 3.0, 1500.0):
        with pytest.raises(Mpu6050Error):
            sample_rate_divider(bad)


# --------------------------------------------------------------- driver proto

def test_open_checks_who_am_i_first_and_configures():
    bus = scripted_stationary_bus()
    dev = Mpu6050(bus)
    achieved = dev.open(100.0)
    assert achieved == 100.0
    written = [(reg, val) for _addr, reg, val in bus.writes]
    assert (PWR_MGMT_1, 0x01) in written, 'must wake from sleep explicitly'
    assert (SMPLRT_DIV, 9) in written
    assert any(reg == CONFIG for reg, _ in written), 'DLPF must be explicit'
    assert (GYRO_CONFIG, 0x00) in written, '±250 dps must be set, not assumed'


def test_wrong_who_am_i_is_fatal_not_a_warning():
    bus = ScriptedI2cBus(regs={(I2C_ADDR, WHO_AM_I): 0x71})   # an MPU9250
    with pytest.raises(Mpu6050Error, match='WHO_AM_I'):
        Mpu6050(bus).open(100.0)
    assert bus.writes == [], 'no config may be written to an unidentified chip'


def test_absent_device_raises_oserror():
    with pytest.raises(OSError):
        Mpu6050(ScriptedI2cBus()).open(100.0)         # nothing at the address


def test_scale_conversion_datasheet_anchors():
    # 131 LSB = 1 deg/s at ±250 dps; 16384 LSB = 1 g at ±2 g [vendor datasheet].
    bus = scripted_stationary_bus(gyro_bias_lsb=(131, 0, 0), noise_lsb=0)
    dev = Mpu6050(bus)
    dev.open(100.0)
    s = dev.read_sample()
    assert s.gx == pytest.approx(math.radians(1.0))
    assert s.gy == 0.0 and s.gz == 0.0
    assert s.az == pytest.approx(9.80665)
    assert s.ax == 0.0 and s.ay == 0.0


def test_negative_readings_decode_twos_complement():
    bus = scripted_stationary_bus(gyro_bias_lsb=(-131, 0, 0), noise_lsb=0)
    dev = Mpu6050(bus)
    dev.open(100.0)
    assert dev.read_sample().gx == pytest.approx(-math.radians(1.0))


# ---------------------------------------------------------------- bias capture

def _samples(gz_values):
    return [ImuSample(0, 0, 9.8, 0.0, 0.0, g) for g in gz_values]


def test_bias_is_the_mean():
    means, stds = gyro_stats(_samples([0.01, 0.02, 0.03]))
    assert means[2] == pytest.approx(0.02)
    assert stds[2] == pytest.approx(math.sqrt(2.0 / 3.0) * 0.01)


def test_still_capture_passes_motion_check():
    _, stds = gyro_stats(_samples([0.0101, 0.0099, 0.0100, 0.0100]))
    assert not moved_during_capture(stds, threshold=0.02)


def test_rotation_during_capture_is_detected():
    # A slow hand-turn: gz ramps — std blows past any sane threshold.
    _, stds = gyro_stats(_samples([0.0, 0.1, 0.2, 0.3]))
    assert moved_during_capture(stds, threshold=0.02)


def test_empty_capture_is_an_error():
    with pytest.raises(Mpu6050Error):
        gyro_stats([])


# ------------------------------------------------------------------ node level

@pytest.fixture(scope='module')
def ros():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.shutdown()


def _make_node(ros, bus=None, **params):
    from rclpy.parameter import Parameter
    from rasptank_sensors.mpu6050_node import Mpu6050Node
    defaults = {'bias_capture_s': 0.05}
    defaults.update(params)
    overrides = [Parameter(k, value=v) for k, v in defaults.items()]
    return Mpu6050Node(bus=bus if bus is not None else scripted_stationary_bus(),
                       parameter_overrides=overrides)


def test_node_publishes_bias_corrected_rates_and_honest_covariance(ros):
    node = _make_node(ros)
    try:
        msgs = []
        node.pub = type('P', (), {'publish': staticmethod(msgs.append)})()
        node._tick()
        assert len(msgs) == 1
        m = msgs[0]
        assert m.orientation_covariance[0] == -1.0, \
            'D-06: a 6-axis IMU claiming orientation would be fused as heading'
        # Bias-corrected: scripted bias is (12,-7,4) LSB; residual is noise-sized.
        for v in (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z):
            assert abs(v) < 10 * 3 * GYRO_SCALE
        # Gravity must NOT be calibrated away.
        assert m.linear_acceleration.z == pytest.approx(9.80665, abs=0.02)
        # Covariance diagonals carry the CAPTURED variance, not zeros-by-default.
        assert m.angular_velocity_covariance[0] > 0.0
        assert m.linear_acceleration_covariance[0] > 0.0
        assert m.header.frame_id == 'imu_frame'
    finally:
        node.destroy_node()


def test_node_runs_at_achieved_rate(ros):
    node = _make_node(ros, rate_hz=75.0)
    try:
        assert node.achieved_hz == pytest.approx(1000.0 / 13)
    finally:
        node.destroy_node()


def test_node_refuses_wrong_chip(ros):
    bus = ScriptedI2cBus(regs={(I2C_ADDR, WHO_AM_I): 0x70})
    with pytest.raises(Mpu6050Error, match='WHO_AM_I'):
        _make_node(ros, bus=bus)


def test_node_refuses_to_capture_bias_while_moving(ros):
    # Ramping gyro X: the robot is turning during capture.
    ramp = {'n': 0}

    def block(addr, reg, length):
        ramp['n'] += 400          # +0.053 rad/s per sample — an unmistakable turn
        v = ramp['n']
        return [0, 0, 0, 0, 0x40, 0, 0, 0,
                (v >> 8) & 0xFF, v & 0xFF, 0, 0, 0, 0]

    bus = ScriptedI2cBus(regs={(I2C_ADDR, WHO_AM_I): 0x68}, block_source=block)
    with pytest.raises(Mpu6050Error, match='moved'):
        _make_node(ros, bus=bus)


def test_node_exits_after_consecutive_bus_errors(ros):
    node = _make_node(ros, max_bus_errors=3)
    try:
        node.pub = type('P', (), {'publish': staticmethod(lambda m: None)})()
        node.dev.bus.fail_after = node.dev.bus.ops    # every later op fails
        node._tick()
        node._tick()
        with pytest.raises(SystemExit):
            node._tick()
    finally:
        node.destroy_node()


def test_node_recovers_from_transient_bus_error(ros):
    node = _make_node(ros, max_bus_errors=3)
    try:
        msgs = []
        node.pub = type('P', (), {'publish': staticmethod(msgs.append)})()
        real_read = node.dev.bus.block_source
        node.dev.bus.block_source = None
        node.dev.bus.regs.pop((I2C_ADDR, ACCEL_XOUT_H), None)
        node._tick()                                   # one failure
        assert node.bus_errors == 1 and not msgs
        node.dev.bus.block_source = real_read
        node._tick()                                   # recovery
        assert node.bus_errors == 0 and len(msgs) == 1
    finally:
        node.destroy_node()


def test_health_reports_counters_and_variance(ros):
    node = _make_node(ros)
    try:
        node.pub = type('P', (), {'publish': staticmethod(lambda m: None)})()
        health = []
        node.pub_health = type('P', (), {'publish': staticmethod(health.append)})()
        for _ in range(16):
            node._tick()
        node._tick_health()
        data = list(health[0].data)
        assert data[0] == 16.0            # samples published
        assert data[1] == 0.0             # bus errors
        assert all(v >= 0.0 for v in data[2:5])
    finally:
        node.destroy_node()


def test_stuck_channel_shows_zero_variance(ros):
    # The MicroROS dead-gyro lesson: a channel stuck at exactly 0.0 must be
    # VISIBLE. The health topic's variance is the evidence P0's check reads.
    bus = scripted_stationary_bus(gyro_bias_lsb=(0, 0, 0), noise_lsb=0)
    node = _make_node(ros, bus=bus)
    try:
        node.pub = type('P', (), {'publish': staticmethod(lambda m: None)})()
        health = []
        node.pub_health = type('P', (), {'publish': staticmethod(health.append)})()
        for _ in range(16):
            node._tick()
        node._tick_health()
        assert list(health[0].data)[2:5] == [0.0, 0.0, 0.0], \
            'a dead gyro reads as "not rotating" — variance zero is the tell'
    finally:
        node.destroy_node()
