"""mpu6050_node — STUB, design only. Runs on the Pi.

Custom ~60-line smbus2 driver for the MPU6050 @ I2C 0x68 (bus 1, shared with
PCA9685 @0x40 and OLED @0x3C — no address conflict [verified from kit docs]).
Community MPU6050 ROS 2 drivers were REJECTED — unmaintained / unverified on
Jazzy (docs/rejected-alternatives.md R-03); at ~60 lines, owning the driver is
cheaper than auditing someone else's.

    pub  <ns>/imu   sensor_msgs/Imu   50–100 Hz, BEST_EFFORT (sensor QoS)

Design (decision D-06 — mirrors the MicroROS IMU-role decision):
- Publishes angular_velocity + linear_acceleration ONLY.
  orientation_covariance[0] = -1 ("no orientation"): a 6-axis IMU with no
  magnetometer has no absolute heading, and integrated yaw is drift wearing
  the clothes of a fix. The IMU's role downstream is rate smoothing between
  scan-match corrections and yaw rate into the EKF — NEVER a heading source.
- Stationary gyro-bias capture per session: on startup, N seconds [estimate,
  tune at P0] of samples while the robot must be still; refuse to start (exit
  nonzero, loudly) if variance during capture says the robot moved. Bias is
  subtracted from every subsequent sample and logged with its magnitude.
- WHO_AM_I check at open; wrong answer = exit nonzero, not a warning.
- frame_id: <prefix>imu_frame — but the static transform for that frame is NOT
  published until OI-01 (mount rigidity + axis orientation) is resolved.
- The MicroROS gyro taught that a channel stuck at exactly 0.000000 reads as
  "not rotating" and gets fused with confidence. Port that lesson: a
  sensor_health-style stuck-channel check belongs in P0's gate, and this node
  should expose enough (raw sample counter, per-axis variance in a diag topic)
  to make it possible.

Parameters (planned): rate_hz [50–100], bias_capture_s, i2c_bus, i2c_addr.
"""


def main() -> None:
    raise SystemExit(
        'rasptank_sensors.mpu6050_node is a stub — not implemented. '
        'See the module docstring for the full design; gate is research-plan P0.')
