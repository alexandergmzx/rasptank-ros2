"""Tracked skid-steer motion for the simulated RaspTank, and its IMU.

ROS-free, so every claim about the motion model is testable without a graph.
Approach ported from yahboomcar_sim.physics (same maintainer, MIT), with the
differences the fleet architecture dictates:

  NO ODOMETRY STATE AT ALL. The Yahboom model tracks what the encoders
  believe alongside the truth; the RaspTank HAS NO ENCODERS (D-05), so there
  is nothing to model believing. The sim exposes ground truth on a debug
  topic and nothing else — the ground station's scan matcher is the odometry
  source in sim exactly as in reality.

  TRACKS, NOT WHEELS. Kinematically both reduce to (v, wz) here; the
  difference that matters is provenance: NOTHING about this chassis is
  measured yet. Where the Yahboom model wrote "measured" its numbers, every
  cap and noise figure here is [estimate] and says so. `slip` is retained as
  a parameter because skid-steer YAW IS slip by construction — a tracked
  vehicle turns by sliding its tracks — so odometry-lies-vs-lidar scenarios
  matter at least as much as on wheels.

  COMMAND LATCHING, MODELLED DELIBERATELY. The real motor layer is
  first-party (rasptank_base.motor_bridge, a stub until hardware) and COULD
  carry its own watchdog; until P0 measures one existing, the sim models the
  conservative case — a commanded speed held forever — which is what makes
  the failsafe suite meaningful now. If motor_bridge gains a watchdog, model
  it HERE the day it is measured, not before.

  MPU6050, NOT ICM-42670-P. The Yahboom sim's gravity (9.799) and accel
  noise (0.013) were measured from that robot's bags. No RaspTank bag
  exists, so: gravity 9.81 [estimate], accel noise 0.02 [estimate], gyro
  bias + optional random-walk drift [estimate — the MPU6050 is known for
  turn-on bias, magnitude unmeasured on this unit]. The gyro gets Gaussian
  noise here (unlike the Yahboom sim, whose real gyro measurably reads
  exactly 0.000 at rest — that was ITS truth, not this sensor's; ours is
  unknown until P0's stationary capture).
"""
import math
from dataclasses import dataclass


@dataclass
class TrackState:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    # No odom_* fields: no encoders exist to believe anything (D-05).


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def step(state, vx, wz, dt, slip=0.0):
    """Advance one tick of true pose. Returns (new_state, executed_vx, executed_wz).

    `slip` in [0, 1] attenuates commanded motion into actual body motion —
    tracks spinning against a slick floor. The executed (commanded) values
    are returned separately because the IMU witnesses the BODY, so it sees
    the attenuated rate, while a hypothetical encoder would see the full
    one; with no encoders, the executed values only feed the IMU model and
    ground truth twist.
    """
    s = TrackState(state.x, state.y, state.yaw)
    real_vx = vx * (1.0 - slip)
    real_wz = wz * (1.0 - slip)
    s.x += real_vx * math.cos(s.yaw) * dt
    s.y += real_vx * math.sin(s.yaw) * dt
    s.yaw = wrap(s.yaw + real_wz * dt)
    return s, vx, wz


# Acceptance caps of the simulated motor layer. [estimate] — NOTHING measured:
# the RaspTank has never driven under this stack. Values chosen at the
# governor's own priors so the sim cannot outrun the safety envelope the
# governor believes in; replace with P0/P2 measurements.
MOTOR_MAX_SPEED = 0.5    # m/s [estimate]
MOTOR_MAX_YAW = 2.0      # rad/s [estimate]


def apply_command(vx, vy, wz, max_speed=MOTOR_MAX_SPEED, max_yaw=MOTOR_MAX_YAW):
    """What the (simulated) motor layer does with a Twist.

    vy is DISCARDED: tracks cannot strafe. Not attenuated — dropped, the same
    modelling decision the Yahboom sim measured its way to for its
    differential chassis.
    """
    del vy
    vx = max(-max_speed, min(max_speed, vx))
    wz = max(-max_yaw, min(max_yaw, wz))
    return vx, wz


# --- IMU model, all [estimate] until P0 ------------------------------------
GRAVITY = 9.81           # [estimate]: no bag of this IMU exists; 9.799 was the
#                          YAHBOOM sensor's measured value, not a constant of
#                          physics classrooms owe us. P0's stationary capture
#                          replaces this.
ACCEL_NOISE = 0.02       # m/s^2 1-sigma [estimate]
GYRO_NOISE = 0.005       # rad/s 1-sigma [estimate]
GYRO_BIAS = 0.02         # rad/s initial bias [estimate — MPU6050 turn-on bias
#                          is the reason mpu6050_node does a stationary
#                          capture per session; the sim gives the EKF the same
#                          problem to digest]


def imu_sample(rng, wz_body, bias, gyro_noise=GYRO_NOISE,
               accel_noise=ACCEL_NOISE, gravity=GRAVITY):
    """One IMU reading: (gyro_z, accel_x, accel_y, accel_z).

    `wz_body` is the BODY's yaw rate (slip already applied by the caller):
    an IMU straps to the chassis, not the tracks. `bias` is added raw — the
    consumer contract (D-06) says downstream must treat gyro yaw as rate
    only and handle bias, so the sim must not helpfully pre-subtract it.
    """
    return (
        wz_body + bias + float(rng.normal(0.0, gyro_noise)),
        float(rng.normal(0.0, accel_noise)),
        float(rng.normal(0.0, accel_noise)),
        float(rng.normal(gravity, accel_noise)),
    )


def walk_bias(rng, bias, drift_per_sqrt_s, dt):
    """Random-walk the gyro bias: bias' = bias + N(0, drift * sqrt(dt)).

    drift_per_sqrt_s = 0 (the default) keeps the bias constant — the honest
    minimum. A nonzero value exercises the EKF's tolerance of a slowly
    wandering rate offset, which is the failure mode a per-session bias
    capture cannot remove.
    """
    if drift_per_sqrt_s <= 0.0:
        return bias
    return bias + float(rng.normal(0.0, drift_per_sqrt_s * math.sqrt(dt)))
