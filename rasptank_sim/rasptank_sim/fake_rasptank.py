#!/usr/bin/env python3
"""A simulated RaspTank that stands in for the ONBOARD HARDWARE LAYER.

    ros2 run rasptank_sim fake_rasptank --ros-args -r __ns:=/robot2
    ros2 launch rasptank_sim sim_launch.py

THE POINT (ported from yahboomcar_sim, which proved it)
-------------------------------------------------------
This replaces the Pi's hardware-touching layer — lidar driver, filter chain,
IMU node, motor bridge — and NOTHING above it. The real rasptank_safety
governor and deadman, the real ground-station scan matcher, EKF and SLAM all
run against it completely unmodified. There is no simulation mode anywhere in
the stack; swapping in the robot is turning this process off and the Pi on.

CONTRACT (architecture.md §4, namespace-relative — run under /robot2):
    pub  scan            C1-shaped: beams/rate/range are parameters defaulting
                         to the datasheet numbers [vendor claim]; P0's
                         measured values replace the defaults, not the code
    pub  scan_filtered   scan minus the occlusion sectors — what the
                         laser_filters chain will emit on the real Pi
    pub  imu             MPU6050-shaped: raw gyro+accel, NO orientation
                         (orientation_covariance[0] = -1, D-06), bias +
                         optional drift
    sub  cmd_vel         the governed topic (the governor's output)
    pub  sim/ground_truth   NOT part of the contract — debug channel at
                         physics rate so tests can score against truth; also
                         the positive marker that identifies a simulator

NO ODOMETRY TOPIC EXISTS. The real robot has none (no encoders, D-05); the
ground-station scan matcher is the odometry source in sim exactly as in
reality. A sim that invented /odom here would validate a pipeline the robot
cannot run.

FAITHFUL TO THE AWKWARD PARTS
-----------------------------
  * BEST_EFFORT sensor QoS — the trap that silently starves a RELIABLE
    subscriber is reproduced, not smoothed (contract table §4).
  * COMMAND LATCHING: the simulated motor layer holds a commanded speed
    forever. The real motor_bridge is a stub whose watchdog behaviour is
    unmeasured; until P0 measures one, the conservative case is modelled,
    which is what makes tools/test_failsafe.py meaningful (see physics.py).
  * Occlusion sectors default EMPTY — OI-02 is unmeasured, and this file
    refuses to invent post angles. The mechanism exists so P1's
    scan_mask.yaml numbers can be mirrored straight in.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

from rasptank_sim.arena import (C1_BEAMS, C1_RANGE_MAX, C1_RANGE_MIN,
                                C1_SCAN_HZ, apply_occluders, default_arena,
                                parse_sectors, raycast)
from rasptank_sim.physics import (ACCEL_NOISE, GYRO_BIAS, GYRO_NOISE,
                                  MOTOR_MAX_SPEED, MOTOR_MAX_YAW, TrackState,
                                  apply_command, imu_sample, step, walk_bias)

PHYSICS_HZ = 100.0
IMU_HZ = 100.0        # design target 50-100 Hz (contract table); parameter below


class FakeRasptank(Node):
    def __init__(self):
        super().__init__('fake_rasptank')

        # --- C1 shape [vendor claim defaults; P0 replaces the VALUES] ---
        self.declare_parameter('scan_hz', C1_SCAN_HZ)
        self.declare_parameter('beams', C1_BEAMS)
        self.declare_parameter('range_min', C1_RANGE_MIN)
        self.declare_parameter('range_max', C1_RANGE_MAX)
        self.declare_parameter('scan_noise', 0.01)      # m 1-sigma [estimate]
        # --- MPU6050 shape [all estimate until P0] ---
        self.declare_parameter('imu_hz', IMU_HZ)
        self.declare_parameter('gyro_bias', GYRO_BIAS)
        self.declare_parameter('gyro_bias_drift', 0.0)  # rad/s per sqrt(s)
        self.declare_parameter('gyro_noise', GYRO_NOISE)
        self.declare_parameter('accel_noise', ACCEL_NOISE)
        # --- chassis [estimate] ---
        self.declare_parameter('slip', 0.0)
        self.declare_parameter('max_speed', MOTOR_MAX_SPEED)
        self.declare_parameter('max_yaw', MOTOR_MAX_YAW)
        # --- occlusion: flat [start_deg, end_deg, range_m] triples.
        # DEFAULT EMPTY — OI-02 unmeasured. Since session 6 the GS sim launch
        # mirrors scan_mask.yaml's [sim-predicted] G3 sectors in here so the
        # RAW scan shows the self-hits the real C1 will see; P1's numbers
        # replace them the same way.
        self.declare_parameter('occlusion_sectors', [0.0])  # sentinel, see below
        # False when the REAL laser_filters chain runs against this sim's raw
        # scan (the Track-C seam): two writers on scan_filtered would race.
        self.declare_parameter('publish_scan_filtered', True)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('frame_prefix', '')      # '' = derive from namespace
        self.declare_parameter('publish_ground_truth', True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.scan_hz = float(g('scan_hz'))
        self.beams = int(g('beams'))
        self.range_min = float(g('range_min'))
        self.range_max = float(g('range_max'))
        self.scan_noise = float(g('scan_noise'))
        self.imu_hz = float(g('imu_hz'))
        self.bias = float(g('gyro_bias'))
        self.bias_drift = float(g('gyro_bias_drift'))
        self.gyro_noise = float(g('gyro_noise'))
        self.accel_noise = float(g('accel_noise'))
        self.slip = float(g('slip'))
        self.max_speed = float(g('max_speed'))
        self.max_yaw = float(g('max_yaw'))

        # ROS 2 double-array params cannot default to []; [0.0] is the
        # documented "no sectors" sentinel, and any real mask has len % 3 == 0.
        raw_sectors = list(g('occlusion_sectors'))
        self.sectors = [] if raw_sectors == [0.0] else parse_sectors(raw_sectors)

        prefix = str(g('frame_prefix'))
        if not prefix:
            ns = self.get_namespace().strip('/')
            prefix = ns + '/' if ns else ''
        self.laser_frame = prefix + 'laser_frame'
        self.imu_frame = prefix + 'imu_frame'
        self.truth_child = prefix + 'base_footprint_truth'

        self.segs = default_arena()
        self.state = TrackState(x=float(g('start_x')), y=float(g('start_y')),
                                yaw=float(g('start_yaw')))
        # THE COMMAND IS LATCHED, FOREVER — see the module docstring.
        self.cmd = (0.0, 0.0)
        self._vx = self._wz = 0.0
        self.rng = np.random.default_rng(1)

        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.pub_scan = self.create_publisher(LaserScan, 'scan',
                                              qos_profile_sensor_data)
        self.pub_scan_f = None
        if g('publish_scan_filtered'):
            self.pub_scan_f = self.create_publisher(LaserScan, 'scan_filtered',
                                                    qos_profile_sensor_data)
        self.pub_imu = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.pub_truth = None
        if g('publish_ground_truth'):
            self.pub_truth = self.create_publisher(Odometry, 'sim/ground_truth', 10)

        self.create_timer(1.0 / PHYSICS_HZ, self._tick_physics)
        self.create_timer(1.0 / self.scan_hz, self._tick_scan)
        self.create_timer(1.0 / self.imu_hz, self._tick_imu)

        self._last = self.get_clock().now()
        self.get_logger().info(
            f'fake_rasptank up in ns "{self.get_namespace()}": C1-shaped scan '
            f'{self.beams} beams @ {self.scan_hz} Hz, {self.range_min}-'
            f'{self.range_max} m [vendor claim], IMU @ {self.imu_hz} Hz '
            f'(bias {self.bias} rad/s [estimate]), '
            f'{len(self.sectors)} occlusion sector(s) '
            f'{"(OI-02 unmeasured — empty by default)" if not self.sectors else ""}')
        self.get_logger().warn(
            'Simulated motor layer LATCHES commands indefinitely (conservative '
            'model until P0 measures motor_bridge). NO odometry topic exists — '
            'the GS scan matcher is the odom source, as on the real robot.')

    def _on_cmd(self, msg: Twist):
        # vy discarded: tracks cannot strafe (physics.apply_command).
        self.cmd = apply_command(msg.linear.x, msg.linear.y, msg.angular.z,
                                 self.max_speed, self.max_yaw)

    def _tick_physics(self):
        now = self.get_clock().now()
        dt = (now - self._last).nanoseconds * 1e-9
        self._last = now
        if dt <= 0 or dt > 0.5:
            return
        vx, wz = self.cmd
        self.state, self._vx, self._wz = step(self.state, vx, wz, dt,
                                              slip=self.slip)
        self.bias = walk_bias(self.rng, self.bias, self.bias_drift, dt)
        self._tick_truth()

    def _stamp(self):
        return self.get_clock().now().to_msg()

    def _scan_msg(self, ranges):
        m = LaserScan()
        m.header.stamp = self._stamp()
        m.header.frame_id = self.laser_frame
        m.angle_min = -math.pi
        m.angle_max = math.pi - 2 * math.pi / self.beams
        m.angle_increment = 2 * math.pi / self.beams
        m.time_increment = 0.0
        m.scan_time = 1.0 / self.scan_hz
        m.range_min = self.range_min
        m.range_max = self.range_max
        m.ranges = [float(r) for r in ranges]
        return m

    def _tick_scan(self):
        ranges = raycast((self.state.x, self.state.y), self.state.yaw,
                         self.segs, n_beams=self.beams,
                         r_min=self.range_min, r_max=self.range_max)
        if self.scan_noise > 0:
            finite = np.isfinite(ranges)
            ranges[finite] += self.rng.normal(0.0, self.scan_noise, finite.sum())
        raw = apply_occluders(ranges, self.sectors, 'raw')
        self.pub_scan.publish(self._scan_msg(raw))
        if self.pub_scan_f is not None:
            filt = apply_occluders(ranges, self.sectors, 'filtered')
            self.pub_scan_f.publish(self._scan_msg(filt))

    def _tick_imu(self):
        m = Imu()
        m.header.stamp = self._stamp()
        m.header.frame_id = self.imu_frame
        # NO ORIENTATION: MPU6050 is 6-axis, no magnetometer; -1 is the ROS
        # convention for "field not provided" (D-06). The gyro is the BODY's
        # rate — slip applied — plus bias, which downstream must digest.
        m.orientation_covariance[0] = -1.0
        gz, ax, ay, az = imu_sample(self.rng, self._wz * (1.0 - self.slip),
                                    self.bias, self.gyro_noise, self.accel_noise)
        m.angular_velocity.z = gz
        m.linear_acceleration.x = ax
        m.linear_acceleration.y = ay
        m.linear_acceleration.z = az
        self.pub_imu.publish(m)

    def _tick_truth(self):
        if self.pub_truth is None:
            return
        t = Odometry()
        t.header.stamp = self._stamp()
        t.header.frame_id = 'map'
        t.child_frame_id = self.truth_child
        t.pose.pose.position.x = self.state.x
        t.pose.pose.position.y = self.state.y
        t.pose.pose.orientation = _quat(self.state.yaw)
        t.twist.twist.linear.x = self._vx * (1.0 - self.slip)
        t.twist.twist.angular.z = self._wz * (1.0 - self.slip)
        self.pub_truth.publish(t)


def _quat(yaw):
    return Quaternion(z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def main(args=None):
    rclpy.init(args=args)
    node = FakeRasptank()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
