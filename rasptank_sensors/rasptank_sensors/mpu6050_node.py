#!/usr/bin/env python3
"""mpu6050_node — thin ROS wrapper around the ROS-free driver. Runs on the Pi.

    ros2 run rasptank_sensors mpu6050_node --ros-args -r __ns:=/robot2
    SIMULATION=1 ros2 run rasptank_sensors mpu6050_node ...   # scripted mock

    pub  <ns>/imu       sensor_msgs/Imu        BEST_EFFORT, 50-100 Hz band
    pub  <ns>/imu/health std_msgs/Float32MultiArray  1 Hz —
         [samples_published, bus_errors, var_gx, var_gy, var_gz] over a
         rolling window: the MicroROS dead-gyro lesson (a channel stuck at
         exactly 0.0 reads as "not rotating" and gets fused with confidence);
         this is the hook P0's sensor_health-style check consumes.

Status: [implemented, UNVERIFIED on hardware] — every hardware-facing path
here has run only against the scripted mock; P0 is the verification gate.

Design (D-06): angular_velocity + linear_acceleration ONLY.
orientation_covariance[0] = -1 — a 6-axis IMU has no heading, and integrated
yaw is drift wearing the clothes of a fix. frame_id defaults to
<ns>/imu_frame but NO static transform for it is published anywhere until
OI-01 (mount rigidity/axes) is resolved.

Startup sequence, each step loud and fail-closed:
  1. Backend by profile: SIMULATION=1 -> scripted stationary device;
     otherwise smbus2 on i2c_bus (the Pi profile).
  2. WHO_AM_I check — mismatch exits nonzero (wrong device, not a warning).
  3. Explicit config; the node's timer runs at the rate the divider actually
     achieves, not the requested one.
  4. Stationary bias capture for bias_capture_s; per-axis std above
     motion_std_max means the robot moved -> exit nonzero. systemd restarts
     the unit; a bias captured while moving would poison the whole session.
Bus errors mid-session: logged, counted, and after max_bus_errors
consecutive failures the node exits nonzero for systemd to restart —
a half-alive IMU silently publishing nothing is the failure mode this
refuses.
"""
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray

from rasptank_sensors.i2c_bus import Smbus2Bus
from rasptank_sensors.mpu6050 import (I2C_ADDR, Mpu6050, Mpu6050Error,
                                      accel_stats, gyro_stats,
                                      moved_during_capture,
                                      scripted_stationary_bus)

HEALTH_WINDOW = 256          # samples in the rolling variance window


class Mpu6050Node(Node):
    def __init__(self, bus=None, parameter_overrides=None):
        super().__init__('mpu6050_node', parameter_overrides=parameter_overrides)

        self.declare_parameter('rate_hz', 75.0)          # mid design band
        self.declare_parameter('bias_capture_s', 5.0)    # [estimate, tune at P0]
        self.declare_parameter('i2c_bus', 1)             # [verified from kit docs]
        self.declare_parameter('i2c_addr', I2C_ADDR)
        # [estimate]: comfortably above scripted-mock noise, far below any
        # deliberate rotation; P0's five-session capture refines it.
        self.declare_parameter('motion_std_max', 0.02)   # rad/s
        self.declare_parameter('max_bus_errors', 25)
        self.declare_parameter('frame_id', '')           # '' = <ns>/imu_frame

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        rate = float(g('rate_hz'))
        self.max_bus_errors = int(g('max_bus_errors'))

        frame = str(g('frame_id'))
        if not frame:
            ns = self.get_namespace().strip('/')
            frame = (ns + '/' if ns else '') + 'imu_frame'
        self.frame = frame

        simulation = os.environ.get('SIMULATION') == '1'
        if bus is None:
            if simulation:
                bus = scripted_stationary_bus()
                self.get_logger().warn(
                    'SIMULATION=1: scripted stationary MPU6050 (dev profile) — '
                    'publishing MOCK data, never valid on a robot')
            else:
                bus = Smbus2Bus(int(g('i2c_bus')))       # raises OSError loudly
        self.dev = Mpu6050(bus, int(g('i2c_addr')))

        # Steps 2+3: identity, then config. Mpu6050Error/OSError propagate out
        # of __init__ — main() turns them into a nonzero exit.
        self.achieved_hz = self.dev.open(rate)

        # Step 4: stationary capture, blocking on purpose — nothing may be
        # published until the bias exists.
        n = max(1, int(float(g('bias_capture_s')) * self.achieved_hz))
        samples = [self.dev.read_sample() for _ in range(n)]
        self.bias, gyro_std = gyro_stats(samples)
        _, accel_std = accel_stats(samples)
        if moved_during_capture(gyro_std, float(g('motion_std_max'))):
            raise Mpu6050Error(
                f'gyro std during bias capture {[f"{s:.4f}" for s in gyro_std]} '
                f'rad/s exceeds motion_std_max={g("motion_std_max")} — the robot '
                f'moved; a bias captured while moving would poison the session')
        self.gyro_var = [s * s for s in gyro_std]
        self.accel_var = [s * s for s in accel_std]

        self.pub = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.pub_health = self.create_publisher(Float32MultiArray, 'imu/health', 10)
        self.published = 0
        self.bus_errors = 0          # consecutive, reset on success
        self.bus_errors_total = 0
        self.window = []             # recent gz triples for stuck-channel evidence

        self.create_timer(1.0 / self.achieved_hz, self._tick)
        self.create_timer(1.0, self._tick_health)

        self.get_logger().info(
            f'MPU6050 up at 0x{self.dev.addr:02x}: {self.achieved_hz:.1f} Hz '
            f'achieved (req {rate}), bias '
            f'[{", ".join(f"{b:.5f}" for b in self.bias)}] rad/s over {n} '
            f'samples, frame {self.frame}. NO orientation is published (D-06); '
            f'no imu_frame TF exists until OI-01.')

    def _tick(self):
        try:
            s = self.dev.read_sample()
        except OSError as e:
            self.bus_errors += 1
            self.bus_errors_total += 1
            self.get_logger().error(
                f'I2C read failed ({self.bus_errors} consecutive): {e}')
            if self.bus_errors >= self.max_bus_errors:
                # Exit nonzero; systemd's Restart= policy re-runs the capture.
                raise SystemExit(
                    f'{self.bus_errors} consecutive I2C failures — giving up '
                    f'so the unit restarts cleanly rather than publishing air')
            return
        self.bus_errors = 0

        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame
        m.orientation_covariance[0] = -1.0           # no heading, by design
        m.angular_velocity.x = s.gx - self.bias[0]
        m.angular_velocity.y = s.gy - self.bias[1]
        m.angular_velocity.z = s.gz - self.bias[2]
        m.linear_acceleration.x = s.ax
        m.linear_acceleration.y = s.ay
        m.linear_acceleration.z = s.az
        for i in range(3):
            m.angular_velocity_covariance[4 * i] = self.gyro_var[i]
            m.linear_acceleration_covariance[4 * i] = self.accel_var[i]
        self.pub.publish(m)
        self.published += 1

        self.window.append((s.gx, s.gy, s.gz))
        if len(self.window) > HEALTH_WINDOW:
            self.window.pop(0)

    def _tick_health(self):
        msg = Float32MultiArray()
        variances = [0.0, 0.0, 0.0]
        if len(self.window) >= 2:
            for i in range(3):
                vals = [w[i] for w in self.window]
                mean = sum(vals) / len(vals)
                variances[i] = sum((v - mean) ** 2 for v in vals) / len(vals)
        msg.data = [float(self.published), float(self.bus_errors_total),
                    *variances]
        self.pub_health.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = Mpu6050Node()
    except (Mpu6050Error, OSError) as e:
        print(f'mpu6050_node REFUSING to start: {e}', file=sys.stderr)
        rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except SystemExit as e:
        print(f'mpu6050_node exiting: {e}', file=sys.stderr)
        return 1
    finally:
        try:
            node.dev.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
