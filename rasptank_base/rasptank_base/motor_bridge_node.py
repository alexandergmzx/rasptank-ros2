#!/usr/bin/env python3
"""motor_bridge — the single writer to the drive motors. Runs on the Pi.

    ros2 run rasptank_base motor_bridge --ros-args -r __ns:=/robot2
    SIMULATION=1 ros2 run rasptank_base motor_bridge ...   # recording mock

    sub  <ns>/cmd_vel   geometry_msgs/Twist  RELIABLE (governed output of
                                             rasptank_safety)
    hw   GPIO H-bridge per the vendor pin map (motor_hw.py — the seam)

Status: [implemented, UNVERIFIED on hardware]. The MicroROS stand test is the
origin story of everything here: 2239 mm of imagined travel from believing
actuation. So — NO odometry, NO wheel joint states, nothing derived from
commands is published, ever (D-05).

ZERO-ON-SHUTDOWN, ALL PATHS. The open question "does the H-bridge latch a
PWM duty when its driver dies?" is a hardware OI this session cannot answer;
what it CAN do is make the question moot for every death OUR process can
see:
  * SIGINT / SIGTERM  -> handler stops hardware FIRST, then shuts down ROS
  * any exception     -> finally: stop + close
  * command timeout   -> local watchdog zeroes the motors with no network,
    no deadman and no governor in the loop (they remain above as layers 2
    and 3; this is layer 1, in-process)
SIGKILL remains uncoverable in-process — that is the deadman's job
(rasptank-safety.service) and, on a floor, the power switch's. The
firmware-independent latching measurement stays open on hardware day.

Lateral commands are impossible for tracks: dropped and logged ONCE, not
silently (the governor already zeroes vy; this is the last line's own
honesty).
"""
import os
import signal
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from rasptank_base.drive import DriveConfig, mix
from rasptank_base.motor_hw import GpioHBridge, RecordingMotorOutputs


class MotorBridge(Node):
    def __init__(self, hw=None):
        super().__init__('motor_bridge')

        cfg = DriveConfig()
        self.declare_parameter('max_speed', cfg.max_speed)
        self.declare_parameter('max_yaw', cfg.max_yaw)
        self.declare_parameter('min_effort', cfg.min_effort)
        self.declare_parameter('trim_left', cfg.trim_left)
        self.declare_parameter('trim_right', cfg.trim_right)
        self.declare_parameter('invert_left', cfg.invert_left)
        self.declare_parameter('invert_right', cfg.invert_right)
        # Layer-1 watchdog [estimate]: one missed 20 Hz governor tick is 50 ms;
        # 0.5 s of silence means the layers above are gone.
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('forward_pins', 'in1')   # vendor trace; P0 flips

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = DriveConfig(
            max_speed=float(g('max_speed')), max_yaw=float(g('max_yaw')),
            min_effort=float(g('min_effort')),
            trim_left=float(g('trim_left')), trim_right=float(g('trim_right')),
            invert_left=bool(g('invert_left')),
            invert_right=bool(g('invert_right')))
        self.cmd_timeout = float(g('cmd_timeout'))

        if hw is None:
            if os.environ.get('SIMULATION') == '1':
                hw = RecordingMotorOutputs()
                self.get_logger().warn(
                    'SIMULATION=1: recording motor mock (dev profile) — '
                    'no hardware will move')
            else:
                hw = GpioHBridge(forward_pins=str(g('forward_pins')))
        self.hw = hw

        self._warned_lateral = False
        self._last_cmd = None
        self._moving = False

        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_timer(0.1, self._tick_watchdog)

        self.get_logger().info(
            f'motor_bridge up: max {self.cfg.max_speed} m/s / '
            f'{self.cfg.max_yaw} rad/s [estimate — governor-congruent caps], '
            f'cmd_timeout {self.cmd_timeout}s, signs PROVISIONAL until the P0 '
            f'bench check. No odometry is published, ever (D-05).')

    def _on_cmd(self, msg: Twist):
        self._last_cmd = self.get_clock().now()
        cmd = mix(msg.linear.x, msg.linear.y, msg.angular.z, self.cfg)
        if cmd.fault:
            self.get_logger().error(f'{cmd.fault} (cmd_vel garbage reached the '
                                    f'last writer — investigate the publisher)')
        if cmd.dropped_lateral and not self._warned_lateral:
            self.get_logger().warn(
                'lateral (linear.y) command dropped — tracks cannot strafe. '
                'Logged once; further lateral commands are dropped silently.')
            self._warned_lateral = True
        self.hw.set_tracks(cmd.left, cmd.right)
        self._moving = cmd.left != 0.0 or cmd.right != 0.0

    def _tick_watchdog(self):
        if not self._moving or self._last_cmd is None:
            return
        age = (self.get_clock().now() - self._last_cmd).nanoseconds * 1e-9
        if age > self.cmd_timeout:
            self.hw.stop()
            self._moving = False
            self.get_logger().error(
                f'cmd_vel silent for {age:.2f}s while moving — motors zeroed '
                f'(in-process watchdog; deadman and governor are the layers '
                f'above this one)')

    def shutdown_hw(self):
        """Idempotent; called from the signal handler AND the finally block."""
        try:
            self.hw.stop()
        except Exception:
            pass
        try:
            self.hw.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = MotorBridge()

    def _on_signal(signum, _frame):
        # Hardware first, ROS second: if shutdown hangs, the motors are
        # already at zero.
        node.shutdown_hw()
        rclpy.try_shutdown()

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGINT, _on_signal)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_hw()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
