#!/usr/bin/env python3
"""RaspTank lidar safety governor: <ns>/cmd_vel_raw + <ns>/scan_filtered -> <ns>/cmd_vel.

    ros2 run rasptank_safety cmd_vel_governor --ros-args -r __ns:=/robot2

Port of the yahboomcar_safety governor with the one change the fleet reuse
audit called for: TOPICS ARE PARAMETERS, relative by default, so one binary
serves any namespace. The original hard-codes /cmd_vel, /cmd_vel_raw and
/scan; this one resolves 'cmd_vel', 'cmd_vel_raw' and 'scan_filtered' under
its namespace.

    teleop / GS ---> <ns>/cmd_vel_raw ---> [governor] ---> <ns>/cmd_vel ---> motor_bridge
                                                ^
                                        <ns>/scan_filtered

Runs ON THE PI (decision D-02): the scan and the motor topic are both local,
so a WiFi drop starves cmd_vel_raw and the cmd_timeout path stops the robot
with no radio in the loop. It judges the FILTERED scan so a masked post
(OI-02) is not a permanent phantom obstacle.

The decision logic lives in governor.py, ROS-free and unit-tested.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32

from rasptank_safety.governor import (EXPECTED_PUBLISHERS, GovernorConfig,
                                      bypassing_nodes, decide,
                                      forward_min_range)


class CmdVelGovernor(Node):
    def __init__(self):
        super().__init__('cmd_vel_governor')

        cfg = GovernorConfig()
        # The audit's porting change: topic names are parameters. Relative
        # names resolve under the node's namespace.
        self.declare_parameter('cmd_in_topic', 'cmd_vel_raw')
        self.declare_parameter('cmd_out_topic', 'cmd_vel')
        self.declare_parameter('scan_topic', 'scan_filtered')
        self.declare_parameter('stop_distance', cfg.stop_distance)
        self.declare_parameter('slow_distance', cfg.slow_distance)
        self.declare_parameter('sector_half_angle', cfg.sector_half_angle)
        self.declare_parameter('max_speed', cfg.max_speed)
        self.declare_parameter('max_yaw', cfg.max_yaw)
        self.declare_parameter('max_yaw_near', cfg.max_yaw_near)
        self.declare_parameter('max_reverse_speed', cfg.max_reverse_speed)
        self.declare_parameter('allow_lateral', cfg.allow_lateral)
        self.declare_parameter('scan_timeout', cfg.scan_timeout)
        self.declare_parameter('cmd_timeout', cfg.cmd_timeout)
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('expected_publishers', list(EXPECTED_PUBLISHERS))

        self.cfg = GovernorConfig(
            stop_distance=self.get_parameter('stop_distance').value,
            slow_distance=self.get_parameter('slow_distance').value,
            sector_half_angle=self.get_parameter('sector_half_angle').value,
            max_speed=self.get_parameter('max_speed').value,
            max_yaw=self.get_parameter('max_yaw').value,
            max_yaw_near=self.get_parameter('max_yaw_near').value,
            max_reverse_speed=self.get_parameter('max_reverse_speed').value,
            allow_lateral=self.get_parameter('allow_lateral').value,
            scan_timeout=self.get_parameter('scan_timeout').value,
            cmd_timeout=self.get_parameter('cmd_timeout').value,
        )

        self.min_range = math.inf
        self.last_scan = None
        self.last_cmd = None
        self.req = (0.0, 0.0, 0.0)
        self._last_reason = None
        self._warned_bypass = set()
        self._seen_expected = set()

        cmd_in = self.get_parameter('cmd_in_topic').value
        cmd_out = self.get_parameter('cmd_out_topic').value
        scan = self.get_parameter('scan_topic').value
        # The RESOLVED governed topic, for bypass detection: with relative
        # names this is what other nodes' publisher lists will show.
        self.cmd_out_fqn = self.resolve_topic_name(cmd_out)

        self.create_subscription(LaserScan, scan, self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, cmd_in, self._on_cmd, 10)

        self.pub = self.create_publisher(Twist, cmd_out, 10)
        # Published so an operator can see the governor's view without logs.
        self.pub_range = self.create_publisher(Float32, '~/forward_range', 10)
        self.pub_limiting = self.create_publisher(Bool, '~/limiting', 10)

        rate = self.get_parameter('rate').value
        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(5.0, self._check_bypass)

        self.get_logger().info(
            f'governor up on {self.cmd_out_fqn}: stop<{self.cfg.stop_distance} m, '
            f'slow<{self.cfg.slow_distance} m, '
            f'sector +/-{math.degrees(self.cfg.sector_half_angle):.0f} deg, '
            f'max {self.cfg.max_speed} m/s '
            f'[ALL LIMITS estimate — Yahboom priors until P2 measures this chassis]')
        self.get_logger().warn(
            f'drive via {self.resolve_topic_name(cmd_in)}. Publishing to '
            f'{self.cmd_out_fqn} directly bypasses this node.')

    def _on_scan(self, msg: LaserScan):
        self.min_range = forward_min_range(list(msg.ranges), msg.angle_min,
                                           msg.angle_increment, self.cfg)
        self.last_scan = self.get_clock().now()

    def _on_cmd(self, msg: Twist):
        self.req = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def _age(self, stamp):
        if stamp is None:
            return None
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def _governed_publishers(self):
        """Which nodes publish the governed topic besides us — NAMED, because a
        count alone is not actionable with a robot moving."""
        me = (self.get_namespace().rstrip('/') + '/' + self.get_name()).replace('//', '/')
        names = []
        for name, ns in self.get_node_names_and_namespaces():
            full = (ns.rstrip('/') + '/' + name).replace('//', '/')
            if full == me:
                continue
            try:
                for topic, _types in self.get_publisher_names_and_types_by_node(name, ns):
                    if topic == self.cmd_out_fqn:
                        names.append(full)
                        break
            except Exception:
                continue          # node vanished between listing and querying
        return names

    def _check_bypass(self):
        names, expected = bypassing_nodes(
            self._governed_publishers(),
            (self.get_namespace().rstrip('/') + '/' + self.get_name()).replace('//', '/'),
            tuple(self.get_parameter('expected_publishers').value))

        if set(expected) != self._seen_expected:
            self._seen_expected = set(expected)
            if expected:
                self.get_logger().info(
                    f'safety companion present on {self.cmd_out_fqn}: '
                    f'{", ".join(expected)}')
        if not expected:
            self.get_logger().warn(
                f'NO DEADMAN on {self.cmd_out_fqn}. If whatever is driving dies, '
                'the motor layer may hold the last command. Do not run on a '
                'floor like this.')

        if not names:
            self._warned_bypass = set()
            return
        current = set(names)
        if current != getattr(self, '_warned_bypass', set()):
            self.get_logger().error(
                f'BYPASSED by {len(names)} publisher(s) on {self.cmd_out_fqn}: '
                f'{", ".join(names)}. These drive the robot with NO obstacle '
                'limiting.')
            self._warned_bypass = current

    def _tick(self):
        vx, vy, wz = self.req
        d = decide(vx, vy, wz, self.min_range,
                   self._age(self.last_scan), self._age(self.last_cmd), self.cfg)

        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = d.vx, d.vy, d.wz
        self.pub.publish(out)

        self.pub_range.publish(Float32(
            data=float(self.min_range if math.isfinite(self.min_range) else -1.0)))
        self.pub_limiting.publish(Bool(data=d.limited))

        if d.reason != self._last_reason:
            if d.reason:
                self.get_logger().info(f'limiting: {d.reason}')
            elif self._last_reason:
                self.get_logger().info('clear; passing commands through')
            self._last_reason = d.reason


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelGovernor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Leave the robot stopped, whatever happened.
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
