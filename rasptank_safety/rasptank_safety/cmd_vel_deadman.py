#!/usr/bin/env python3
"""RaspTank command deadman: zeros <ns>/cmd_vel when whoever was driving stops talking.

    ros2 run rasptank_safety cmd_vel_deadman --ros-args -r __ns:=/robot2

Port of the yahboomcar_safety deadman with the topic parameterised (relative
'cmd_vel' by default, resolving under the namespace). Everything else is the
audited original, deliberately minimal: its whole value is being the process
that does NOT crash when the governor does, and every line here could take it
down with the thing it is supposed to outlive.

On the RaspTank it runs on the Pi from its own systemd unit
(rasptank-safety.service, Restart=always), separate from bringup on purpose.

SELF-TRIGGERING: its own zeros arrive back on its own subscription — harmless
and useful (once zeroed, the last-seen command is a stop, so it settles). A
single zero could be dropped, so once triggered it LATCHES and republishes
for `hold` seconds. It only publishes zeros, so any non-zero message is
definitionally someone else resuming control, and that releases the latch.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from rasptank_safety.deadman import DeadmanConfig, is_moving_command, should_intervene


class CmdVelDeadman(Node):
    def __init__(self):
        super().__init__('cmd_vel_deadman')

        d = DeadmanConfig()
        self.declare_parameter('cmd_topic', 'cmd_vel')
        self.declare_parameter('timeout', d.timeout)
        self.declare_parameter('hold', d.hold)
        self.declare_parameter('rate', 20.0)
        self.cfg = DeadmanConfig(
            timeout=self.get_parameter('timeout').value,
            hold=self.get_parameter('hold').value,
        )

        self.last_moving = False
        self.last_time = None
        self.holding_until = None
        self._triggers = 0

        topic = self.get_parameter('cmd_topic').value
        self.create_subscription(Twist, topic, self._on_cmd, 10)
        self.pub = self.create_publisher(Twist, topic, 10)

        rate = self.get_parameter('rate').value
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'deadman up: zeroing {self.resolve_topic_name(topic)} after '
            f'{self.cfg.timeout}s of silence following a move command, held for '
            f'{self.cfg.hold}s [timeout is an estimate — Yahboom prior until P2]')

    def _on_cmd(self, msg: Twist):
        moving = is_moving_command(msg.linear.x, msg.linear.y, msg.angular.z, self.cfg)
        if moving and self.holding_until is not None:
            self.get_logger().info('command resumed; releasing deadman')
            self.holding_until = None
        self.last_moving = moving
        self.last_time = self.get_clock().now()

    def _age(self):
        if self.last_time is None:
            return None
        return (self.get_clock().now() - self.last_time).nanoseconds * 1e-9

    def _tick(self):
        now = self.get_clock().now()

        if self.holding_until is not None:
            if now < self.holding_until:
                self.pub.publish(Twist())
                return
            self.holding_until = None
            self.get_logger().info('deadman released; robot left stopped')

        if should_intervene(self.last_moving, self._age(), self.cfg):
            self._triggers += 1
            self.get_logger().error(
                f'DEADMAN TRIGGERED (#{self._triggers}): last command was a move '
                f'and the topic has been silent for {self._age():.2f}s. Whoever '
                'was driving is gone. Sending zeros.')
            self.holding_until = now + rclpy.duration.Duration(seconds=self.cfg.hold)
            self.pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelDeadman()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
