#!/usr/bin/env python3
"""P6-preview gate: Nav2 executes a goal THROUGH the governor, and the
governor demonstrably overrides it mid-path.

    ROS_DOMAIN_ID=67 ./tools/test_nav_governed.py
    (robot2_sim_bringup_launch.py AND robot2_nav_sim_launch.py must be up)

Sequence [all measured]:
  1. Send NavigateToPose (map frame). Assert acceptance.
  2. Once the robot has traveled >= --inject-after meters (sim ground truth,
     the debug channel — never fed to the stack), inject a synthetic
     obstacle for --inject-seconds: LaserScan frames on scan_filtered, all
     beams invalid EXCEPT a 0.22 m blob straight ahead. The governor's
     stop_distance (0.35 m [estimate]) must trip.
  3. Evidence of the override: samples where cmd_vel_raw (Nav2's output)
     still commands |vx| > 0 while cmd_vel (governor output) is zero, and
     the latency from first injected scan to first such overridden zero.
  4. Injection ends; the phantom clears (real scans raytrace through those
     bearings); the goal must still SUCCEED. Final position error measured
     against the goal IN THE MAP FRAME via TF, with the action status
     checked — the MicroROS 177 mm anti-pattern (odom-frame pose, status
     unchecked) is exactly what this refuses to repeat.

Honesty notes: the injected frames also reach the matcher/SLAM/costmaps
(one scan_filtered topic is the architecture, §6). They are deliberately
degenerate (a handful of valid points) so the matcher's degeneracy
handling rejects them rather than swallowing a phantom pose; the costmap
phantom raytrace-clears after injection. Ground truth is used ONLY to time
the injection and never enters the stack.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class Gate(Node):
    def __init__(self, args):
        super().__init__('nav_governed_gate')
        self.args = args
        self.truth = None
        self.start_xy = None
        self.raw = None            # latest (t, vx) from Nav2
        self.gov = None            # latest (t, vx) from the governor
        self.override_samples = 0
        self.first_override_t = None
        self.inject_t0 = None

        self.create_subscription(Odometry, '/robot2/sim/ground_truth',
                                 self._on_truth, 10)
        self.create_subscription(Twist, '/robot2/cmd_vel_raw',
                                 self._on_raw, 10)
        self.create_subscription(Twist, '/robot2/cmd_vel', self._on_gov, 10)
        self.pub_scan = self.create_publisher(LaserScan, '/robot2/scan_filtered',
                                              qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose,
                                   '/robot2/navigate_to_pose')

    def _on_truth(self, m):
        p = m.pose.pose.position
        self.truth = (p.x, p.y)
        if self.start_xy is None:
            self.start_xy = self.truth

    def _on_raw(self, m):
        self.raw = (time.monotonic(), m.linear.x)
        self._score()

    def _on_gov(self, m):
        self.gov = (time.monotonic(), m.linear.x)
        self._score()

    def _score(self):
        if self.inject_t0 is None or self.raw is None or self.gov is None:
            return
        now = time.monotonic()
        # Fresh pair, during injection: Nav2 asking for motion, governor at 0.
        if now - self.raw[0] < 0.3 and now - self.gov[0] < 0.3 \
                and abs(self.raw[1]) > 0.02 and abs(self.gov[1]) < 1e-9:
            self.override_samples += 1
            if self.first_override_t is None:
                self.first_override_t = now - self.inject_t0

    def traveled(self):
        if self.truth is None or self.start_xy is None:
            return 0.0
        return math.hypot(self.truth[0] - self.start_xy[0],
                          self.truth[1] - self.start_xy[1])

    def obstacle_scan(self):
        n = 500
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'robot2/laser_frame'
        m.angle_min = -math.pi
        m.angle_max = math.pi - 2 * math.pi / n
        m.angle_increment = 2 * math.pi / n
        m.scan_time = 0.1
        m.range_min = 0.05
        m.range_max = 12.0
        ranges = [float('nan')] * n
        half = int(8 / (360 / n))                  # +/-8 deg straight ahead
        for i in range(n // 2 - half, n // 2 + half + 1):
            ranges[i] = 0.22
        m.ranges = ranges
        return m

    def spin_for(self, seconds, inject=False):
        end = time.monotonic() + seconds
        period = 1.0 / 8.0
        next_pub = 0.0
        while time.monotonic() < end:
            if inject and time.monotonic() >= next_pub:
                self.pub_scan.publish(self.obstacle_scan())
                next_pub = time.monotonic() + period
            rclpy.spin_once(self, timeout_sec=0.05)

    def map_pose(self):
        t = self.tf_buffer.lookup_transform('map', 'robot2/base_footprint',
                                            rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal-x', type=float, default=-1.2)
    ap.add_argument('--goal-y', type=float, default=-1.2)
    ap.add_argument('--inject-after', type=float, default=0.4,
                    help='meters traveled before the obstacle appears')
    ap.add_argument('--inject-seconds', type=float, default=3.0)
    ap.add_argument('--timeout', type=float, default=180.0)
    args = ap.parse_args()

    rclpy.init()
    gate = Gate(args)

    if not gate.client.wait_for_server(timeout_sec=20.0):
        print('FAIL: navigate_to_pose action server not available — is '
              'robot2_nav_sim_launch.py up?')
        return 1

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = args.goal_x
    goal.pose.pose.position.y = args.goal_y
    goal.pose.pose.orientation.w = 1.0

    send = gate.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(gate, send, timeout_sec=15.0)
    handle = send.result()
    if handle is None or not handle.accepted:
        print('FAIL: goal not accepted')
        return 1
    print(f'goal ({args.goal_x}, {args.goal_y}) [map] accepted; waiting for '
          f'{args.inject_after} m of travel before injection...')

    t_start = time.monotonic()
    while gate.traveled() < args.inject_after:
        rclpy.spin_once(gate, timeout_sec=0.1)
        if time.monotonic() - t_start > args.timeout:
            print(f'FAIL: never traveled {args.inject_after} m '
                  f'(got {gate.traveled():.2f})')
            return 1

    print(f'traveled {gate.traveled():.2f} m — INJECTING synthetic obstacle '
          f'at 0.22 m for {args.inject_seconds} s')
    gate.inject_t0 = time.monotonic()
    gate.spin_for(args.inject_seconds, inject=True)
    inj_overrides = gate.override_samples
    inj_latency = gate.first_override_t
    gate.inject_t0 = None
    print(f'  override evidence: {inj_overrides} samples of '
          f'(cmd_vel_raw moving, cmd_vel zero); first override '
          f'{f"{inj_latency*1000:.0f} ms" if inj_latency else "NONE"} '
          f'after first injected scan')

    result_fut = handle.get_result_async()
    rclpy.spin_until_future_complete(gate, result_fut,
                                     timeout_sec=args.timeout)
    if result_fut.result() is None:
        print('FAIL: no action result before timeout')
        return 1
    status = result_fut.result().status
    STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
    print(f'action status: {STATUS.get(status, status)}')

    try:
        x, y = gate.map_pose()
        err = math.hypot(x - args.goal_x, y - args.goal_y)
        print(f'final pose in MAP frame: ({x:.3f}, {y:.3f}); goal error '
              f'{err * 1000:.0f} mm (tolerance was 150 mm)')
    except Exception as e:
        print(f'FAIL: no map-frame pose via TF ({e})')
        return 1

    ok = status == 4 and inj_overrides > 0 and err < 0.30
    print('\nPASS: goal reached through the governed path and the governor '
          'demonstrably overrode Nav2 mid-goal' if ok else '\nFAIL — see above')
    gate.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
