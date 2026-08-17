#!/usr/bin/env python3
"""Does a robot2 (real or simulated) actually publish the contract table?

    ./tools/check_rasptank_contract.py                # 12 s sample
    ./tools/check_rasptank_contract.py --seconds 30

External-subscriber pattern ported from MicroROS check_isaac_contract.py: the
publisher's own logs print intentions; only an independent subscriber measures
the real rates. Checks against architecture.md §4:

  * robot2/scan, robot2/scan_filtered, robot2/imu present, frame_ids
    carrying the robot2/ prefix, rates within tolerance of the declared
    figures
  * QoS: scan + imu BEST_EFFORT (sensor topics). scan_filtered is RELIABLE
    — CONTRACT AMENDED [measured 2026-08-08 in sim]: laser_filters'
    scan_to_scan_filter_chain publishes RELIABLE and exposes no QoS
    override for its data topics; a RELIABLE PUBLISHER is compatible with
    subscribers of either reliability, so the starvation trap (BEST_EFFORT
    pub + RELIABLE sub) cannot arise in this direction. The amendment is
    recorded in the CLAUDE.md contract table and architecture.md §4.
  * NO odometry topic published from the robot side (D-05: no encoders).
    robot2/odom_laser is the GROUND STATION matcher's output and is exempt;
    robot2/sim/ground_truth is the simulator's debug channel and is exempt
    and is also how a simulator is identified (positive evidence, the
    MicroROS rule — never by the absence of the robot).

Exit 0 with a [measured] table on success; nonzero naming the violation.
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan

NS = '/robot2'
TOL = 0.25          # +/-25% of declared rate counts as "at rate" for this gate


class Counter:
    def __init__(self, node, ttype, topic):
        self.n = 0
        self.frames = set()
        self.t0 = None
        self.t1 = None
        node.create_subscription(ttype, topic, self._cb, qos_profile_sensor_data)

    def _cb(self, msg):
        now = time.monotonic()
        self.t0 = self.t0 or now
        self.t1 = now
        self.n += 1
        self.frames.add(msg.header.frame_id)

    def hz(self):
        if self.n < 2 or self.t1 == self.t0:
            return 0.0
        return (self.n - 1) / (self.t1 - self.t0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=12.0)
    ap.add_argument('--scan-hz', type=float, default=10.0,
                    help='declared scan rate [vendor claim until P0]')
    ap.add_argument('--imu-hz', type=float, default=100.0)
    ap.add_argument('--require-arm', action='store_true',
                    help='also require the arm contract rows (twin rebuild '
                         '2026-08-16). Flag-gated so a P0 hardware bench '
                         'without arm_bridge (post-P4) still passes.')
    ap.add_argument('--json', action='store_true')
    args = ap.parse_args()

    rclpy.init()
    node = Node('contract_check')
    counters = {
        f'{NS}/scan': Counter(node, LaserScan, f'{NS}/scan'),
        f'{NS}/scan_filtered': Counter(node, LaserScan, f'{NS}/scan_filtered'),
        f'{NS}/imu': Counter(node, Imu, f'{NS}/imu'),
    }
    if args.require_arm:
        from sensor_msgs.msg import JointState
        counters[f'{NS}/arm/joint_state'] = Counter(
            node, JointState, f'{NS}/arm/joint_state')

    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    failures = []
    report = {}
    declared = {f'{NS}/scan': args.scan_hz, f'{NS}/scan_filtered': args.scan_hz,
                f'{NS}/imu': args.imu_hz,
                # 5 Hz keepalive + per-command extras; passive sessions sit
                # near 6 (the ±25% TOL brackets [4.5, 7.5]).
                f'{NS}/arm/joint_state': 6.0}

    for topic, c in counters.items():
        hz = c.hz()
        report[topic] = {'hz_measured': round(hz, 2), 'frames': sorted(c.frames)}
        want = declared[topic]
        if c.n == 0:
            failures.append(f'{topic}: NO messages received')
            continue
        if abs(hz - want) > TOL * want:
            failures.append(f'{topic}: measured {hz:.2f} Hz vs declared {want}')
        if topic == f'{NS}/arm/joint_state':
            # The commanded echo's frame_id is the open-loop honesty label
            # 'commanded', deliberately NOT a TF frame.
            bad_frames = [f for f in c.frames if f != 'commanded']
        else:
            bad_frames = [f for f in c.frames if not f.startswith('robot2/')]
        if bad_frames:
            failures.append(f'{topic}: unexpected frame_id(s) {bad_frames}')
        infos = node.get_publishers_info_by_topic(topic)
        rel = {i.qos_profile.reliability for i in infos}
        report[topic]['reliability'] = [r.name for r in rel]
        if topic == f'{NS}/scan_filtered':
            # Amended row (see module docstring): the laser_filters chain is
            # a RELIABLE publisher [measured]. Either policy is acceptable
            # here (fake_rasptank standalone stays BEST_EFFORT); what is NOT
            # acceptable is two publishers disagreeing on one live topic.
            if len(rel) > 1:
                failures.append(f'{topic}: MIXED publisher reliabilities {rel}')
        elif topic == f'{NS}/arm/joint_state':
            # Contract row: RELIABLE (the reserved §4 arm rows).
            if ReliabilityPolicy.RELIABLE not in rel:
                failures.append(f'{topic}: publisher is not RELIABLE ({rel})')
        elif ReliabilityPolicy.BEST_EFFORT not in rel:
            failures.append(f'{topic}: publisher is not BEST_EFFORT ({rel})')

    # D-05: nothing on the robot side may publish odometry.
    all_topics = dict(node.get_topic_names_and_types())
    odomish = [t for t, types in all_topics.items()
               if t.startswith(NS) and 'nav_msgs/msg/Odometry' in types
               and t not in (f'{NS}/odom_laser',            # GS matcher output
                             f'{NS}/sim/ground_truth',      # sim debug channel
                             f'{NS}/odometry/filtered')]    # GS EKF output
    if odomish:
        failures.append(f'robot-side odometry topic(s) exist: {odomish} — D-05 violated')
    report['odometry_topics_robot_side'] = odomish

    node.destroy_node()
    rclpy.shutdown()

    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(f'\ncontract check over {args.seconds:.0f} s [measured]:')
        for topic, r in report.items():
            if isinstance(r, dict):
                print(f'  {topic:32s} {r.get("hz_measured", "-"):>7} Hz  '
                      f'{"/".join(r.get("reliability", []))}  frames={r.get("frames")}')
    if failures:
        print('\nCONTRACT VIOLATIONS:')
        for f in failures:
            print(f'  FAIL {f}')
        return 1
    print('\nall contract checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
