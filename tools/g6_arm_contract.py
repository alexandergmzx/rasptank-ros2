#!/usr/bin/env python3
"""G6 — arm contract parity, PASSIVE (safe to run against any live session;
the interlock behavior itself is G8's ACTIVE job).

    ROS_DOMAIN_ID=67 ./tools/g6_arm_contract.py [--json out.json]

Checks, identical expectations on BOTH backends (that identity is the gate):
  - <ns>/arm/joint_state publishing, RELIABLE, frame_id 'commanded',
    keepalive rate within [4, 12] Hz (5 Hz keepalive + per-command extras)
  - echo names = the 5 canonical joints + the software-expanded mimic jaw
  - <ns>/arm/joint_cmd has at least one live subscriber (the seam is wired)
  - <ns>/arm/enable service discovered
External-subscriber pattern: only what an independent node can observe.
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

NS = 'robot2'
EXPECT_NAMES = {'arm_base_joint', 'shoulder_joint', 'elbow_joint',
                'gripper_joint', 'camera_tilt_joint', 'gripper_mimic_joint'}
RATE_LO, RATE_HI = 4.0, 12.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=6.0)
    ap.add_argument('--json', default=None)
    args = ap.parse_args()

    rclpy.init()
    node = Node('g6_arm_contract')
    msgs, stamps = [], []

    def on_msg(m):
        msgs.append(m)
        stamps.append(time.monotonic())

    node.create_subscription(JointState, f'/{NS}/arm/joint_state', on_msg, 10)
    cli = node.create_client(SetBool, f'/{NS}/arm/enable')

    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    failures = []
    # First-to-last arrival, (n-1)/dt — the contract checker's method;
    # dividing by the whole window undercounts by the discovery latency
    # (measured 3.5 vs a true 5.0 Hz on a cold 6 s window, 2026-08-16).
    rate = ((len(msgs) - 1) / (stamps[-1] - stamps[0])
            if len(msgs) >= 2 and stamps[-1] > stamps[0] else 0.0)
    if not msgs:
        failures.append('NO messages on arm/joint_state')
    else:
        if not (RATE_LO <= rate <= RATE_HI):
            failures.append(f'joint_state rate {rate:.1f} Hz outside '
                            f'[{RATE_LO}, {RATE_HI}]')
        if msgs[-1].header.frame_id != 'commanded':
            failures.append(f"frame_id '{msgs[-1].header.frame_id}' != "
                            "'commanded' — the open-loop honesty label")
        names = set(msgs[-1].name)
        if names != EXPECT_NAMES:
            failures.append(f'echo names {sorted(names)} != canonical set')
    info = node.get_publishers_info_by_topic(f'/{NS}/arm/joint_state')
    if info and str(info[0].qos_profile.reliability) not in (
            'ReliabilityPolicy.RELIABLE', '1'):
        failures.append(f'joint_state reliability {info[0].qos_profile.reliability}'
                        ' != RELIABLE')
    if node.count_subscribers(f'/{NS}/arm/joint_cmd') < 1:
        failures.append('arm/joint_cmd has NO subscriber — seam not wired')
    if not cli.wait_for_service(timeout_sec=3.0):
        failures.append('arm/enable service not discovered')

    print(f'G6 arm contract over {args.seconds:.0f} s [measured]:')
    print(f'  arm/joint_state {rate:.1f} Hz, frame_id '
          f"'{msgs[-1].header.frame_id if msgs else '-'}', "
          f'{len(msgs[-1].name) if msgs else 0} joints in echo')
    for f in failures:
        print(f'  FAIL {f}')
    verdict = not failures
    print('RESULT:', 'PASS' if verdict else 'FAIL')
    if args.json:
        json.dump({'pass': verdict, 'rate_hz': rate, 'failures': failures},
                  open(args.json, 'w'), indent=2)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if verdict else 1


if __name__ == '__main__':
    sys.exit(main())
