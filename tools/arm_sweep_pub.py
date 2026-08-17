#!/usr/bin/env python3
"""Arm sweep publisher — G4'/G9's motion source, THROUGH the real contract
(enable service + arm/joint_cmd), which the retired ArmSweep visual proxy
never exercised.

    ROS_DOMAIN_ID=67 ./tools/arm_sweep_pub.py --mode pitch --seconds 95
    ROS_DOMAIN_ID=67 ./tools/arm_sweep_pub.py --mode pan-pitch --seconds 95

Modes:
  pitch      shoulder/elbow sweep in the sagittal plane, 6 s period —
             CONTINUITY with the session-5 G4 experiment (pitch-only)
  pan-pitch  the same pitch sweep with a +/-0.9 rad pan sinus at a 10 s
             period on top — the axis the old proxy never covered

Enables the arm at start; returns to stow and DISABLES on exit (any path).
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

NS = 'robot2'
STOW = {'arm_base_joint': 0.0, 'shoulder_joint': 0.0, 'elbow_joint': 1.366,
        'gripper_joint': 0.0, 'camera_tilt_joint': 0.0}
PITCH_PERIOD_S = 6.0     # the G4 proxy's period, kept for comparability
PAN_PERIOD_S = 10.0
CMD_HZ = 10.0


def pose_at(t, mode):
    """Sweep: shoulder 0 -> +0.8 triangle (raise), elbow folds 1.366 -> 0.3
    in antiphase (reach out as it raises) — crosses raised-and-reaching
    poses the stow never shows. Pan sinus on top in pan-pitch mode."""
    phase = (t % PITCH_PERIOD_S) / PITCH_PERIOD_S
    tri = 1.0 - abs(2.0 * phase - 1.0)
    pose = dict(STOW)
    pose['shoulder_joint'] = 0.8 * tri
    pose['elbow_joint'] = 1.366 - 1.066 * tri
    if mode == 'pan-pitch':
        pose['arm_base_joint'] = 0.9 * math.sin(2 * math.pi * t / PAN_PERIOD_S)
    return pose


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['pitch', 'pan-pitch'], required=True)
    ap.add_argument('--seconds', type=float, default=95.0)
    args = ap.parse_args()

    rclpy.init()
    n = Node('arm_sweep_pub')
    pub = n.create_publisher(JointState, f'/{NS}/arm/joint_cmd', 10)
    cli = n.create_client(SetBool, f'/{NS}/arm/enable')

    def call_enable(on):
        fut = cli.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)

    def cmd(mapping):
        m = JointState()
        m.name = list(mapping)
        m.position = [float(v) for v in mapping.values()]
        pub.publish(m)

    if not cli.wait_for_service(timeout_sec=10.0):
        print('FAIL: arm/enable service missing')
        return 1
    call_enable(True)
    print(f'arm sweep: mode {args.mode}, {args.seconds:.0f} s '
          f'(pitch period {PITCH_PERIOD_S} s'
          + (f', pan period {PAN_PERIOD_S} s' if args.mode == 'pan-pitch' else '')
          + ')')
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < args.seconds:
            cmd(pose_at(time.monotonic() - t0, args.mode))
            rclpy.spin_once(n, timeout_sec=1.0 / CMD_HZ)
    finally:
        cmd(STOW)
        end = time.monotonic() + 2.5
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
        call_enable(False)
        print('sweep done: arm stowed + DISABLED')
        n.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
