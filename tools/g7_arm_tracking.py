#!/usr/bin/env python3
"""G7 — arm tracking fidelity, Isaac backend. The number that keeps the
'commanded echo' honest: how far does PHYSICS lag the command?

    ROS_DOMAIN_ID=67 ./tools/g7_arm_tracking.py

Step (shoulder +0.6 rad) and ramp (pan 0.3 rad/s x 3 s) through the REAL
contract (arm/joint_cmd -> agent shaper -> servo_target -> position
drives), comparing <ns>/arm/joint_state (commanded echo) against
<ns>/sim/arm_ground_truth (articulation). Records settle time, overshoot,
ramp lag, steady-state error. JointState feedback loops do NOT exist on
this robot — this measured gap IS the honesty statement behind the
'commanded' frame_id. Appends to rasptank_twin/g7_tracking.json.
Leaves the arm DISABLED at stow.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, 'rasptank_twin', 'g7_tracking.json')
NS = 'robot2'
STOW = {'arm_base_joint': 0.0, 'shoulder_joint': 0.0, 'elbow_joint': 1.366,
        'gripper_joint': 0.0, 'camera_tilt_joint': 0.0}


class G7(Node):
    def __init__(self):
        super().__init__('g7_arm_tracking')
        self.truth, self.echo = {}, {}
        self.truth_hist = []           # (t, dict)
        self.create_subscription(JointState, f'/{NS}/sim/arm_ground_truth',
                                 self._on_truth, 50)
        self.create_subscription(JointState, f'/{NS}/arm/joint_state',
                                 self._on_echo, 50)
        self.pub = self.create_publisher(JointState, f'/{NS}/arm/joint_cmd', 10)
        self.cli = self.create_client(SetBool, f'/{NS}/arm/enable')

    def _on_truth(self, m):
        d = dict(zip(m.name, m.position))
        self.truth.update(d)
        self.truth_hist.append((time.monotonic(), d))

    def _on_echo(self, m):
        self.echo.update(zip(m.name, m.position))

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def cmd(self, mapping):
        m = JointState()
        m.name = list(mapping)
        m.position = [float(v) for v in mapping.values()]
        self.pub.publish(m)

    def enable(self, on):
        fut = self.cli.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)


def main():
    argparse.ArgumentParser().parse_args()
    rclpy.init()
    n = G7()
    n.spin(3.0)
    if 'shoulder_joint' not in n.truth:
        print('FAIL: no arm ground truth — isaac session up?')
        return 1
    n.cli.wait_for_service(timeout_sec=5.0)
    n.enable(True)
    n.cmd(STOW)
    n.spin(3.0)

    # STEP: shoulder 0 -> 0.6.
    n.truth_hist.clear()
    t0 = time.monotonic()
    n.cmd({'shoulder_joint': 0.6})
    n.spin(4.0)
    settle_t, overshoot = None, 0.0
    for ts, d in n.truth_hist:
        if 'shoulder_joint' not in d:
            continue
        v = d['shoulder_joint']
        overshoot = max(overshoot, v - 0.6)
        if settle_t is None and abs(v - 0.6) < 0.05:
            settle_t = ts - t0
    sse_step = abs(n.truth['shoulder_joint'] - 0.6)
    print(f'G7 step (shoulder +0.6): settle(<0.05) '
          f'{settle_t:.2f} s, overshoot {overshoot:.3f} rad, '
          f'steady-state err {sse_step:.4f} rad' if settle_t is not None
          else 'G7 step: NEVER SETTLED')

    # RAMP: pan 0 -> 0.9 at 0.3 rad/s, streamed at 20 Hz.
    lag_samples = []
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        target = min(0.9, 0.3 * t)
        n.cmd({'arm_base_joint': target})
        n.spin(0.05)
        if t > 1.0:
            lag_samples.append(target - n.truth.get('arm_base_joint', 0.0))
        if target >= 0.9:
            break
    n.spin(2.0)
    sse_ramp = abs(n.truth['arm_base_joint'] - 0.9)
    ramp_lag = sum(lag_samples) / max(1, len(lag_samples))
    print(f'G7 ramp (pan 0.3 rad/s): mean lag {ramp_lag:.4f} rad '
          f'(~{ramp_lag/0.3*1000:.0f} ms), steady-state err {sse_ramp:.4f} rad')

    ok = (settle_t is not None and settle_t < 2.0 and overshoot < 0.1
          and sse_step < 0.05 and sse_ramp < 0.05)
    print('RESULT:', 'PASS' if ok else 'FAIL',
          '— the commanded-vs-truth gap is the recorded open-loop honesty '
          'number [measured in sim; drive gains are [estimate]]')

    rows = []
    if os.path.exists(OUT):
        rows = json.load(open(OUT))
    rows.append({'step_settle_s': settle_t, 'step_overshoot_rad': overshoot,
                 'step_sse_rad': sse_step, 'ramp_mean_lag_rad': ramp_lag,
                 'ramp_sse_rad': sse_ramp, 'pass': ok})
    json.dump(rows, open(OUT, 'w'), indent=2)
    print(f'row appended -> {OUT}')

    n.cmd(STOW)
    n.spin(3.0)
    n.enable(False)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
