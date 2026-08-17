#!/usr/bin/env python3
"""G8 — interlock refuse-motion proof, ACTIVE, against GROUND TRUTH.
OI-05's SIM half: it validates the STACK's interlock semantics; the bench
half (the Pi's arm_bridge refusing on real hardware) stays OPEN.

    ROS_DOMAIN_ID=67 ./tools/g8_arm_interlock.py [--json out.json]

Runs on BOTH backends (truth = <ns>/sim/arm_ground_truth: fake_arm's
kinematic echo in 2d, the physics articulation in isaac). Proves every
clause of the freeze-in-place semantics (arm_model.py):
  1 cmd while DISABLED -> truth motion < tol over the watch window
  2 enable -> cmd tracks
  3 disable MID-RAMP -> frozen (no further drift)
  4 re-enable with NO fresh cmd -> no motion
Leaves the arm DISABLED at stow (session hygiene). Assumes a fresh session
(arm starts disabled); if a prior tool enabled it, the reset phase below
restores the premise first.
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
J = 'shoulder_joint'
TOL_STATIC = 0.01     # rad — "no motion"
TOL_FREEZE = 0.02     # rad of drift allowed AFTER the freeze settles
STOW = {'arm_base_joint': 0.0, 'shoulder_joint': 0.0, 'elbow_joint': 1.366,
        'gripper_joint': 0.0, 'camera_tilt_joint': 0.0}


class G8(Node):
    def __init__(self):
        super().__init__('g8_arm_interlock')
        self.truth = {}
        self.create_subscription(JointState, f'/{NS}/sim/arm_ground_truth',
                                 self._on_truth, 10)
        self.pub = self.create_publisher(JointState, f'/{NS}/arm/joint_cmd', 10)
        self.cli = self.create_client(SetBool, f'/{NS}/arm/enable')

    def _on_truth(self, m):
        self.truth.update(zip(m.name, m.position))

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def cmd(self, mapping):
        m = JointState()
        m.name = list(mapping)
        m.position = [float(v) for v in mapping.values()]
        self.pub.publish(m)

    def enable(self, on):
        fut = self.cli.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--json', default=None)
    args = ap.parse_args()

    rclpy.init()
    n = G8()
    n.spin(3.0)
    checks = []

    def check(name, ok, detail):
        checks.append({'clause': name, 'pass': bool(ok), 'detail': detail})
        print(f'  {"PASS" if ok else "FAIL"}  {name}: {detail}')

    if J not in n.truth:
        print('FAIL: no arm ground truth — is the session up?')
        return 1
    if not n.cli.wait_for_service(timeout_sec=5.0):
        print('FAIL: arm/enable service missing')
        return 1

    # Reset to a known premise: enabled -> stow -> settled -> DISABLED.
    n.enable(True)
    n.cmd(STOW)
    n.spin(3.0)
    n.enable(False)
    n.spin(0.5)

    # 1: disabled + cmd -> no motion.
    s0 = n.truth[J]
    n.cmd({J: 0.9})
    n.spin(4.0)
    d = abs(n.truth[J] - s0)
    check('1 refuse-while-disabled', d < TOL_STATIC,
          f'moved {d:.4f} rad (tol {TOL_STATIC})')

    # (clause 4a: the dropped command must not resurrect on enable — folded
    # into 2/4 below: enable, observe BEFORE any fresh command.)
    n.enable(True)
    n.spin(2.0)
    d = abs(n.truth[J] - s0)
    check('4a no-resurrect-on-enable', d < TOL_STATIC,
          f'moved {d:.4f} rad after enable, no fresh cmd')

    # 2: enabled + cmd -> tracks.
    n.cmd({J: 0.9})
    n.spin(3.0)
    reached = n.truth[J]
    check('2 tracks-when-enabled', abs(reached - 0.9) < 0.1,
          f'reached {reached:.3f} (target 0.9)')

    # 3: disable mid-ramp -> freeze.
    n.cmd({J: -0.5})
    n.spin(0.25)                     # mid-ramp (rate limit 3.5 rad/s)
    n.enable(False)
    n.spin(0.6)                      # let the freeze settle
    frozen = n.truth[J]
    mid_ramp = abs(frozen - reached) > 0.05 and abs(frozen - (-0.5)) > 0.05
    n.spin(3.0)
    drift = abs(n.truth[J] - frozen)
    check('3 freeze-mid-ramp', mid_ramp and drift < TOL_FREEZE,
          f'froze at {frozen:.3f} (between {reached:.2f} and -0.5: '
          f'{mid_ramp}), later drift {drift:.4f} rad')

    # 4: re-enable, no fresh cmd -> no motion.
    n.enable(True)
    n.spin(2.0)
    d = abs(n.truth[J] - frozen)
    check('4 no-jump-re-enable', d < TOL_STATIC, f'moved {d:.4f} rad')

    # Hygiene: stow, settle, disable.
    n.cmd(STOW)
    n.spin(3.0)
    n.enable(False)

    ok = all(c['pass'] for c in checks)
    print('RESULT:', 'PASS — OI-05 sim half exercised (bench half stays OPEN)'
          if ok else 'FAIL')
    if args.json:
        json.dump({'pass': ok, 'checks': checks}, open(args.json, 'w'), indent=2)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
