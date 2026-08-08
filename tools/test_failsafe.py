#!/usr/bin/env python3
"""Does the simulated RaspTank stop when its command path DIES?

    ./tools/test_failsafe.py                  # both cases + the without-deadman control
    ./tools/test_failsafe.py --negative-test  # prove this tool can FAIL

Port of the MicroROS test_failsafe.py pattern to the RaspTank sim. Same
verdict classes as the Yahboom suite, which is the parity gate:

  control: publisher ceases, NO deadman   -> expect STILL DRIVING (the
           simulated motor layer latches — the conservative model)
  case 1:  publisher ceases, deadman up   -> expect STOP, bracket measured
  case 2:  governor SIGKILLed mid-motion, -> expect STOP via deadman, bracket
           deadman up                        measured (kill by process GROUP:
                                             `ros2 run` spawns a child)

Differences from the original, each dictated by the architecture:
  * The motion witness is <ns>/sim/ground_truth (100 Hz), because NO ODOMETRY
    EXISTS on this robot (D-05). Sim-only channel, so this suite is sim-only —
    exactly as intended until P2 does it on hardware with the tracks elevated.
  * Everything runs on an ISOLATED domain (default 69) spawned by this tool;
    it refuses to run if anything already answers there.
  * Case "agent frozen" has no analogue: there is no micro-ROS agent in this
    architecture — the WiFi-loss case is cmd_vel_raw starving, which is the
    governor's cmd_timeout path, measured separately (P2 on hardware; the
    stale-cmd logic is unit-tested meanwhile).

Results go to rasptank_safety/failsafe_report_sim.json — the _sim suffix is
load-bearing (a MicroROS audit found a sim run silently overwriting hardware
evidence; the split file scheme is the fix, inherited here).
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from datetime import datetime

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPORT_SIM = os.path.join(REPO, 'rasptank_safety', 'failsafe_report_sim.json')

NS = '/robot2'
MOVING = 0.05
AT_REST = 0.02
N_REST = 5           # ground truth is 100 Hz; require 50 ms of sustained rest


def spawn(cmd, env):
    return subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            preexec_fn=os.setsid)      # own process group


def kill_group(proc, sig=signal.SIGKILL):
    try:
        os.killpg(os.getpgid(proc.pid), sig)
    except ProcessLookupError:
        pass


def find_rest(samples, t_ref, timeout):
    """First sustained at-rest run after t_ref -> (lo, hi) bracket or None."""
    after = [s for s in samples if s[0] >= t_ref]
    for i in range(len(after) - N_REST + 1):
        run = after[i:i + N_REST]
        if all(abs(vx) <= AT_REST and abs(wz) <= AT_REST for _, vx, wz in run):
            hi = run[0][0] - t_ref
            if hi > timeout:
                return None
            prev = [s[0] for s in after[:i]
                    if abs(s[1]) > AT_REST or abs(s[2]) > AT_REST]
            lo = (max(prev) - t_ref) if prev else 0.0
            return (max(0.0, lo), hi)
    return None


class Harness:
    """One isolated graph: fake robot [+ governor] [+ deadman] + a monitor."""

    def __init__(self, domain, with_governor, with_deadman, attach=False):
        import rclpy
        from nav_msgs.msg import Odometry
        self.rclpy = rclpy
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
        self.procs = {}
        if not attach:
            self.procs['fake'] = spawn(
                ['ros2', 'run', 'rasptank_sim', 'fake_rasptank',
                 '--ros-args', '-r', f'__ns:={NS}'], env)
        # attach=True (G2, Isaac twin): the robot is ALREADY on the domain —
        # the twin runner publishes the same seam; spawn only safety nodes.
        if with_governor:
            self.procs['governor'] = spawn(
                ['ros2', 'run', 'rasptank_safety', 'cmd_vel_governor',
                 '--ros-args', '-r', f'__ns:={NS}'], env)
            if attach:
                # The governor eats scan_filtered; on the twin that topic
                # comes from the conditioner, which the harness must supply
                # when the full stack is down (the governor correctly fails
                # closed without it — measured: case 2 'never started moving').
                self.procs['conditioner'] = spawn(
                    ['ros2', 'run', 'rasptank_twin', 'twin_scan_conditioner',
                     '--ros-args', '-r', f'__ns:={NS}'], env)
        if with_deadman:
            self.procs['deadman'] = spawn(
                ['ros2', 'run', 'rasptank_safety', 'cmd_vel_deadman',
                 '--ros-args', '-r', f'__ns:={NS}'], env)

        os.environ['ROS_DOMAIN_ID'] = str(domain)
        rclpy.init()
        self.node = rclpy.create_node('failsafe_monitor')
        self.samples = []
        self.node.create_subscription(Odometry, f'{NS}/sim/ground_truth',
                                      self._on_truth, 10)
        from geometry_msgs.msg import Twist
        self.Twist = Twist
        self.pub_raw = self.node.create_publisher(Twist, f'{NS}/cmd_vel_raw', 10)
        self.pub_direct = self.node.create_publisher(Twist, f'{NS}/cmd_vel', 10)

    def _on_truth(self, msg):
        self.samples.append((time.monotonic(), msg.twist.twist.linear.x,
                             msg.twist.twist.angular.z))

    def spin_for(self, seconds, command=None, direct=False):
        """Spin, optionally publishing `command` (vx) at 10 Hz."""
        end = time.monotonic() + seconds
        next_pub = 0.0
        while time.monotonic() < end:
            if command is not None and time.monotonic() >= next_pub:
                t = self.Twist()
                t.linear.x = command
                (self.pub_direct if direct else self.pub_raw).publish(t)
                next_pub = time.monotonic() + 0.1
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def is_moving(self, window=0.5):
        recent = [s for s in self.samples if s[0] >= time.monotonic() - window]
        return any(abs(vx) > MOVING or abs(wz) > MOVING for _, vx, wz in recent)

    def teardown(self):
        # Zero first, THEN kill — the order the MicroROS runaway taught.
        for _ in range(5):
            self.pub_direct.publish(self.Twist())
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
        for p in self.procs.values():
            kill_group(p)
        self.node.destroy_node()
        self.rclpy.shutdown()


def run_case(name, domain, with_governor, with_deadman, kill_target,
             speed, stop_timeout, expect_stop, direct, attach=False):
    h = Harness(domain, with_governor, with_deadman, attach=attach)
    result = {'case': name, 'deadman_active': with_deadman,
              'governor_active': with_governor,
              'motor_layer_watchdog': 'none (modelled, conservative — P0 measures)'}
    try:
        h.spin_for(3.0)                       # let discovery settle
        h.spin_for(2.0, command=speed, direct=direct)
        if not h.is_moving():
            result['verdict'] = 'ERROR: never started moving'
            return result

        t_ref = time.monotonic()
        if kill_target:
            kill_group(h.procs[kill_target])  # SIGKILL, uncatchable
        # stop publishing either way: `command=None` from here on
        h.spin_for(stop_timeout + 1.0)

        bracket = find_rest(h.samples, t_ref, stop_timeout)
        still = h.is_moving()
        if bracket and not still:
            result['verdict'] = 'STOPPED'
            result['bracket_ms'] = [round(bracket[0] * 1e3), round(bracket[1] * 1e3)]
        else:
            result['verdict'] = 'STILL DRIVING'
        result['as_expected'] = (result['verdict'] == 'STOPPED') == expect_stop
        return result
    finally:
        h.teardown()
        time.sleep(1.0)                       # let the domain drain


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.15)
    ap.add_argument('--stop-timeout', type=float, default=3.0)
    ap.add_argument('--domain', type=int, default=69)
    ap.add_argument('--negative-test', action='store_true')
    ap.add_argument('--attach', action='store_true',
                    help='robot already on the domain (Isaac twin, G2): do not '
                         'spawn fake_rasptank, do not require a free domain')
    args = ap.parse_args()

    # Refuse a busy domain: this tool spawns and SIGKILLs processes.
    # --no-daemon: the ros2 daemon CACHES nodes this tool SIGKILLed on a
    # previous run and reports them alive [observed 2026-08-07] — a stale
    # cache must not read as a busy domain.
    probe = subprocess.run(
        ['ros2', 'node', 'list', '--no-daemon'], capture_output=True, text=True,
        env=dict(os.environ, ROS_DOMAIN_ID=str(args.domain)), timeout=30)
    if probe.stdout.strip() and not args.attach:
        print(f'domain {args.domain} is busy: {probe.stdout.split()}; refusing')
        return 2

    if args.negative_test:
        # Command motion the whole time; the detector must NOT report a stop.
        h = Harness(args.domain, with_governor=False, with_deadman=False)
        try:
            h.spin_for(3.0)
            h.spin_for(2.0, command=args.speed, direct=True)
            t_ref = time.monotonic()
            h.spin_for(2.0, command=args.speed, direct=True)
            bracket = find_rest(h.samples, t_ref, args.stop_timeout)
            ok = bracket is None and h.is_moving()
            print('negative test:', 'PASS (no false stop)' if ok else 'FAIL')
            return 0 if ok else 1
        finally:
            h.teardown()

    cases = [
        # (name, governor, deadman, kill, expect_stop, direct-publish)
        ('control: publisher ceases, no deadman', False, False, None, False, True),
        ('case 1: publisher ceases, deadman up', False, True, None, True, True),
        ('case 2: governor SIGKILLed, deadman up', True, True, 'governor', True, False),
    ]
    results = []
    for name, gov, dead, kill, expect, direct in cases:
        print(f'--- {name}')
        r = run_case(name, args.domain, gov, dead, kill,
                     args.speed, args.stop_timeout, expect, direct,
                     attach=args.attach)
        print(f'    {r["verdict"]}'
              + (f' in {r["bracket_ms"]} ms' if 'bracket_ms' in r else '')
              + ('  [as expected]' if r.get('as_expected') else '  [UNEXPECTED]'))
        results.append(r)

    report = {
        'generated': datetime.now().isoformat(timespec='seconds'),
        'environment': 'SIMULATION (fake_rasptank; latching motor layer modelled)',
        'witness': f'{NS}/sim/ground_truth @ 100 Hz — no odometry exists (D-05)',
        'results': results,
    }
    os.makedirs(os.path.dirname(REPORT_SIM), exist_ok=True)
    with open(REPORT_SIM, 'w') as f:
        json.dump(report, f, indent=2)
    print(f'\nreport -> {REPORT_SIM}')

    ok = all(r.get('as_expected') for r in results)
    print('verdict class parity with the Yahboom suite:',
          'MATCH' if ok else 'MISMATCH')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
