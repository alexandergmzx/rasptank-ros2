#!/usr/bin/env python3
"""G4 metric: matcher stability with the arm stowed vs sweeping. Run twice.

    ROS_DOMAIN_ID=67 ./tools/g4_arm_metric.py --label stowed
    (restart twin with --animate-arm, restart the stack)
    ROS_DOMAIN_ID=67 ./tools/g4_arm_metric.py --label sweeping

Needs the robot2 stack (backend:=isaac) live. Drives the standard polygon
for --seconds while recording:

  * matcher OUTPUT RATE — the matcher withholds degenerate matches, so a
    moving occluder that wrecks conditioning shows up as dropped output
  * matcher covariance (mean of xx, yy, yaw-yaw over the window)
  * displacement-delta error: over every 5 s window, | |d_matcher| -
    |d_truth| | — frame-alignment-free, so it survives the matcher starting
    from a different origin than the twin

Appends a labelled row to rasptank_twin/g4_results.json; the two-row diff
is the number D-07's confirm-or-reopen review reads.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

NS = '/robot2'
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, 'rasptank_twin', 'g4_results.json')


class G4(Node):
    def __init__(self):
        super().__init__('g4_arm_metric')
        self.matcher = []      # (t, x, y)
        self.covs = []
        self.truth = []        # (t, x, y)
        self.create_subscription(Odometry, f'{NS}/odom_laser', self._m, 20)
        self.create_subscription(Odometry, f'{NS}/sim/ground_truth', self._t, 20)
        self.pub = self.create_publisher(Twist, f'{NS}/cmd_vel_raw', 10)

    def _m(self, m):
        p = m.pose.pose.position
        self.matcher.append((time.monotonic(), p.x, p.y))
        c = m.pose.covariance
        self.covs.append((c[0], c[7], c[35]))

    def _t(self, m):
        p = m.pose.pose.position
        self.truth.append((time.monotonic(), p.x, p.y))


def disp(series, t0, t1):
    a = min(series, key=lambda s: abs(s[0] - t0))
    b = min(series, key=lambda s: abs(s[0] - t1))
    return math.hypot(b[1] - a[1], b[2] - a[2])


def pct(v, q):
    if not v:
        return None
    s = sorted(v)
    return s[min(len(s) - 1, int(q * len(s)))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--seconds', type=float, default=90.0)
    args = ap.parse_args()

    rclpy.init()
    g = G4()
    t0 = time.monotonic()
    t_end = t0 + args.seconds
    phase_end, phase = 0.0, 'turn'
    try:
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now >= phase_end:
                phase = 'forward' if phase == 'turn' else 'turn'
                phase_end = now + (4.0 if phase == 'forward' else 2.5)
            t = Twist()
            if phase == 'forward':
                t.linear.x = 0.15
            else:
                t.angular.z = 0.6
            g.pub.publish(t)
            rclpy.spin_once(g, timeout_sec=0.05)
    finally:
        for _ in range(10):
            g.pub.publish(Twist())
            rclpy.spin_once(g, timeout_sec=0.02)

    elapsed = time.monotonic() - t0
    errs = []
    w = 5.0
    ts = t0 + w
    while ts + w <= t0 + elapsed and g.matcher and g.truth:
        dm = disp(g.matcher, ts, ts + w)
        dt_ = disp(g.truth, ts, ts + w)
        errs.append(abs(dm - dt_))
        ts += w
    row = {
        'label': args.label,
        'seconds': round(elapsed, 1),
        'matcher_msgs': len(g.matcher),
        'matcher_hz': round(len(g.matcher) / elapsed, 2),
        'cov_mean_xx_yy_yawyaw': [round(sum(c[i] for c in g.covs) / max(1, len(g.covs)), 8)
                                  for i in range(3)],
        'disp_err_5s_median_m': pct(errs, 0.5),
        'disp_err_5s_p95_m': pct(errs, 0.95),
        'windows': len(errs),
    }
    rows = []
    if os.path.exists(OUT):
        rows = json.load(open(OUT))
    rows.append(row)
    json.dump(rows, open(OUT, 'w'), indent=2)
    print(json.dumps(row, indent=2))

    g.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
