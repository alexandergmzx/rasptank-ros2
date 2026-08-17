#!/usr/bin/env python3
"""G9 — the two-axis (pan x raise) occlusion envelope, Isaac backend, robot
STATIC. The coverage the pitch-only G4 proxy never had: which arm poses
put self-hits where, and which intrude into the governor's forward sector.

    ROS_DOMAIN_ID=67 ./tools/g9_arm_envelope.py

For each pose on a 5x5 grid (pan x raise, vendor-limit spans), commands the
pose through the real contract, waits for the shaper + drives to settle,
accumulates <ns>/scan for a few revolutions, and records the self-hit
sectors (rasptank_twin.occlusion_sectors — the G3'/P1 instrument's logic).
governor_forward_intrusion flags any sector overlapping the +/-45 deg
forward arc the governor stops on (stop_distance 0.35 m, governor.py) —
a raised, panned-forward arm hard-stopping the drive is conservative and
CORRECT; this map says exactly which poses do it. [sim-predicted]

Writes rasptank_twin/arm_occlusion_map.json. Leaves the arm stowed+disabled.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_srvs.srv import SetBool

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, 'rasptank_twin'))
from rasptank_twin.occlusion_sectors import (   # noqa: E402
    accumulate, new_accumulator, sectors_from_beams, total_occluded_deg,
)

OUT = os.path.join(REPO, 'rasptank_twin', 'arm_occlusion_map.json')
NS = 'robot2'
STOW = {'arm_base_joint': 0.0, 'shoulder_joint': 0.0, 'elbow_joint': 1.366,
        'gripper_joint': 0.0, 'camera_tilt_joint': 0.0}
PANS = [-0.9, -0.45, 0.0, 0.45, 0.9]        # within +/-1.024 [vendor source]
RAISES = [0.0, 0.2, 0.4, 0.6, 0.8]          # shoulder; elbow unfolds with it
FWD_LO, FWD_HI = -45.0, 45.0                # the governor's judged arc
SETTLE_S = 2.0
SAMPLE_S = 3.0


def elbow_for(raise_v):
    return 1.366 - 1.333 * raise_v          # 1.366 at stow -> ~0.3 raised


class G9(Node):
    def __init__(self):
        super().__init__('g9_arm_envelope')
        self.acc = None
        self.create_subscription(LaserScan, f'/{NS}/scan', self._on_scan,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(JointState, f'/{NS}/arm/joint_cmd', 10)
        self.cli = self.create_client(SetBool, f'/{NS}/arm/enable')

    def _on_scan(self, m):
        if self.acc is not None:
            accumulate(self.acc, m.angle_min, m.angle_increment,
                       m.ranges, m.range_min)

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


def forward_intrusion(sectors):
    return any(s['start_deg'] <= FWD_HI and s['end_deg'] >= FWD_LO
               for s in sectors)


def main():
    argparse.ArgumentParser().parse_args()
    rclpy.init()
    n = G9()
    if not n.cli.wait_for_service(timeout_sec=10.0):
        print('FAIL: arm/enable service missing — isaac session up?')
        return 1
    n.enable(True)

    # CLEAR-SPACE GUARD (added after the first run produced garbage): the
    # 0.30 m self-hit criterion assumes nothing legitimate is that close —
    # a robot parked near a wall (e.g. after a G4' polygon) makes room
    # geometry look like self-occlusion. The stow pose must reproduce
    # roughly the banked mask before the grid is worth sampling.
    n.cmd(STOW)
    n.spin(SETTLE_S)
    n.acc = new_accumulator()
    n.spin(SAMPLE_S)
    baseline = sectors_from_beams(n.acc)
    n.acc = None
    base_total = total_occluded_deg(baseline)
    if base_total > 60.0 or forward_intrusion(baseline):
        print(f'ABORT: stow baseline shows {base_total:.1f} deg occluded'
              f'{" + forward-arc hits" if forward_intrusion(baseline) else ""}'
              ' — the robot is NOT in clear space (respawn the twin at the '
              'arena origin; do not run G9 after a driving experiment).')
        n.enable(False)
        return 1
    print(f'clear-space guard: stow baseline {base_total:.1f} deg — OK')

    rows = []
    t_start = time.monotonic()
    for pan in PANS:
        for raise_v in RAISES:
            pose = dict(STOW)
            pose['arm_base_joint'] = pan
            pose['shoulder_joint'] = raise_v
            pose['elbow_joint'] = elbow_for(raise_v)
            n.cmd(pose)
            n.spin(SETTLE_S)
            n.acc = new_accumulator()
            n.spin(SAMPLE_S)
            sectors = sectors_from_beams(n.acc)
            n.acc = None
            row = {'pan': pan, 'raise': raise_v, 'elbow': round(elbow_for(raise_v), 3),
                   'sectors': sectors,
                   'total_occluded_deg': total_occluded_deg(sectors),
                   'governor_forward_intrusion': forward_intrusion(sectors)}
            rows.append(row)
            print(f'pan {pan:+.2f} raise {raise_v:.1f}: '
                  f'{len(sectors)} sectors, {row["total_occluded_deg"]:.1f} deg'
                  f'{"  << FORWARD-ARC INTRUSION" if row["governor_forward_intrusion"] else ""}')
    n.cmd(STOW)
    n.spin(3.0)
    n.enable(False)

    intr = [r for r in rows if r['governor_forward_intrusion']]
    out = {'grid': {'pans': PANS, 'raises': RAISES},
           'settle_s': SETTLE_S, 'sample_s': SAMPLE_S,
           'poses': rows,
           'forward_intrusion_poses': [
               {'pan': r['pan'], 'raise': r['raise']} for r in intr],
           'note': '[sim-predicted] — the twin authors its own lidar frame '
                   '(A15); pose-grid map, static robot, empty arena'}
    json.dump(out, open(OUT, 'w'), indent=2)
    print(f'\n{len(rows)} poses in {time.monotonic()-t_start:.0f} s; '
          f'{len(intr)} intrude into the governor forward arc')
    print(f'map -> {OUT}')
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
