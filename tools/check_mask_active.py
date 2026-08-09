#!/usr/bin/env python3
"""Track-C gate instrument: is the occlusion mask DEMONSTRABLY active?

    ROS_DOMAIN_ID=67 ./tools/check_mask_active.py --seconds 12
    ./tools/check_mask_active.py --bag some_bag --raw /robot2/scan --filtered /robot2/scan_filtered

Reads the sectors from scan_mask.yaml (the single mask source), then samples
the raw and filtered streams and answers, per sector and per revolution:

  raw_evidence    beams in the sector showing the occluder — a finite return
                  inside the mask's range window, OR a no-return marker
                  (non-finite / below range_min / Isaac's -1.0): on a static
                  robot in a WALLED arena, a beam that sees nothing is a beam
                  something blocked.
  filtered_valid  finite returns inside the window that SURVIVED the filter —
                  the number the mask exists to make zero.

PASS = every sector shows raw evidence and zero surviving returns, and the
filtered stream is actually flowing (a chain publishing nothing would
trivially 'mask' everything — the QoS trap; check_rasptank_contract.py owns
the QoS assertion, this tool owns liveness + effect).

Works against both backends unchanged; against hardware bags at P1 it becomes
the [bag-measured] column of the same three-way check.
"""
import argparse
import math
import os
import sys
import time
from collections import defaultdict

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

DEFAULT_MASK = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            'rasptank_sensors', 'param', 'scan_mask.yaml')


def load_sectors(path):
    with open(path) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    out = []
    for key in sorted(params):
        p = params[key].get('params', {})
        if 'angle_min' in p:
            out.append({'name': params[key].get('name', key),
                        'lo': p['angle_min'], 'hi': p['angle_max'],
                        'r_max': p['range_max']})
    return out


class Accumulator:
    """Plain per-scan stats accumulator — no rclpy dependency, so it works
    identically fed from a live subscription or a bag replay."""

    def __init__(self, sectors):
        self.sectors = sectors
        self.stats = {t: defaultdict(int) for t in ('raw', 'filt')}
        self.scans = {'raw': 0, 'filt': 0}

    def on_scan(self, msg, which):
        self.scans[which] += 1
        st = self.stats[which]
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            for s in self.sectors:
                if s['lo'] <= a <= s['hi']:
                    finite = math.isfinite(r)
                    valid_hit = finite and msg.range_min <= r <= s['r_max']
                    no_return = (not finite) or r < msg.range_min
                    if valid_hit:
                        st[(s['name'], 'valid_in_window')] += 1
                    if valid_hit or no_return:
                        st[(s['name'], 'evidence')] += 1


class Sampler(Node):
    """Live-mode only: wraps an Accumulator with rclpy subscriptions."""

    def __init__(self, raw_topic, filt_topic, sectors):
        super().__init__('mask_active_check')
        self.acc = Accumulator(sectors)
        self.create_subscription(LaserScan, raw_topic,
                                 lambda m: self.acc.on_scan(m, 'raw'),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, filt_topic,
                                 lambda m: self.acc.on_scan(m, 'filt'),
                                 qos_profile_sensor_data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--raw', default='/robot2/scan')
    ap.add_argument('--filtered', default='/robot2/scan_filtered')
    ap.add_argument('--mask', default=DEFAULT_MASK)
    ap.add_argument('--seconds', type=float, default=12.0)
    ap.add_argument('--bag', default=None,
                     help='rosbag2 dir with BOTH --raw and --filtered topics; '
                          'read directly, no live subscription (--seconds ignored)')
    ap.add_argument('--storage-id', default=None,
                     help='override bag storage_id auto-detect from metadata.yaml')
    args = ap.parse_args()

    sectors = load_sectors(args.mask)
    if not sectors:
        print(f'NO sectors in {args.mask} — nothing to check')
        return 1
    total_width = sum(math.degrees(s['hi'] - s['lo']) for s in sectors)

    if args.bag:
        from _bagread import iter_bag_messages
        acc = Accumulator(sectors)
        for which, topic in (('raw', args.raw), ('filt', args.filtered)):
            for msg in iter_bag_messages(args.bag, topic, LaserScan, args.storage_id):
                acc.on_scan(msg, which)
        print(f'bag {args.bag}: {acc.scans["raw"]} raw / {acc.scans["filt"]} filtered messages')
        elapsed = None
    else:
        rclpy.init()
        node = Sampler(args.raw, args.filtered, sectors)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()
        acc = node.acc
        elapsed = args.seconds

    n_raw, n_filt = acc.scans['raw'], acc.scans['filt']
    if elapsed is not None:
        print(f'{n_raw} raw / {n_filt} filtered scans in {elapsed:.0f} s '
              f'({n_raw / elapsed:.2f} / {n_filt / elapsed:.2f} Hz)')
    if n_raw == 0 or n_filt == 0:
        print('FAIL: a stream is silent — check QoS (the RELIABLE-sub-on-'
              'BEST_EFFORT trap) and that the chain is up')
        return 1

    ok = True
    print(f'\n{"sector":>22} {"width":>7} {"raw evid/rev":>13} '
          f'{"filt valid/rev":>15}')
    for s in sectors:
        raw_ev = acc.stats['raw'][(s['name'], 'evidence')] / n_raw
        filt_valid = acc.stats['filt'][(s['name'], 'valid_in_window')] / n_filt
        width = math.degrees(s['hi'] - s['lo'])
        verdict = ''
        if raw_ev < 1.0:
            verdict, ok = '  <- NO RAW EVIDENCE', False
        if filt_valid > 0.0:
            verdict, ok = '  <- SURVIVORS', False
        print(f'{s["name"]:>22} {width:>6.1f}° {raw_ev:>13.1f} '
              f'{filt_valid:>15.2f}{verdict}')

    print(f'\nmasked total {total_width:.1f}° of 360° '
          f'({100 * total_width / 360:.1f}%) -> usable FOV '
          f'{360 - total_width:.1f}° [sim-predicted mask]')
    print('PASS: mask demonstrably active' if ok else 'FAIL — see rows above')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
