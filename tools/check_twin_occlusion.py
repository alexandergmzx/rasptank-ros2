#!/usr/bin/env python3
"""G3 / P1 instrument: which angular sectors of robot2's scan are SELF-HITS?

    ROS_DOMAIN_ID=67 ./tools/check_twin_occlusion.py --seconds 12
    ./tools/check_twin_occlusion.py --bag p1_occlusion_bag --topic /robot2/scan

Robot must be STATIC. Samples /robot2/scan, accumulates per-beam range
statistics, and reports contiguous sectors whose median range is below
--self-range (default 0.30 m — the posts and stowed arm sit within 0.17 m
of the lidar axis; nothing legitimate in an empty arena is that close).

This tool is deliberately source-agnostic: run it live against the Isaac
twin (G3, [sim-predicted]), or with --bag against a static hardware/twin
recording (P1, [bag-measured]) — same accumulation logic either way, no
rclpy node needed for the bag path since QoS is irrelevant to a direct
read. Diff either run's table against scan_mask.yaml ([mask-encoded]) —
the three-way check architecture.md §6 promises.
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# Accumulation/sector logic extracted to rasptank_twin.occlusion_sectors at
# the rebuild (2026-08-16) so G9/G10 share it and it is UNIT-TESTED (M-14);
# the two no-return encodings note (+inf vs Isaac's -1.0 [measured
# 2026-08-08]) lives in that module now.
from rasptank_twin.occlusion_sectors import (      # noqa: E402
    accumulate, new_accumulator, sectors_from_beams, total_occluded_deg,
)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/robot2/scan')
    ap.add_argument('--seconds', type=float, default=12.0)
    ap.add_argument('--self-range', type=float, default=0.30)
    ap.add_argument('--bag', default=None,
                     help='rosbag2 dir; read directly, no live subscription '
                          '(--seconds ignored)')
    ap.add_argument('--storage-id', default=None,
                     help='override bag storage_id auto-detect from metadata.yaml')
    ap.add_argument('--json', default=None,
                     help='also write the sector table as JSON (G10/G9 input)')
    args = ap.parse_args()

    beams = new_accumulator()     # angle_deg -> [ranges]
    meta = {}

    def cb(msg):
        meta['n'] = len(msg.ranges)
        meta['range_min'] = msg.range_min
        accumulate(beams, msg.angle_min, msg.angle_increment,
                   msg.ranges, msg.range_min)

    if args.bag:
        from _bagread import iter_bag_messages
        n = 0
        for msg in iter_bag_messages(args.bag, args.topic, LaserScan, args.storage_id):
            cb(msg)
            n += 1
        print(f'{n} messages read from bag {args.bag}, topic {args.topic}')
    else:
        rclpy.init()
        node = Node('occlusion_check')
        node.create_subscription(LaserScan, args.topic, cb, qos_profile_sensor_data)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()

    if not beams:
        src = f'bag {args.bag}' if args.bag else args.topic
        print(f'NO scans on {src}')
        return 1

    sectors = sectors_from_beams(beams, self_range=args.self_range)
    n_hits = sum(s['beams'] for s in sectors)
    print(f'{len(beams)} beam angles sampled, {meta.get("n")} beams/scan; '
          f'{n_hits} self-hit beams (median < {args.self_range} m)')
    if args.json:
        with open(args.json, 'w') as f:
            json.dump({'sectors': sectors, 'beams_per_scan': meta.get('n'),
                       'self_range': args.self_range,
                       'total_occluded_deg': total_occluded_deg(sectors)},
                      f, indent=2)
        print(f'json -> {args.json}')
    if not sectors:
        print('no self-hit sectors')
        return 0

    print(f'\n{len(sectors)} contiguous self-hit sector(s):')
    print(f'{"start_deg":>10} {"end_deg":>9} {"width":>7} {"med_range_m":>12} {"min_m":>7}')
    for s in sectors:
        m = s['median_range_m']
        label = f'{m:>12.3f}' if m >= 0 else '   <range_min'
        print(f'{s["start_deg"]:>10.1f} {s["end_deg"]:>9.1f} '
              f'{s["width_deg"]:>7.1f} {label} {s["min_range_m"]:>7.3f}')
    total = total_occluded_deg(sectors)
    print(f'\ntotal occluded: {total:.1f} deg of 360 '
          f'({100 * total / 360:.1f}%); usable FOV {360 - total:.1f} deg')
    return 0


if __name__ == '__main__':
    sys.exit(main())
