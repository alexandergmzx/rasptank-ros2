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
import math
import sys
import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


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
    args = ap.parse_args()

    beams = defaultdict(list)     # angle_deg -> [ranges]
    meta = {}

    def cb(msg):
        inc = math.degrees(msg.angle_increment)
        a0 = math.degrees(msg.angle_min)
        meta['n'] = len(msg.ranges)
        meta['range_min'] = msg.range_min
        for i, r in enumerate(msg.ranges):
            a = round(a0 + i * inc, 2)
            # TWO no-return encodings, both must count as candidate self-hits
            # on a static robot in a WALLED arena (nothing legitimate is
            # invisible indoors): real drivers + the 2D sim publish +inf;
            # Isaac's FlatScan publishes -1.0 [measured 2026-08-08] — finite,
            # so an isfinite() filter alone silently misclassifies it.
            if not math.isfinite(r) or r < msg.range_min:
                beams[a].append(-1.0)          # normalized no-return marker
            else:
                beams[a].append(r)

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

    def med(v):
        s = sorted(v)
        return s[len(s) // 2]

    hits = sorted((a, med(rs), min(rs)) for a, rs in beams.items()
                  if med(rs) < args.self_range)   # includes normalized -1.0
    print(f'{len(beams)} beam angles sampled, {meta.get("n")} beams/scan; '
          f'{len(hits)} self-hit beams (median < {args.self_range} m)')
    if not hits:
        print('no self-hit sectors')
        return 0

    # Group into contiguous sectors (gap > 2 deg splits).
    sectors, cur = [], [hits[0]]
    for h in hits[1:]:
        if h[0] - cur[-1][0] <= 2.0:
            cur.append(h)
        else:
            sectors.append(cur)
            cur = [h]
    sectors.append(cur)
    print(f'\n{len(sectors)} contiguous self-hit sector(s):')
    print(f'{"start_deg":>10} {"end_deg":>9} {"width":>7} {"med_range_m":>12} {"min_m":>7}')
    for sec in sectors:
        a_lo, a_hi = sec[0][0], sec[-1][0]
        meds = [s[1] for s in sec]
        mins = [s[2] for s in sec]
        m = med(meds)
        label = f'{m:>12.3f}' if m >= 0 else '   <range_min'
        print(f'{a_lo:>10.1f} {a_hi:>9.1f} {a_hi - a_lo:>7.1f} '
              f'{label} {min(mins):>7.3f}')
    total = sum(sec[-1][0] - sec[0][0] for sec in sectors)
    print(f'\ntotal occluded: {total:.1f} deg of 360 '
          f'({100 * total / 360:.1f}%); usable FOV {360 - total:.1f} deg')
    return 0


if __name__ == '__main__':
    sys.exit(main())
