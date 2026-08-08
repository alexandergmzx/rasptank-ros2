#!/usr/bin/env python3
"""Scan conditioner for the Isaac backend — the twin's laser_filters stand-in.

    ros2 run rasptank_twin twin_scan_conditioner --ros-args -r __ns:=/robot2

    sub  <ns>/scan           (Isaac RTX FlatScan, raw)
    pub  <ns>/scan_filtered  (the contract topic every consumer uses)

WHY THIS EXISTS (G2 findings, 2026-08-08, both [measured]):
  * Isaac's FlatScan emits 499 beams whose angle metadata implies 500 —
    Karto/slam_toolbox REJECTS every such scan ("LaserRangeScan contains
    499 range readings, expected 500") and the map silently never builds.
    Fixed by recomputing angle_max from the actual beam count.
  * Isaac encodes no-return as -1.0 — FINITE, unlike the +inf real drivers
    and the 2D sim publish. The fleet matcher happens to drop it (its
    range_min guard), but any consumer filtering on isfinite() alone would
    ingest garbage. Normalized to +inf here.

ARCHITECTURAL HONESTY: on the real robot2, scan_filtered is produced by the
Pi's laser_filters chain sitting between driver and consumers — this node
occupies the SAME seam for the Isaac backend, and will carry the OI-02
sector mask when P1 fills it. The 2D backend keeps publishing its own
scan_filtered (its sectors parameter is the mask model there).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class TwinScanConditioner(Node):
    def __init__(self):
        super().__init__('twin_scan_conditioner')
        self.pub = self.create_publisher(LaserScan, 'scan_filtered',
                                         qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self._on_scan,
                                 qos_profile_sensor_data)
        self._warned = False
        self.get_logger().info(
            'twin scan conditioner up: -1.0 no-returns -> +inf, angle_max '
            'recomputed from beam count (Isaac FlatScan emits N-1 beams with '
            'N-beam metadata [measured 2026-08-08]). Mask hook awaits OI-02.')

    def _on_scan(self, msg: LaserScan):
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_increment = msg.angle_increment
        n = len(msg.ranges)
        # Metadata must describe the beams actually present, or Karto drops
        # the whole scan.
        out.angle_max = msg.angle_min + (n - 1) * msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = [r if (math.isfinite(r) and r >= msg.range_min)
                      else float('inf') for r in msg.ranges]
        if msg.intensities and len(msg.intensities) == n:
            out.intensities = msg.intensities
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = TwinScanConditioner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
