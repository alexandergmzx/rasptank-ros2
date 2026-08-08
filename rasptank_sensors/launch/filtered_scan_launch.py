"""Occlusion filter chain — STUB. Intended graph in comments. Runs on the Pi.

Filtering happens ON THE PI so that every consumer — the governor here and the
scan matcher / SLAM on the ground station — sees one identical masked scan;
splitting the mask across machines is how two components end up disagreeing
about what the lidar saw. laser_filters is released for Jazzy (binary, v2.0.9,
MAINTAINED — research-log 2026-08-07) and cheap: one C++ node.

Intended nodes:
    laser_filters/scan_to_scan_filter_chain
        in:  <ns>/scan            (raw, from lidar_launch.py)
        out: <ns>/scan_filtered
        params: param/scan_mask.yaml — chain of LaserScanSectorFilter entries,
                one per occluder (3 arm-support posts + arm stowed-down sector).
                ALL sector angles/ranges are UNMEASURED until the P1 static-bag
                measurement (OI-02); the yaml refuses to pretend otherwise.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace.'),
    ])
