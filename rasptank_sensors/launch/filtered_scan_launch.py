"""Occlusion filter chain: <ns>/scan -> <ns>/scan_filtered. Runs on the Pi —
and, until the robot exists, at the SAME seam in both simulation backends
(fleet_bringup robot2_sim_bringup_launch.py includes this file), which is
what makes the mask's behavior a measured thing before hardware day.

Filtering happens ON THE PI so every consumer — the governor onboard and the
matcher/SLAM on the ground station — sees ONE identical masked scan;
splitting the mask across machines is how two components end up disagreeing
about what the lidar saw. laser_filters is released for Jazzy (binary,
v2.0.9, MAINTAINED — research-log 2026-08-07): one C++ node.

Mask numbers: param/scan_mask.yaml — [sim-predicted] from G3 since session 6;
[bag-measured] replacements land at P1 (OI-02). The input topic is an
argument so the Isaac backend can interpose its FlatScan normalizer
(twin_scan_conditioner) upstream of the chain.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    mask = os.path.join(get_package_share_directory('rasptank_sensors'),
                        'param', 'scan_mask.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace.'),
        DeclareLaunchArgument('input_topic', default_value='scan',
                              description='Raw (or conditioned) scan topic, '
                              'relative to the namespace.'),
        Node(
            package='laser_filters', executable='scan_to_scan_filter_chain',
            name='scan_filter_chain',
            namespace=LaunchConfiguration('namespace'), output='screen',
            parameters=[mask],
            remappings=[('scan', LaunchConfiguration('input_topic')),
                        ('scan_filtered', 'scan_filtered')],
        ),
    ])
