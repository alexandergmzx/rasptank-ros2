"""RPLIDAR C1 driver launch. Runs on the Pi.

[implemented, UNVERIFIED on hardware]: sllidar_ros2 is source-built on the Pi
(not in rosdistro — research-log 2026-08-07; Jazzy/arm64 build is OI-09), so
this launch cannot even be smoke-run on the dev machine. Every parameter
below is pinned to its provenance; P0 measures the real scan rate.

    ros2 launch rasptank_sensors lidar_launch.py namespace:=robot2

Vendor figures for the C1: 12 m range, 5000 samples/s, 0.05 m blind range
[vendor claim]; scan rate unstated on the product page — MEASURE at P0.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    ns = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace / frame prefix.'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyAMA0',
                              description='C1 serial device (PL011; '
                              'dtoverlay=disable-bt frees it [verified]).'),
        Node(
            package='sllidar_ros2', executable='sllidar_node',
            name='sllidar_node', namespace=ns, output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('serial_port'),
                # [verified against upstream sllidar_c1_launch.py]
                'serial_baudrate': 460800,
                'frame_id': [ns, '/laser_frame'],
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'Standard',
            }],
            # Publishes <ns>/scan; consumers use <ns>/scan_filtered from the
            # filter chain (filtered_scan_launch.py) — never the raw topic.
        ),
    ])
