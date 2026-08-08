"""Lidar launch — STUB. Intended graph in comments. Runs on the Pi.

Intended nodes:
    sllidar_ros2/sllidar_node        (upstream driver, source-built — not in
                                      rosdistro, research-log 2026-08-07)
        channel_type:     serial
        serial_port:      /dev/ttyAMA0      [verified: PL011 via
                                             dtoverlay=disable-bt, data on
                                             GPIO14/15, 5V from the freed
                                             ultrasonic port]
        serial_baudrate:  460800            [verified against upstream
                                             sllidar_c1_launch.py]
        scan_mode:        Standard
        angle_compensate: true
        frame_id:         <prefix>laser_frame
        topic:            <ns>/scan         (raw — consumers use the FILTERED
                                             topic, see filtered_scan_launch.py)

Vendor figures for the C1: 12 m range, 5000 samples/s, 0.05 m blind range
[vendor claim]; scan rate unstated on the product page — MEASURE at P0.
Jazzy/arm64 build of sllidar_ros2 is UNVERIFIED — OI-09.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace / frame prefix.'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyAMA0',
                              description='C1 serial device (PL011).'),
    ])
