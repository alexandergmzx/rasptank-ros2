"""Safety launch — STUB. Intended graph in comments. Runs on the Pi.

Intended nodes (namespace from arg):
    cmd_vel_governor    <ns>/cmd_vel_raw + <ns>/scan_filtered -> <ns>/cmd_vel
    cmd_vel_deadman     separate process watching <ns>/cmd_vel

Mirrors yahboomcar_safety/safety_launch.py's argument surface (stop_distance,
slow_distance, max_speed, max_yaw, max_yaw_near, max_reverse_speed, deadman,
deadman_timeout) — all values [estimate] for this chassis until P2.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace.'),
        DeclareLaunchArgument('deadman', default_value='true',
                              description='Start the deadman (never false on a floor).'),
    ])
