"""Base launch — STUB. Intended graph in comments. Runs on the Pi.

Intended nodes (namespace from arg, default robot2):
    motor_bridge   subs <ns>/cmd_vel (the GOVERNED topic — never <ns>/cmd_vel_raw)
    arm_bridge     disabled at start; only after P4 (see arm_bridge_node.py)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace.'),
    ])
