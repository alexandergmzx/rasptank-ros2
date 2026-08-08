"""Description launch — STUB. Intended graph in comments.

Runs on the GROUND STATION (the Pi publishes no TF — architecture.md §3).

Intended nodes:
    robot_state_publisher
        robot_description := xacro rasptank.urdf.xacro
        frame_prefix      := <namespace>/          (robot2/ by default —
                             yahboomcar_multi frame convention)
Args:
    namespace   robot namespace and frame prefix (default robot2)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace / TF frame prefix.'),
    ])
