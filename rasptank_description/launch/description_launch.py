"""robot_state_publisher for the RaspTank — un-stubbed at the rebuild
(2026-08-16; the stub had declared only a namespace arg since session 5).

Runs on the GROUND STATION only (the Pi broadcasts no TF — D-02/D-04
posture): included by robot2_sim_bringup_launch.py today and by the GS-side
hardware bringup later. It replaces the three hand-maintained
static_transform_publishers that used to repeat the URDF's values (and had
already drifted: they carried the pre-rebuild 0.15 m-above-ground laser
height); with RSP the URDF is the single source of every fixed frame.

Joint states: exactly ONE source on this robot — <ns>/arm/joint_state, the
arm contract's commanded echo (wheel joints are twin-only and never reach a
description consumer). If a second source ever appears, slot a
joint_state_publisher aggregator here; recorded trigger, not built.

Args:
    namespace       default robot2 (D-04; frames <ns>/<frame>)
    chassis_visual  mesh | primitive (forwarded to the xacro)
    with_imu_tf     default false — the OI-01 withhold is STRUCTURAL: the
                    imu_frame link only exists in the URDF when true. Sim
                    bringups pass true; hardware keeps the default until
                    OI-01 closes.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rasptank_description')
    xacro_path = os.path.join(share, 'urdf', 'rasptank.urdf.xacro')

    ns = LaunchConfiguration('namespace')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_path,
                 ' chassis_visual:=', LaunchConfiguration('chassis_visual'),
                 ' with_imu_tf:=', LaunchConfiguration('with_imu_tf')]),
        value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', namespace=ns, output='screen',
        parameters=[{
            'robot_description': robot_description,
            # frame_prefix gives robot2/<frame> without baking the namespace
            # into the URDF (yahboomcar_multi convention, D-04).
            'frame_prefix': [ns, '/'],
        }],
        # The one joint-state source: the arm contract's commanded echo.
        remappings=[('joint_states', 'arm/joint_state')],
    )

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2'),
        DeclareLaunchArgument('chassis_visual', default_value='mesh'),
        DeclareLaunchArgument('with_imu_tf', default_value='false'),
        rsp,
    ])
