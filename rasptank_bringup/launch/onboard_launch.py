"""Onboard bringup — everything the Pi runs. [implemented, UNVERIFIED on
hardware: first execution of this graph on a Pi is the P0 gate.]

The Pi is a deploy target, not a workspace (D-03). This launch is the
complete onboard node set — if a node is not here, it runs on the ground
station. Deliberately absent (D-01): scan matcher, EKF,
robot_state_publisher / ALL TF, SLAM, Nav2, RViz.

Graph (namespace from arg, default robot2):

    sllidar_node          <ns>/scan            rasptank_sensors/lidar_launch.py
    scan filter chain     <ns>/scan_filtered   rasptank_sensors/filtered_scan_launch.py
    mpu6050_node          <ns>/imu             rasptank_sensors
    cmd_vel_governor      <ns>/cmd_vel_raw + <ns>/scan_filtered -> <ns>/cmd_vel
    motor_bridge          <ns>/cmd_vel -> tracks (rasptank_base)
    arm_bridge            NOT LAUNCHED — out of scope until after P4 (D-07)

The deadman is deliberately NOT here: it runs from rasptank-safety.service,
its own systemd unit, so a bringup crash cannot take the deadman down with
it (the process-level guarantee is systemd's, not this launch's).

Per-subsystem args (lidar/imu/motors:=false) exist for bench isolation at
P0 — bring one device up at a time, tracks free.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    ns = LaunchConfiguration('namespace')
    sensors_share = get_package_share_directory('rasptank_sensors')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace (yahboomcar_multi '
                              'scheme; frames <ns>/<frame>, map unprefixed).'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('motors', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sensors_share, 'launch', 'lidar_launch.py')),
            launch_arguments={'namespace': ns}.items(),
            condition=IfCondition(LaunchConfiguration('lidar')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sensors_share, 'launch', 'filtered_scan_launch.py')),
            launch_arguments={'namespace': ns}.items(),
            condition=IfCondition(LaunchConfiguration('lidar')),
        ),
        Node(
            package='rasptank_sensors', executable='mpu6050_node',
            name='mpu6050_node', namespace=ns, output='screen',
            condition=IfCondition(LaunchConfiguration('imu')),
            # Startup blocks on the stationary bias capture; if the robot is
            # moved during boot the node exits nonzero and systemd retries.
        ),
        Node(
            package='rasptank_safety', executable='cmd_vel_governor',
            name='cmd_vel_governor', namespace=ns, output='screen',
        ),
        Node(
            package='rasptank_base', executable='motor_bridge',
            name='motor_bridge', namespace=ns, output='screen',
            condition=IfCondition(LaunchConfiguration('motors')),
        ),
    ])
