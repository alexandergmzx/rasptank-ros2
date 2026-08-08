"""Onboard bringup — STUB. Intended graph in comments. Everything the Pi runs.

The Pi is a deploy target, not a workspace (decision D-03). This launch is the
complete onboard node set — if a node is not here, it runs on the ground
station.

Intended graph (namespace from arg, default robot2):

    sllidar_node          <ns>/scan            (rasptank_sensors/lidar_launch.py)
    scan filter chain     <ns>/scan_filtered   (rasptank_sensors/filtered_scan_launch.py)
    mpu6050_node          <ns>/imu             (rasptank_sensors)
    cmd_vel_governor      <ns>/cmd_vel_raw + <ns>/scan_filtered -> <ns>/cmd_vel
    cmd_vel_deadman       watches <ns>/cmd_vel (separate process — but the
                          PROCESS-level guarantee is systemd's: it runs from
                          rasptank-safety.service, NOT from this launch, so a
                          bringup crash cannot take the deadman down with it)
    motor_bridge          <ns>/cmd_vel -> tracks (rasptank_base)
    arm_bridge            disabled at start; post-P4

Deliberately absent (run on the ground station): scan matcher, EKF,
robot_state_publisher / all TF, SLAM, Nav2, RViz (decision D-01; the 512 MB
figure behind it is validated by measurement in P4 — OI-03).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot2',
                              description='Robot namespace (yahboomcar_multi scheme).'),
    ])
