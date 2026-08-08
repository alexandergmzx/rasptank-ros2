"""The simulated RaspTank alone, in its namespace.

    ros2 launch rasptank_sim sim_launch.py
    ros2 launch rasptank_sim sim_launch.py slip:=0.5

Only the fake robot. The composition with the REAL stack on top — safety
nodes, ground-station matcher, EKF, SLAM — lives in the fleet repo
(fleet_bringup/launch/robot2_sim_bringup_launch.py), because the dependency
points that way: the fleet composes robots, robots do not compose the fleet.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('namespace', default_value='robot2'),
        DeclareLaunchArgument('slip', default_value='0.0',
                             description='0 = perfect traction, 1 = tracks spin in place'),
        DeclareLaunchArgument('gyro_bias', default_value='0.02',
                             description='rad/s [estimate] — MPU6050 turn-on bias'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
    ]
    fake = Node(
        package='rasptank_sim',
        executable='fake_rasptank',
        name='fake_rasptank',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[{
            'slip': LaunchConfiguration('slip'),
            'gyro_bias': LaunchConfiguration('gyro_bias'),
            'start_x': LaunchConfiguration('start_x'),
            'start_y': LaunchConfiguration('start_y'),
            'start_yaw': LaunchConfiguration('start_yaw'),
        }],
    )
    return LaunchDescription(args + [fake])
