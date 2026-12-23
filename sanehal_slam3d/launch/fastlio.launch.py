"""Start the pinned FAST_LIO_ROS2 implementation against simulated sensors."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, ROSTimer, SetUseSimTime
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('sanehal_slam3d')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('initialization_delay', default_value='2.0'),
        SetUseSimTime(True),
        # Wait in simulation time for spawn/contact transients to settle.
        ROSTimer(period=LaunchConfiguration('initialization_delay'), actions=[
            Node(package='fast_lio', executable='fastlio_mapping',
                 parameters=[PathJoinSubstitution([share, 'config', 'fastlio_sim.yaml'])],
                 output='screen'),
        ]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'fastlio_sim.rviz'])],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
