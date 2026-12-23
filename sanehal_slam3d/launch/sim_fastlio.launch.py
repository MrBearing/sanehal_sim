"""Run the simulator and estimator together; keep the robot still during init."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gz_args', default_value='-r'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('sanehal_sim'), 'launch', 'sim.launch.py'])),
            launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('sanehal_slam3d'), 'launch', 'fastlio.launch.py'])),
            launch_arguments={'rviz': LaunchConfiguration('rviz')}.items()),
    ])
