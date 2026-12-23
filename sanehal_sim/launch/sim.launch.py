"""Hardware-free Gazebo Harmonic bringup; controller_manager lives in Gazebo."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('sanehal_sim')
    description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([share, 'urdf', 'sanehal_sim.urdf.xacro']),
    ]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('gz_args', default_value='-r',
                              description='Gazebo args; -r -s --headless-rendering uses EGL.'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([
            share, 'worlds', 'slam_test.sdf'])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': [LaunchConfiguration('gz_args'), ' ',
                                          LaunchConfiguration('world')]}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'sanehal', '-topic', 'robot_description', '-z', '0.02'],
             output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': PathJoinSubstitution([share, 'config', 'bridge.yaml']),
                          'use_sim_time': True}], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'sanehal_base_controller',
                        '--controller-manager-timeout', '120', '--activate-as-group'],
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='sanehal_sim', executable='cloud_adapter.py',
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
