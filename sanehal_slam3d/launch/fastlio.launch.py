"""Start the pinned FAST_LIO_ROS2 implementation against simulated sensors."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, ROSTimer, SetUseSimTime
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('sanehal_slam3d')
    legacy = LaunchConfiguration('legacy_map')
    return LaunchDescription([
        DeclareLaunchArgument('legacy_map', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_hz', default_value='10', choices=['5', '10']),
        DeclareLaunchArgument('voxel_size', default_value='0.05'),
        DeclareLaunchArgument('max_voxels', default_value='60000'),

        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('initialization_delay', default_value='2.0'),
        SetUseSimTime(True),
        # Wait in simulation time for spawn/contact transients to settle.
        ROSTimer(period=LaunchConfiguration('initialization_delay'), actions=[
            Node(package='fast_lio', executable='fastlio_mapping',
                 parameters=[PathJoinSubstitution([share, 'config', 'fastlio_sim.yaml']),
                             {'publish.map_en': ParameterValue(legacy, value_type=bool),
                              'preprocess.scan_rate': ParameterValue(
                                  LaunchConfiguration('lidar_hz'), value_type=int)}],
                 output='screen'),
        ]),
        Node(package='sanehal_sim', executable='voxel_map.py',
             condition=UnlessCondition(legacy),
             parameters=[{'use_sim_time': True,
                          'voxel_size': ParameterValue(LaunchConfiguration('voxel_size'), value_type=float),
                          'max_voxels': ParameterValue(LaunchConfiguration('max_voxels'), value_type=int)}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'fastlio_sim.rviz'])],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
