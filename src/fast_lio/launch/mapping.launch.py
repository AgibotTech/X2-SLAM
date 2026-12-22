import os.path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock if true'),
        DeclareLaunchArgument(
            'config_path', default_value=os.path.join(package_path, 'config'),
            description='Yaml config directory'),
        DeclareLaunchArgument(
            'config_file', default_value='e1r_lidar_imu.yaml',
            description='Config file'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Use RViz to monitor results'),
        DeclareLaunchArgument(
            'rviz_cfg', default_value=os.path.join(package_path, 'rviz', 'fastlio.rviz'),
            description='RViz config file path'),
        Node(
            package='fast_lio', executable='fastlio_mapping',
            parameters=[PathJoinSubstitution([config_path, config_file]),
                        {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            output=LaunchConfiguration('fastlio_output', default='screen')),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(rviz_use)),
    ])
