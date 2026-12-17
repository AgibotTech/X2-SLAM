from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('fastlio_bbs_localization')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=share + '/config/bbs_relocalization.yaml'),
        DeclareLaunchArgument(
            'target_clouds_path', default_value='',
            description='Optional explicit map PCD directory.',
        ),
        DeclareLaunchArgument(
            'database_path', default_value='',
            description='DB path used to derive ../pcd/<DB stem> when target path is empty.',
        ),
        Node(package='fastlio_bbs_localization', executable='fastlio_bbs_relocalizer',
             name='fastlio_bbs_relocalizer', output='screen',
             parameters=[
                 LaunchConfiguration('config'),
                 {'target_clouds_path': LaunchConfiguration('target_clouds_path')},
                 {'database_path': LaunchConfiguration('database_path')},
             ]),
    ])
