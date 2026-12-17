from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    config = os.path.join(get_package_share_directory('fastlio_pcd_localization'), 'config', 'pcd_localizer.yaml')
    return LaunchDescription([Node(package='fastlio_pcd_localization', executable='fastlio_pcd_localizer_node',
                                   name='fastlio_pcd_localizer', output='screen', parameters=[config])])
