import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('lite3_vision'), 'config', 'vision_lite3.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=cfg),
        Node(package='lite3_vision', executable='vision_lite3', name='vision_lite3',
             parameters=[LaunchConfiguration('params')], output='screen'),
    ])
