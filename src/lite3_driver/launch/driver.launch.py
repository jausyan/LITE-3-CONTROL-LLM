import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('lite3_driver'), 'config', 'driver.yaml')
    return LaunchDescription([
        Node(package='lite3_driver', executable='cmd_vel_gate', name='cmd_vel_gate',
             parameters=[cfg], output='screen'),
    ])
