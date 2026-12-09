import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('lite3_nav')
    rviz = os.path.join(get_package_share_directory('slam_toolbox'), 'config', 'slam_toolbox_default.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             parameters=[os.path.join(share, 'config', 'slam.yaml')], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
