import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def include(pkg, name, cond=None, args=None):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), condition=cond,
                                    launch_arguments=(args or {}).items())


def mode_is(m):
    return IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == '", m, "'"]))


def generate_launch_description():
    fwd = {'rviz': LaunchConfiguration('rviz')}
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='base', description='base | mapping | navigation'),
        DeclareLaunchArgument('rviz', default_value='false'),
        include('lite3_driver', 'driver.launch.py'),
        include('lite3_nav', 'mapping.launch.py', mode_is('mapping'), fwd),
        include('lite3_nav', 'navigation.launch.py', mode_is('navigation'), fwd),
    ])
