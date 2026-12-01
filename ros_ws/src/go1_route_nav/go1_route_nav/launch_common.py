"""Shared pieces of the go1_route_nav launch files (imported by the files in launch/)."""

import os

from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

# Configuration folder: in the container it is /home/admin/config
# (mounted from the host, so parameters can be changed without rebuilding the image).
DEFAULT_CONFIG_DIR = os.environ.get('GO1_NAV_CONFIG_DIR', '/home/admin/config')


def config_dir_arg():
    return DeclareLaunchArgument(
        'config_dir', default_value=DEFAULT_CONFIG_DIR,
        description='Folder with nav2_params.yaml, route_follower.yaml, ... and demo.rviz')


def cfg(name):
    return PathJoinSubstitution([LaunchConfiguration('config_dir'), name])


def localization_nodes(map_yaml, extra_amcl_params=None):
    """map_server + amcl (managed by the caller's lifecycle manager)."""
    amcl_params = [cfg('nav2_params.yaml')]
    if extra_amcl_params:
        amcl_params.append(extra_amcl_params)
    return [
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen',
            parameters=[cfg('nav2_params.yaml'), {'yaml_filename': map_yaml}]),
        Node(
            package='nav2_amcl', executable='amcl', name='amcl', output='screen',
            parameters=amcl_params),
    ]


def lifecycle_manager(name, node_names):
    return Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name,
        output='screen',
        parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': node_names,
                     'bond_timeout': 4.0}])


def rviz_node():
    return Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', cfg('demo.rviz')],
        condition=IfCondition(LaunchConfiguration('use_rviz')))


def rviz_arg():
    return DeclareLaunchArgument('use_rviz', default_value='true',
                                 description='Open RViz')
