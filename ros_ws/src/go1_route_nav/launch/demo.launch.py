"""DEMO: the dog walks the route, stops at obstacles and then resumes.

Example:
  ros2 launch go1_route_nav demo.launch.py \
      map:=/home/admin/maps/stand/map.yaml route:=/home/admin/routes/loop.yaml

Then, when ready (or with the demo_start shortcut):
  ros2 service call /route_follower/start std_srvs/srv/Trigger
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_route_nav.launch_common import (cfg, config_dir_arg, lifecycle_manager,
                                         localization_nodes, rviz_arg, rviz_node)


def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    route = LaunchConfiguration('route')

    controller = Node(
        package='nav2_controller', executable='controller_server', name='controller_server',
        output='screen',
        parameters=[cfg('nav2_params.yaml')],
        # the controller does NOT talk to the dog directly: it goes through route_follower
        remappings=[('cmd_vel', 'cmd_vel_nav')])

    follower = Node(
        package='go1_route_nav', executable='route_follower', name='route_follower',
        output='screen',
        parameters=[cfg('route_follower.yaml'), {
            'route_file': route,
            'laps': LaunchConfiguration('laps'),
            'autostart': LaunchConfiguration('autostart'),
        }])

    return LaunchDescription([
        config_dir_arg(),
        rviz_arg(),
        DeclareLaunchArgument('map', description='Map .yaml file (map_saver)'),
        DeclareLaunchArgument('route', description='Route .yaml file'),
        DeclareLaunchArgument('laps', default_value='1',
                              description='Laps to run (closed routes only, 0 = infinite)'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='Start automatically as soon as localized'),
        *localization_nodes(map_yaml),
        controller,
        lifecycle_manager('lifecycle_manager_demo',
                          ['map_server', 'amcl', 'controller_server']),
        follower,
        rviz_node(),
    ])
