"""Record a route in the map.

Example (driving the dog):
  ros2 launch go1_route_nav record_route.launch.py \
      map:=/home/admin/maps/stand/map.yaml route:=/home/admin/routes/loop.yaml

Example (clicking the points in RViz with "Publish Point"):
  ros2 launch go1_route_nav record_route.launch.py source:=clicks \
      map:=/home/admin/maps/stand/map.yaml route:=/home/admin/routes/loop.yaml

Initial pose for AMCL: "2D Pose Estimate" in RViz, or
  initial_x:=1.0 initial_y:=2.0 initial_yaw:=0.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_route_nav.launch_common import (cfg, config_dir_arg, lifecycle_manager,
                                         localization_nodes, rviz_arg, rviz_node)


def _nodes(context):
    map_yaml = LaunchConfiguration('map')
    ix = LaunchConfiguration('initial_x').perform(context)
    iy = LaunchConfiguration('initial_y').perform(context)
    iyaw = LaunchConfiguration('initial_yaw').perform(context)
    extra = None
    if ix != '' and iy != '':
        extra = {'set_initial_pose': True,
                 'initial_pose.x': float(ix), 'initial_pose.y': float(iy),
                 'initial_pose.yaw': float(iyaw or 0.0)}
    return localization_nodes(map_yaml, extra)


def generate_launch_description():
    recorder = Node(
        package='go1_route_nav', executable='route_recorder', name='route_recorder',
        output='screen',
        parameters=[cfg('route_recorder.yaml'), {
            'output_file': LaunchConfiguration('route'),
            'source': LaunchConfiguration('source'),
        }])

    return LaunchDescription([
        config_dir_arg(),
        rviz_arg(),
        DeclareLaunchArgument('map', description='Map .yaml file (map_saver)'),
        DeclareLaunchArgument('route', default_value='/home/admin/routes/route.yaml',
                              description='Where to save the route'),
        DeclareLaunchArgument('source', default_value='tf',
                              description="'tf' = drive the dog, 'clicks' = points clicked in RViz"),
        DeclareLaunchArgument('initial_x', default_value=''),
        DeclareLaunchArgument('initial_y', default_value=''),
        DeclareLaunchArgument('initial_yaw', default_value=''),
        OpaqueFunction(function=_nodes),
        lifecycle_manager('lifecycle_manager_localization', ['map_server', 'amcl']),
        recorder,
        rviz_node(),
    ])
