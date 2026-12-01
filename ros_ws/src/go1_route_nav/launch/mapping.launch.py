"""Build the map with SLAM Toolbox (while driving the dog around).

  ros2 launch go1_route_nav mapping.launch.py
  ...drive around the whole area...
  ros2 run nav2_map_server map_saver_cli -f /home/admin/maps/<name>/map
"""

from launch import LaunchDescription
from launch_ros.actions import Node

from go1_route_nav.launch_common import cfg, config_dir_arg, rviz_arg, rviz_node


def generate_launch_description():
    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        output='screen',
        parameters=[cfg('slam_toolbox.yaml')])

    return LaunchDescription([
        config_dir_arg(),
        rviz_arg(),
        slam,
        rviz_node(),
    ])
