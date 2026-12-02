# Run the bridge:
#   ros2 launch mav_ros_bridge mav_ros_bridge.launch.py
#   ros2 launch mav_ros_bridge mav_ros_bridge.launch.py config:=/path/to/file.yaml
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('mav_ros_bridge'), 'config', 'mav_ros_bridge.yaml')

    return LaunchDescription([
        # All topics are under this namespace, e.g. /payload/command
        DeclareLaunchArgument('namespace', default_value='payload'),
        DeclareLaunchArgument('config', default_value=default_config),
        Node(
            package='mav_ros_bridge',
            executable='mav_ros_bridge_node',
            name='mav_ros_bridge',
            namespace=LaunchConfiguration('namespace'),
            parameters=[LaunchConfiguration('config')],
            output='screen',
        ),
    ])
