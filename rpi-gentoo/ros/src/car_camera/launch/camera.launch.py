"""Camera node.

    ros2 launch car_camera camera.launch.py                               # car: picamera2
    ros2 launch car_camera camera.launch.py backend:=synthetic            # laptop
    ros2 launch car_camera camera.launch.py backend:=folder front_source:=/path/images
    ros2 launch car_camera camera.launch.py backend:=video front_source:=/path/drive.mp4
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('car_camera'), 'config', 'camera.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('camera_params', default_value=default, description='parameter YAML'),
        DeclareLaunchArgument('backend', default_value='auto'),
        DeclareLaunchArgument('front_source', default_value=''),
        DeclareLaunchArgument('back_source', default_value=''),
        Node(package='car_camera', executable='camera_node', name='camera_node',
             parameters=[LaunchConfiguration('camera_params'),
                         {'backend': LaunchConfiguration('backend'),
                          'front_source': LaunchConfiguration('front_source'),
                          'back_source': LaunchConfiguration('back_source')}],
             respawn=True, respawn_delay=2.0, output='screen'),
    ])
