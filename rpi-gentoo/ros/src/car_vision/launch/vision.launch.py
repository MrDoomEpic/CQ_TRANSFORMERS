"""Vision nodes: semaphore detector and sign/box detector.

    ros2 launch car_vision vision.launch.py
    ros2 launch car_vision vision.launch.py detector:=false
    ros2 launch car_vision vision.launch.py detector_model:=/path/detector.onnx
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('car_vision'), 'config', 'vision.yaml')
    params = LaunchConfiguration('vision_params')
    return LaunchDescription([
        DeclareLaunchArgument('vision_params', default_value=default, description='parameter YAML'),
        DeclareLaunchArgument('semaphore', default_value='true'),
        DeclareLaunchArgument('detector', default_value='true'),
        DeclareLaunchArgument('detector_model', default_value='', description='ONNX model path (default: the packaged one)'),
        Node(package='car_vision', executable='semaphore_node', name='semaphore_node', parameters=[params],
             condition=IfCondition(LaunchConfiguration('semaphore')), respawn=True, respawn_delay=1.0, output='screen'),
        Node(package='car_vision', executable='detector_node', name='detector_node',
             parameters=[params, {'model_path': LaunchConfiguration('detector_model')}],
             condition=IfCondition(LaunchConfiguration('detector')), respawn=True, respawn_delay=1.0, output='screen'),
    ])
