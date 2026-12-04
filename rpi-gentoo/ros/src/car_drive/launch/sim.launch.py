"""Laptop: simulator + motor node (simulated backend) + odometry + controller.

    ros2 launch car_drive sim.launch.py                     # drives the zig-zag course
    ros2 launch car_drive sim.launch.py rviz:=true
    ros2 launch car_drive sim.launch.py channels:=1         # single-channel boards instead
                                                            # of the car's 3-channel ones
    ros2 launch car_drive sim.launch.py controller:=false   # then drive with teleop
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('car_drive'), 'config')
    car = LaunchConfiguration('car_params')
    ctl = LaunchConfiguration('controller_params')
    sim = LaunchConfiguration('sim_params')
    channels = ParameterValue(LaunchConfiguration('channels'), value_type=int)
    return LaunchDescription([
        DeclareLaunchArgument('car_params', default_value=os.path.join(config, 'car.yaml')),
        DeclareLaunchArgument('controller_params',
                              default_value=os.path.join(config, 'controller.yaml')),
        DeclareLaunchArgument('sim_params', default_value=os.path.join(config, 'sim.yaml')),
        DeclareLaunchArgument('course', default_value=os.path.join(config, 'course_zigzag.yaml'),
                              description='course YAML (see car_drive/course.py)'),
        DeclareLaunchArgument('channels', default_value='0',
                              description='channels per IR board (0: as in car.yaml, the 3-channel boards)'),
        DeclareLaunchArgument('controller', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='car_drive', executable='sim_node', name='sim_node',
             parameters=[car, sim, {'course_file': LaunchConfiguration('course'),
                                    'front_channels': channels, 'back_channels': channels}],
             output='screen'),
        Node(package='car_drive', executable='motor_node', name='motor_node',
             parameters=[car, ctl, {'backend': 'sim'}], output='screen'),
        Node(package='car_drive', executable='odometry_node', name='odometry_node',
             parameters=[car, ctl], output='screen'),
        Node(package='car_drive', executable='controller_node', name='drive_controller',
             parameters=[car, ctl, {'autostart': ParameterValue(
                 LaunchConfiguration('autostart'), value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('controller')), output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(config, 'sim.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
