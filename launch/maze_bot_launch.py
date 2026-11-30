#!/usr/bin/env python3
"""Full simulation: Gazebo + robot + chosen controller (+ optional RViz).

    ros2 launch line_maze_solver maze_bot_launch.py                  # CNN controller (default)
    ros2 launch line_maze_solver maze_bot_launch.py controller:=pid  # PID controller
    ros2 launch line_maze_solver maze_bot_launch.py use_rviz:=false
    ros2 launch line_maze_solver maze_bot_launch.py track:=hairpins
    ros2 launch line_maze_solver maze_bot_launch.py mqtt_host:=192.168.1.10
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'line_maze_solver'


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory(PACKAGE), 'launch')

    def include(name, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=arguments.items())

    controller = LaunchConfiguration('controller')

    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='cnn', description='cnn | pid'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('telemetry', default_value='true', description='Publish telemetry (ROS topic and MQTT)'),
        DeclareLaunchArgument('mqtt_host', default_value='localhost', description='MQTT broker address'),
        DeclareLaunchArgument('mqtt_port', default_value='1883', description='MQTT broker port (8883 for TLS)'),
        DeclareLaunchArgument('mqtt_use_tls', default_value='false', description='Encrypt the MQTT connection'),

        include('robot_state_publisher_launch.py'),
        include('gazebo_launch.py'),

        Node(package=PACKAGE, executable='cnn_follower.py', name='cnn_follower', output='screen',
             condition=IfCondition(PythonExpression(["'", controller, "' == 'cnn'"]))),
        Node(package=PACKAGE, executable='pid_follower.py', name='pid_follower', output='screen',
             condition=IfCondition(PythonExpression(["'", controller, "' == 'pid'"]))),
        Node(package=PACKAGE, executable='telemetry_publisher.py', name='telemetry_publisher', output='screen',
             parameters=[{
                 'mqtt_host': LaunchConfiguration('mqtt_host'),
                 'mqtt_port': ParameterValue(LaunchConfiguration('mqtt_port'), value_type=int),
                 'mqtt_use_tls': ParameterValue(LaunchConfiguration('mqtt_use_tls'), value_type=bool),
             }],
             condition=IfCondition(LaunchConfiguration('telemetry'))),

        include('rviz_launch.py', use_rviz=LaunchConfiguration('use_rviz')),
    ])
