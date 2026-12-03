import json
import os
import re
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build_world(pkg_path, texture):
    """Copy of the world file with the floor model written into it, showing `texture`."""
    def read(*parts):
        with open(os.path.join(pkg_path, *parts)) as source:
            return source.read()

    model = read('ground_plane', 'model.sdf')
    model = re.search(r'<model .*</model>', model, re.S).group(0).replace('track_long.png', texture)
    # buildings and trees that belong to this track (visuals only), from tools/make_city_tracks.py
    scenery = os.path.join(pkg_path, 'ground_plane', 'scenery', texture.replace('.png', '.sdf'))
    if os.path.isfile(scenery):
        model = model.replace('</link>', read(scenery) + '</link>', 1)
    world, found = re.subn(r'<include>\s*<uri>model://ground_plane</uri>\s*</include>',
                           lambda _: model, read('worlds', 'line_follower.world'))
    if found != 1:
        raise RuntimeError('line_follower.world must include model://ground_plane once')
    with tempfile.NamedTemporaryFile('w', prefix='line_follower_', suffix='.world', delete=False) as out:
        out.write(world)
    return out.name


def start_world(context):
    pkg_path = get_package_share_directory('line_maze_solver')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    with open(os.path.join(pkg_path, 'ground_plane', 'tracks.json')) as source:
        tracks = json.load(source)
    name = LaunchConfiguration('track').perform(context)
    if name not in tracks:
        raise RuntimeError(f'Unknown track "{name}". Choose one of: {", ".join(tracks)}')
    track = tracks[name]
    world_path = build_world(pkg_path, track['texture'])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r -v 3 {world_path}'}.items(),
    )

    # robot_description is published by robot_state_publisher; wait a few seconds for gz to be up
    spawn = TimerAction(
        period=6.0,
        actions=[Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-topic', 'robot_description',
                '-name', 'maze_bot',
                '-x', str(track['x']),
                '-y', str(track['y']),
                '-z', '0.034947',
                '-Y', str(track['yaw']),
            ],
            output='screen',
        )],
    )

    # '[' = gz -> ROS, ']' = ROS -> gz
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/camera_sensor/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        ],
        output='screen',
    )

    return [gz_sim, bridge, spawn]


def generate_launch_description():
    pkg_path = get_package_share_directory('line_maze_solver')
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='corners',
                              description='default | sharp | curves | hairpins | corners'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', pkg_path),
        OpaqueFunction(function=start_world),
    ])
