"""Lane following on the real robot: MAVLink bridge, camera and lane_follower.

The values come from config/settings.yaml. Any of them can be given on the command line as well,
for one run only:  ros2 launch rover_contest lane.launch.py max_linear:=0.25
"""
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def read_settings(path, given):
    """Return {node name: {setting: value}}. given: name:=value arguments, they win over the file."""
    content = yaml.safe_load(Path(path).expanduser().read_text(encoding='utf-8'))
    shared = content.pop('/**')['ros__parameters']
    nodes = {}
    for node, section in content.items():
        nodes[node] = {**shared, **section['ros__parameters']}
        for name in nodes[node]:
            if name in given:
                nodes[node][name] = yaml.safe_load(given[name])
    return nodes


def _create_nodes(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    settings = read_settings(argument('settings'), context.launch_configurations)
    detector_config = argument('detector_config')
    return [
        Node(
            package='rover_contest',
            executable='mavlink_bridge',
            name='mavlink_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_mavlink')),
            parameters=[{'use_sim_time': False, **settings['mavlink_bridge']}],
        ),
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_camera')),
            parameters=[{
                'use_sim_time': False,
                'video_device': argument('video_device'),
                'image_size': [640, 480],
                'output_encoding': 'yuv422_yuy2',
                'camera_frame_id': 'camera_optical_frame',
            }],
            remappings=[
                ('image_raw', '/camera/image_raw'),
                ('camera_info', '/camera/camera_info'),
            ],
        ),
        Node(
            package='rover_contest',
            executable='lane_follower',
            name='lane_follower',
            output='screen',
            parameters=[
                {'use_sim_time': False, **settings['lane_follower'],
                 'checkpoints': argument('checkpoints').lower() == 'true',
                 'wait_for_green': argument('wait_for_green').lower() == 'true'},
                *([detector_config] if detector_config else []),
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'settings',
            default_value=PathJoinSubstitution([FindPackageShare('rover_contest'), 'config', 'settings.yaml']),
            description='File with all tuning values. Each of them also works as name:=value'),
        DeclareLaunchArgument('detector_config', default_value='', description='Threshold tuner ROS YAML file'),
        DeclareLaunchArgument('launch_mavlink', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('launch_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('checkpoints', default_value='false', choices=['true', 'false'],
                              description='Drive the whole course with its stations, not only the lane'),
        DeclareLaunchArgument('wait_for_green', default_value='true', choices=['true', 'false'],
                              description='Checkpoint course only: stand still until the light is green'),
        OpaqueFunction(function=_create_nodes),
    ])
