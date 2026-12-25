"""lane.launch.py with the checkpoint course switched on.

Every argument of lane.launch.py (max_linear, launch_mavlink, launch_camera, ...) also works
here: ros2 launch hands name:=value arguments on to included files. They are deliberately not
declared again, because a second default here would silently override the one in lane.launch.py.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('rover_contest')
    return LaunchDescription([
        DeclareLaunchArgument(
            'checkpoint_config',
            default_value=PathJoinSubstitution([share, 'config', 'checkpoints.yaml']),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'lane.launch.py'])),
        ),
    ])
