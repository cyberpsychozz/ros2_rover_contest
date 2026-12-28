"""lane.launch.py with the checkpoint course switched on.

Every argument of lane.launch.py and every name in config/settings.yaml also works here:
ros2 launch hands name:=value arguments on to included files. They are deliberately not declared
again, because a second default here would silently override the one in lane.launch.py.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('rover_contest'), 'launch', 'lane.launch.py'])),
            launch_arguments={'checkpoints': 'true'}.items(),
        ),
    ])
