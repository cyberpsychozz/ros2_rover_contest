from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, name, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / name
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gz_args', default_value='-r autorace_2026.sdf'),
        DeclareLaunchArgument('mode', default_value='race', choices=['race', 'lane']),
        include('robot_bringup', 'autorace_2026.launch.py',
                rviz=LaunchConfiguration('rviz'), gz_args=LaunchConfiguration('gz_args')),
        include('rover_contest', 'race.launch.py', mode=LaunchConfiguration('mode')),
    ])
