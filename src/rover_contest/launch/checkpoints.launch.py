from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('rover_contest')
    return LaunchDescription([
        DeclareLaunchArgument('max_linear', default_value='0.10'),
        DeclareLaunchArgument(
            'checkpoint_config',
            default_value=PathJoinSubstitution([share, 'config', 'checkpoints.yaml']),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'lane.launch.py'])),
            launch_arguments={
                'max_linear': LaunchConfiguration('max_linear'),
                'checkpoint_config': LaunchConfiguration('checkpoint_config'),
            }.items(),
        ),
    ])
