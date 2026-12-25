from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('rover_contest')
    return LaunchDescription([
        DeclareLaunchArgument('max_linear', default_value='0.18'),
        DeclareLaunchArgument('detector_config', default_value=''),
        DeclareLaunchArgument('brake_delay_s', default_value='0.55'),
        DeclareLaunchArgument(
            'checkpoint_config',
            default_value=PathJoinSubstitution([share, 'config', 'checkpoints.yaml']),
        ),
        DeclareLaunchArgument('wait_for_green', default_value='true', choices=['true', 'false'],
                              description='Stand still after enable_control until the light is green'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'lane.launch.py'])),
            launch_arguments={
                'max_linear': LaunchConfiguration('max_linear'),
                'detector_config': LaunchConfiguration('detector_config'),
                'brake_delay_s': LaunchConfiguration('brake_delay_s'),
                'checkpoint_config': LaunchConfiguration('checkpoint_config'),
                'wait_for_green': LaunchConfiguration('wait_for_green'),
            }.items(),
        ),
    ])
