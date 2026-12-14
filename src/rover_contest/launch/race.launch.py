from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='race', choices=['race', 'lane']),
        Node(package='rover_contest', executable='race', output='screen',
             parameters=[{'use_sim_time': True, 'mode': LaunchConfiguration('mode')}]),
    ])
