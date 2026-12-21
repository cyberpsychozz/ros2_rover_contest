from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _create_nodes(context):
    max_linear = float(LaunchConfiguration('max_linear').perform(context))
    min_linear = float(LaunchConfiguration('min_linear').perform(context))
    max_angular = float(LaunchConfiguration('max_angular').perform(context))
    baudrate = int(LaunchConfiguration('baudrate').perform(context))
    kp = float(LaunchConfiguration('kp').perform(context))
    ki = float(LaunchConfiguration('ki').perform(context))
    kd = float(LaunchConfiguration('kd').perform(context))
    detector_config = LaunchConfiguration('detector_config').perform(context)
    return [
        Node(
            package='rover_contest',
            executable='mavlink_bridge',
            name='mavlink_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_mavlink')),
            parameters=[{
                'use_sim_time': False,
                'serial_port': LaunchConfiguration('serial_port').perform(context),
                'baudrate': baudrate,
                'max_linear': max_linear,
                'max_angular': max_angular,
                'stop_on_zero': False,
            }],
        ),
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_camera')),
            parameters=[{
                'use_sim_time': False,
                'video_device': LaunchConfiguration('video_device').perform(context),
                'image_size': [640, 480],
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
            parameters=[{
                'use_sim_time': False,
                'cmd_frame_id': 'base_link',
                'min_linear': min_linear,
                'max_linear': max_linear,
                'max_angular': max_angular,
                'kp': kp,
                'ki': ki,
                'kd': kd,
                'max_sensor_age_s': 1.5,
            }] + ([detector_config] if detector_config else []),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('launch_mavlink', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyS3'),
        DeclareLaunchArgument('baudrate', default_value='57600'),
        DeclareLaunchArgument('launch_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('min_linear', default_value='0.05'),
        DeclareLaunchArgument('max_linear', default_value='0.12'),
        DeclareLaunchArgument('max_angular', default_value='0.45'),
        DeclareLaunchArgument('kp', default_value='1.1'),
        DeclareLaunchArgument('ki', default_value='0.0'),
        DeclareLaunchArgument('kd', default_value='0.18'),
        DeclareLaunchArgument('detector_config', default_value='', description='Threshold tuner ROS YAML file'),
        OpaqueFunction(function=_create_nodes),
    ])
