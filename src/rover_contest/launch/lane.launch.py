from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# ---------------------------------------------------------------------------
# Bench test of 2026-12-25 (my_temp_tasks/bench-report-2026-12-25.md).
#   thrust_per_ms  the Pixhawk aims at about 1.5 m/s of real speed per 1.0 of thrust
#   odom_scale     real metres / metres reported by /odom, average of 8 pushes
# Tuned on a computer model of the robot that matches the bench runs, NOT on the track:
#   speed_gain, speed_integral, start_thrust, brake_thrust   see SpeedController in mavlink_bridge.py
# max_thrust was not measured separately.
# ---------------------------------------------------------------------------
THRUST_PER_MS = '0.67'
MAX_THRUST = '0.85'
ODOM_SCALE = '0.75'
SPEED_GAIN = '4.0'
SPEED_INTEGRAL = '6.0'
START_THRUST = '0.70'
BRAKE_THRUST = '0.30'


def _create_nodes(context):
    max_linear = float(LaunchConfiguration('max_linear').perform(context))
    min_linear = float(LaunchConfiguration('min_linear').perform(context))
    max_angular = float(LaunchConfiguration('max_angular').perform(context))
    bend_linear = float(LaunchConfiguration('bend_linear').perform(context))
    baudrate = int(LaunchConfiguration('baudrate').perform(context))
    kp = float(LaunchConfiguration('kp').perform(context))
    ki = float(LaunchConfiguration('ki').perform(context))
    kd = float(LaunchConfiguration('kd').perform(context))
    avoid_obstacles = LaunchConfiguration('avoid_obstacles').perform(context).lower() == 'true'
    enable_brake_stop = LaunchConfiguration('enable_brake_stop').perform(context).lower() == 'true'
    brake_delay_s = float(LaunchConfiguration('brake_delay_s').perform(context))
    detector_config = LaunchConfiguration('detector_config').perform(context)
    checkpoint_config = LaunchConfiguration('checkpoint_config').perform(context)
    wait_for_green = LaunchConfiguration('wait_for_green').perform(context).lower() == 'true'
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
                'thrust_per_ms': float(LaunchConfiguration('thrust_per_ms').perform(context)),
                'max_thrust': float(LaunchConfiguration('max_thrust').perform(context)),
                'odom_scale': float(LaunchConfiguration('odom_scale').perform(context)),
                'speed_gain': float(LaunchConfiguration('speed_gain').perform(context)),
                'speed_integral': float(LaunchConfiguration('speed_integral').perform(context)),
                'start_thrust': float(LaunchConfiguration('start_thrust').perform(context)),
                'brake_thrust': float(LaunchConfiguration('brake_thrust').perform(context)),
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
                'bend_linear': bend_linear,
                'stop_off_lane': LaunchConfiguration('stop_off_lane').perform(context).lower() in ('1', 'true', 'yes'),
                'max_angular': max_angular,
                'kp': kp,
                'ki': ki,
                'kd': kd,
                'avoid_obstacles': avoid_obstacles,
                'enable_brake_stop': enable_brake_stop,
                'brake_delay_s': brake_delay_s,
                'max_sensor_age_s': 1.5,
            }] + ([detector_config] if detector_config else [])
               + ([checkpoint_config, {
                   'checkpoints': True, 'wait_for_green': wait_for_green}] if checkpoint_config else []),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('launch_mavlink', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyS3'),
        DeclareLaunchArgument('baudrate', default_value='57600'),
        DeclareLaunchArgument('launch_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('min_linear', default_value='0.10'),
        DeclareLaunchArgument('max_linear', default_value='0.30'),
        DeclareLaunchArgument('bend_linear', default_value='0.20',
                              description='Speed in the tightest bends, m/s; max_linear is for straights'),
        DeclareLaunchArgument('stop_off_lane', default_value='false',
                              description='Stop when a line runs under the robot on the wrong side'),
        DeclareLaunchArgument('thrust_per_ms', default_value=THRUST_PER_MS,
                              description='Pixhawk thrust per 1 m/s, from the speed ladder'),
        DeclareLaunchArgument('max_thrust', default_value=MAX_THRUST,
                              description='Upper limit of the thrust number, 0..1'),
        DeclareLaunchArgument('odom_scale', default_value=ODOM_SCALE,
                              description='Real metres / reported metres, from the push test'),
        DeclareLaunchArgument('speed_gain', default_value=SPEED_GAIN,
                              description='Extra speed asked per 1 m/s of speed error; 0 = off'),
        DeclareLaunchArgument('speed_integral', default_value=SPEED_INTEGRAL,
                              description='How fast a lasting speed error is removed; 0 = off'),
        DeclareLaunchArgument('start_thrust', default_value=START_THRUST,
                              description='Least thrust until the wheels turn; 0 = off'),
        DeclareLaunchArgument('brake_thrust', default_value=BRAKE_THRUST,
                              description='Short reverse request when stopping; 0 = off'),
        DeclareLaunchArgument('max_angular', default_value='0.85'),
        DeclareLaunchArgument('kp', default_value='1.40'),
        DeclareLaunchArgument('ki', default_value='0.0'),
        DeclareLaunchArgument('kd', default_value='0.18'),
        DeclareLaunchArgument('avoid_obstacles', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_brake_stop', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('brake_delay_s', default_value='0.35'),
        DeclareLaunchArgument('detector_config', default_value='', description='Threshold tuner ROS YAML file'),
        DeclareLaunchArgument('checkpoint_config', default_value='', description='Optional checkpoint course ROS YAML file'),
        DeclareLaunchArgument('wait_for_green', default_value='true', choices=['true', 'false'],
                              description='Checkpoint course only: stand still until the light is green'),
        OpaqueFunction(function=_create_nodes),
    ])
