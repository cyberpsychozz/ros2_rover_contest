"""ROS 2 I/O for the autonomous race. Only this node publishes /cmd_vel."""
import json
from math import atan2, cos, radians, sin, tan
from time import monotonic

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from .mission import Mission
from .perception import Camera, blocked, scan_points
from .track import Track, clamp, wrap


def yaw_of(q):
    return atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


class RaceNode(Node):
    def __init__(self):
        super().__init__('rover_race')
        self.use_sim_time = bool(self.get_parameter('use_sim_time').value)
        allow_real_time = bool(self.declare_parameter('allow_real_time', False).value)
        if not self.use_sim_time and not allow_real_time:
            raise RuntimeError('This controller requires use_sim_time:=true unless allow_real_time:=true')
        path = get_package_share_directory('rover_contest') + '/config/track.yaml'
        self.declare_parameter('track', path)
        self.declare_parameter('mode', 'race')
        self.cmd_frame_id = str(self.declare_parameter('cmd_frame_id', 'base_footprint').value)
        self.min_linear = float(self.declare_parameter('min_linear', -0.23).value)
        self.max_linear = float(self.declare_parameter('max_linear', 0.37).value)
        self.max_angular = float(self.declare_parameter('max_angular', 1.20).value)
        imu_topic = str(self.declare_parameter('imu_topic', '/imu').value)
        self.use_odom_yaw = bool(self.declare_parameter('use_odom_yaw', False).value)
        self.fallback_hfov_deg = float(self.declare_parameter('fallback_hfov_deg', 0.0).value)
        self.max_sensor_age_s = float(self.declare_parameter('max_sensor_age_s', 0.40).value)
        self.publish_zero_when_idle = bool(self.declare_parameter('publish_zero_when_idle', True).value)
        wait_for_green = bool(self.declare_parameter('wait_for_green', True).value)
        mode = self.get_parameter('mode').value
        if mode not in ('race', 'lane'):
            raise ValueError('mode must be race or lane')
        with open(self.get_parameter('track').value, encoding='utf-8') as config:
            self.track = Track(yaml.safe_load(config))
        self.mission = Mission(self.track, mode, wait_for_green=wait_for_green)
        self.camera = Camera()
        self.bridge = CvBridge()
        self.pose = None
        self.last_odom = None
        self.imu_origin = None
        self.imu_yaw = None
        self.velocity = (0.0, 0.0)
        self.scan = np.empty((0, 2))
        self.received = {}
        self.frame = None
        self.stale_since = None
        self.last_state = None
        self.last_report = 0.0
        self.last_sim_time = None
        self.last_time_progress = monotonic()
        self._was_moving = False
        self._fallback_calib_logged = False
        self.command = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/race/status', 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_calibration,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        if not self.use_odom_yaw:
            self.create_subscription(Imu, imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_service(Trigger, '/race/estop', self.estop)
        self.create_service(Trigger, '/race/start', self.start_race)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def mark(self, stream, stamp):
        self.received[stream] = (monotonic(), stamp.sec + stamp.nanosec * 1e-9)

    def on_calibration(self, msg):
        self.camera.calibrate(msg.k)

    def on_image(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)
            return
        if self.camera.intrinsics is None and self.fallback_hfov_deg > 0.0:
            height, width = image.shape[:2]
            focal = (width / 2.0) / tan(radians(self.fallback_hfov_deg) / 2.0)
            self.camera.calibrate([focal, 0.0, width / 2.0, 0.0, focal, height / 2.0, 0.0, 0.0, 1.0])
            if not self._fallback_calib_logged:
                self._fallback_calib_logged = True
                self.get_logger().warning(
                    f'No /camera/camera_info; using fallback pinhole intrinsics ({width}x{height}, '
                    f'HFOV={self.fallback_hfov_deg:.1f} deg)')
        self.camera.update(image)
        self.frame = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.mark('camera', msg.header.stamp)

    def on_scan(self, msg):
        if msg.ranges and msg.angle_increment > 0 and not all(np.isnan(msg.ranges)):
            self.scan = scan_points(msg)
            self.mark('scan', msg.header.stamp)

    def on_imu(self, msg):
        yaw = yaw_of(msg.orientation)
        if not np.isfinite(yaw):
            return
        if self.imu_origin is None:
            self.imu_origin = yaw
        self.imu_yaw = wrap(yaw - self.imu_origin + self.track.spawn[2])
        self.mark('imu', msg.header.stamp)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = yaw_of(q)
        v = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        if self.use_odom_yaw:
            if not np.all(np.isfinite([p.x, p.y, yaw, *v])):
                return
            if self.imu_origin is None:
                self.imu_origin = yaw
            heading_yaw = wrap(yaw - self.imu_origin + self.track.spawn[2])
        else:
            if self.imu_yaw is None or not np.all(np.isfinite([p.x, p.y, yaw, *v])):
                return
            heading_yaw = self.imu_yaw
        if self.last_odom is None:
            self.pose = self.track.spawn.copy()
        else:
            x, y = self.last_odom
            travel = cos(yaw)*(p.x-x) + sin(yaw)*(p.y-y)
            # Delta from wheel odometry; heading from IMU or EKF3-fused /odom yaw.
            heading = self.pose[2] + 0.5*wrap(heading_yaw - self.pose[2])
            self.pose += [travel*cos(heading), travel*sin(heading), 0.0]
        self.pose[2] = heading_yaw
        self.last_odom = p.x, p.y
        self.velocity = v
        self.mark('odom', msg.header.stamp)

    def publish(self, linear=0.0, angular=0.0):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.cmd_frame_id
        out.twist.linear.x = float(clamp(linear, self.min_linear, self.max_linear))
        out.twist.angular.z = float(clamp(angular, -self.max_angular, self.max_angular))
        self.command.publish(out)

    def start_race(self, _request, reply):
        self.mission.start_now()
        reply.success = True
        reply.message = f'Start requested (state={self.mission.state})'
        return reply

    def estop(self, _request, reply):
        self.mission.fail('emergency_stop')
        self.publish()
        self._was_moving = False
        reply.success = True
        reply.message = 'Stop latched. Reset simulator before restarting the race.'
        return reply

    def tick(self):
        wall = monotonic()
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.use_sim_time and self.last_sim_time is not None and now < self.last_sim_time - 0.01:
            self.mission.fail('clock_reset')
        if now != self.last_sim_time:
            self.last_time_progress = wall
        self.last_sim_time = now
        ready = now > 0 and self.camera.intrinsics is not None and wall-self.last_time_progress < 1.0
        ages = {}
        streams = ('camera', 'scan', 'odom') if self.use_odom_yaw else ('camera', 'scan', 'odom', 'imu')
        for stream in streams:
            received, stamped = self.received.get(stream, (-np.inf, -np.inf))
            age = now-stamped
            ages[stream] = round(age, 3) if np.isfinite(age) else None
            ready = ready and wall-received < 1.0 and -0.15 <= age < self.max_sensor_age_s

        reason = ''
        v = w = 0.0
        if ready:
            self.stale_since = None
            v, w = self.mission.step(now, self.pose, *self.velocity, self.scan,
                                     self.camera, self.frame)
            if not np.isfinite(v) or not np.isfinite(w):
                v, w = self.mission.fail('invalid_command')
            elif blocked(self.scan, v):
                v = w = 0.0
                reason = 'obstacle'
        else:
            reason = 'waiting_for_fresh_sensors'
            if self.stale_since is None:
                self.stale_since = wall
            if (self.mission.started_at is not None and wall-self.stale_since > 1.0
                    and self.mission.state not in ('done', 'fault')):
                self.mission.fail(reason)

        is_moving = abs(v) > 1e-9 or abs(w) > 1e-9
        if self.publish_zero_when_idle or is_moving or self._was_moving or self.mission.state in ('done', 'fault'):
            self.publish(v, w)
        self._was_moving = is_moving
        race = self.mission
        if race.state != self.last_state or wall-self.last_report >= 0.4:
            report = dict(state=race.state, sim_s=round(now, 2), progress_m=round(race.progress, 3),
                          pose=None if self.pose is None else self.pose.round(3).tolist(),
                          v=round(v, 3), w=round(w, 3), signal=race.signal,
                          gate_frames=race.gate_frames, block_sides=race.block_sides, bay=race.bay,
                          ready=ready, ages_s=ages, reason=race.failure or reason)
            self.status.publish(String(data=json.dumps(report)))
            if race.state != self.last_state:
                self.get_logger().info(json.dumps(report))
            self.last_state, self.last_report = race.state, wall


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RaceNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
