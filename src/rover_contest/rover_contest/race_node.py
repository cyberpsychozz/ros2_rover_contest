"""ROS 2 I/O for the autonomous race. Only this node publishes /cmd_vel."""
import json
from math import atan2, cos, sin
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
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('This controller requires use_sim_time:=true and an isolated simulator')
        path = get_package_share_directory('rover_contest') + '/config/track.yaml'
        self.declare_parameter('track', path)
        self.declare_parameter('mode', 'race')
        mode = self.get_parameter('mode').value
        if mode not in ('race', 'lane'):
            raise ValueError('mode must be race or lane')
        with open(self.get_parameter('track').value, encoding='utf-8') as config:
            self.track = Track(yaml.safe_load(config))
        self.mission = Mission(self.track, mode)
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
        self.command = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/race/status', 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_calibration,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_service(Trigger, '/race/estop', self.estop)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def mark(self, stream, stamp):
        self.received[stream] = (monotonic(), stamp.sec + stamp.nanosec * 1e-9)

    def on_calibration(self, msg):
        self.camera.calibrate(msg.k)

    def on_image(self, msg):
        try:
            self.camera.update(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
        except CvBridgeError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)
            return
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
        if self.imu_yaw is None or not np.all(np.isfinite([p.x, p.y, yaw, *v])):
            return
        if self.last_odom is None:
            self.pose = self.track.spawn.copy()
        else:
            x, y = self.last_odom
            travel = cos(yaw)*(p.x-x) + sin(yaw)*(p.y-y)
            # Delta from wheel odometry; heading from the independent simulated IMU.
            heading = self.pose[2] + 0.5*wrap(self.imu_yaw - self.pose[2])
            self.pose += [travel*cos(heading), travel*sin(heading), 0.0]
        self.pose[2] = self.imu_yaw
        self.last_odom = p.x, p.y
        self.velocity = v
        self.mark('odom', msg.header.stamp)

    def publish(self, linear=0.0, angular=0.0):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_footprint'
        out.twist.linear.x = float(clamp(linear, -0.23, 0.37))
        out.twist.angular.z = float(clamp(angular, -1.20, 1.20))
        self.command.publish(out)

    def estop(self, _request, reply):
        self.mission.fail('emergency_stop')
        self.publish()
        reply.success = True
        reply.message = 'Stop latched. Reset simulator before restarting the race.'
        return reply

    def tick(self):
        wall = monotonic()
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_sim_time is not None and now < self.last_sim_time - 0.01:
            self.mission.fail('clock_reset')
        if now != self.last_sim_time:
            self.last_time_progress = wall
        self.last_sim_time = now
        ready = now > 0 and self.camera.intrinsics is not None and wall-self.last_time_progress < 1.0
        ages = {}
        for stream in ('camera', 'scan', 'odom', 'imu'):
            received, stamped = self.received.get(stream, (-np.inf, -np.inf))
            age = now-stamped
            ages[stream] = round(age, 3) if np.isfinite(age) else None
            ready = ready and wall-received < 1.0 and -0.15 <= age < 0.40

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

        self.publish(v, w)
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
