"""Run the real lane_follower node on stand-ins for ROS, so no ROS install is needed."""
import json
import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from rover_contest import lane_follower

from test_traffic_light import GREEN, RED, YELLOW, start_line


class Message(SimpleNamespace):
    """A ROS message whose fields appear on first use."""

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = Message()
        setattr(self, name, value)
        return value


class FakeNode:
    params = {}

    def __init__(self, _name):
        self.sent, self.services, self.declared = {}, {}, {}

    def declare_parameter(self, name, default, _descriptor=None):
        self.declared[name] = default
        return SimpleNamespace(value=self.params.get(name, default))

    def create_publisher(self, _type, topic, _qos):
        return SimpleNamespace(
            publish=lambda msg: self.sent.__setitem__(topic, msg), get_subscription_count=lambda: 0)

    def create_subscription(self, *_args):
        pass

    def create_service(self, _type, name, callback):
        self.services[name] = callback

    def create_timer(self, *_args):
        pass

    def destroy_node(self):
        pass

    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))


class Robot:
    """The node plus a clock and sensors. One frame() is one camera image and three ticks."""

    def __init__(self, node, clock):
        self.node, self.clock, self.x = node, clock, 0.0

    def enable(self, on=True):
        self.node.on_mavlink_status(SimpleNamespace(data=json.dumps({'enabled': on})))

    def frame(self, image, count=1, lidar=True, odom=True):
        for _ in range(count):
            self.enable(self.node.control_enabled)
            if lidar:
                self.node.on_scan(SimpleNamespace(
                    ranges=[3.0] * 60, angle_min=-3.1, angle_increment=0.1, range_min=0.05, range_max=12.0))
            self.node.on_image(SimpleNamespace(image=image, header=None))
            for _ in range(3):
                self.clock.now += 0.05
                if odom:
                    self.node.on_odom(self.odom())
                self.node.tick()

    def odom(self):
        msg = Message()
        msg.pose.pose.position = SimpleNamespace(x=self.x, y=0.0)
        msg.pose.pose.orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
        msg.twist.twist.linear.x = 0.0
        msg.twist.twist.angular.z = 0.0
        return msg

    def go(self):
        return self.node.services['/checkpoints/go'](None, SimpleNamespace())

    @property
    def speed(self):
        twist = self.node.sent['/cmd_vel'].twist
        return twist.linear.x, twist.angular.z

    @property
    def status(self):
        self.node.last_report = 0.0
        self.node.tick()
        return json.loads(self.node.sent['/lane/status'].data)


def make_drive(monkeypatch):
    """Return drive(scenario, **parameters): runs scenario(robot) inside the node's main()."""
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(lane_follower, 'monotonic', lambda: clock.now)

    def run(scenario, **params):
        ran = []
        rclpy = {
            'init': lambda args=None: None, 'ok': lambda: True, 'shutdown': lambda: None,
            'spin': lambda node: ran.append(scenario(Robot(node, clock))),
        }
        bridge = SimpleNamespace(imgmsg_to_cv2=lambda msg, _encoding: msg.image)
        for name, content in {
            'rclpy': rclpy,
            'rclpy.node': {'Node': FakeNode},
            'rclpy.qos': {'qos_profile_sensor_data': None},
            'cv_bridge': {'CvBridge': lambda: bridge, 'CvBridgeError': RuntimeError},
            'geometry_msgs': {}, 'geometry_msgs.msg': {'TwistStamped': Message},
            'rcl_interfaces': {}, 'rcl_interfaces.msg': {'ParameterDescriptor': Message},
            'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': Message},
            'sensor_msgs': {}, 'sensor_msgs.msg': {'Image': Message, 'LaserScan': Message},
            'std_msgs': {}, 'std_msgs.msg': {'String': Message},
            'std_srvs': {}, 'std_srvs.srv': {'Trigger': Message},
        }.items():
            module = ModuleType(name)
            vars(module).update(content)
            monkeypatch.setitem(sys.modules, name, module)
        monkeypatch.setattr(FakeNode, 'params', {'checkpoints': True, **params})
        lane_follower.main()
        assert len(ran) == 1
    return run


@pytest.fixture
def drive(monkeypatch):
    return make_drive(monkeypatch)


def road(lamp=None, braking_bars=False):
    """Start line with a lane to follow, optionally with the yellow braking zone in view."""
    image = start_line(lamp)
    image[256:, :] = (125, 80, 35)
    image[256:, 144:150] = (90, 185, 230)
    image[256:, 490:496] = (230, 230, 230)
    if braking_bars:
        image[330:415, 150:490] = (90, 185, 230)
    return image


def test_braking_stop_is_kept_until_green(drive):
    def scenario(robot):
        robot.enable()
        for lamp in (RED, YELLOW, None):
            robot.frame(road(lamp, braking_bars=True), count=10)
            assert robot.speed == (0.0, 0.0)
            assert robot.status['brake_state'] == 'waiting'
        assert robot.status['reason'] == 'wait_green'

        robot.frame(road(GREEN), count=2)
        assert robot.speed == (0.0, 0.0)
        status = robot.status
        assert (status['light'], status['green_frames']) == ('green', 2)
        assert status['light_blob'][:2] == [134, 232]

        robot.frame(road(GREEN))
        assert robot.speed[0] > 0.0
        assert robot.status['checkpoint'] == 'start_and_brake'
        assert robot.status['brake_state'] == 'armed'
        assert robot.status['light'] == 'off'

        # The stop still works in the real braking zone.
        robot.frame(road(braking_bars=True), count=8)
        assert robot.node.brake.state == 'approach'     # these wheels stand still, so it never gets there
        robot.node.brake.remaining_m = 0.0
        robot.frame(road(), count=1)
        assert robot.node.brake.state == 'holding'
        assert robot.speed == (0.0, 0.0)
        robot.frame(road(), count=14)
        assert robot.status['checkpoint'] == 'blocks'
    drive(scenario)


def test_position_before_green_does_not_count(drive):
    def scenario(robot):
        robot.enable()
        for robot.x in (0.0, 12.0, -3.0):
            robot.frame(road(RED))
        robot.frame(road(GREEN), count=3)
        assert robot.status['odom_distance_m'] == 0.0
        assert robot.status['checkpoint_fault'] == ''
        robot.x += 0.15
        robot.frame(road())
        assert robot.status['odom_distance_m'] == 0.15
    drive(scenario)


def test_green_before_control_is_enabled_does_not_start(drive):
    def scenario(robot):
        robot.frame(road(GREEN), count=10)
        assert robot.speed == (0.0, 0.0)
        assert robot.status['light'] == 'green'
        assert robot.status['green_frames'] == 0
    drive(scenario)


def test_lost_lidar_resets_green_count(drive):
    def scenario(robot):
        robot.enable()
        robot.frame(road(GREEN), count=2)
        robot.clock.now += 2.0
        robot.frame(road(GREEN), count=5, lidar=False)
        assert robot.speed == (0.0, 0.0)
        assert robot.status['reason'] == 'waiting_for_fresh_sensors'
        assert robot.status['green_frames'] == 0
    drive(scenario)


def test_lost_odometry_never_starts_the_rover(drive):
    # Lane driving may go on without odometry, but waiting for green must not turn into driving.
    def scenario(robot):
        robot.enable()
        robot.frame(road(GREEN), count=2)
        robot.clock.now += 1.0
        robot.frame(road(GREEN), count=10, odom=False)
        assert robot.speed == (0.0, 0.0)
        assert robot.status['checkpoint'] == 'wait_green'
        assert robot.status['reason'] == 'waiting_for_checkpoint_odom'
        assert not robot.go().success
        robot.frame(road(GREEN), count=3)
        assert robot.speed[0] > 0.0
    drive(scenario)


def test_manual_go_only_while_waiting(drive):
    def scenario(robot):
        robot.frame(road(RED))
        assert not robot.go().success  # control is off
        robot.enable()
        robot.frame(road(RED))
        assert robot.go().success
        robot.frame(road(RED))
        assert robot.speed[0] > 0.0
        assert robot.status['brake_state'] == 'armed'
        assert not robot.go().success  # already driving
    drive(scenario)


def test_wait_for_green_off_and_second_attempt(drive):
    def no_wait(robot):
        robot.enable()
        robot.frame(road(RED))
        assert robot.speed[0] > 0.0
        assert robot.status['brake_state'] == 'armed'
    drive(no_wait, wait_for_green=False)

    def twice(robot):
        for _ in range(2):
            robot.enable()
            robot.frame(road(RED), count=3)
            assert robot.speed == (0.0, 0.0)
            assert robot.status['brake_state'] == 'waiting'
            robot.frame(road(GREEN), count=3)
            assert robot.speed[0] > 0.0
            robot.enable(False)
            robot.frame(road())
            assert robot.speed == (0.0, 0.0)
    drive(twice)
