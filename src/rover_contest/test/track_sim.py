"""Drive the real lane_follower node round a drawn track, without ROS and without the robot.

    python3 src/rover_contest/test/track_sim.py --first right --occupied left --laps 3

The track is a flat map made from the teacher's simulator (data/track_map.png, 5 mm per pixel).
The camera picture is that map seen through the ground model of RoadScanner, plus the boxes. The
lidar is a ray cast. The motors are ModelRover with the real SpeedController from the bridge.

Faults measured on 2026-12-25 are built in: gyro bias, wrong odometry scale, wandering heading,
late turning, camera stalls. NOT modelled: glare, bumps, slipping wheels, lens distortion. So a
good lap here means that the logic works, not that the robot will do the same on the real track.
"""
import argparse
import importlib.util
import json
import math
import sys
from collections import deque
from pathlib import Path
from types import ModuleType, SimpleNamespace

import cv2 as cv
import numpy as np
import pytest
import yaml

from rover_contest.geometry import CAMERA_DEPTH_K, CAMERA_X_M, LANE_WIDTH_M

from test_wait_green_node import FakeNode, Message, make_drive


def import_motor_model():
    """test_speed_control imports the bridge, which imports ROS. Lend it empty stand-ins if needed."""
    names = {'geometry_msgs.msg': ('TransformStamped', 'TwistStamped'), 'nav_msgs.msg': ('Odometry',),
             'rcl_interfaces.msg': ('ParameterDescriptor',), 'rclpy.node': ('Node',), 'rclpy.qos': ('qos_profile_sensor_data',), 'sensor_msgs.msg': ('LaserScan',),
             'std_msgs.msg': ('String',), 'std_srvs.srv': ('SetBool', 'Trigger'), 'tf2_ros': ('TransformBroadcaster',)}
    lent = {}
    if importlib.util.find_spec('rclpy') is None:
        for name, content in names.items():
            module = ModuleType(name)
            vars(module).update({item: FakeNode if item == 'Node' else Message for item in content})
            lent[name] = module
            lent.setdefault(name.split('.')[0], ModuleType(name.split('.')[0]))
    sys.modules.update(lent)
    try:
        import test_speed_control
        return test_speed_control
    finally:
        for name in lent:
            del sys.modules[name]


motors = import_motor_model()
DT, ModelRover, controller = motors.DT, motors.ModelRover, motors.controller

PX_PER_M, MAP_X0, MAP_Y0 = 200, 2.6, 2.35
OUTSIDE, FLOOR, ROAD, START, BRAKE, BAY, BAY_LINE, WHITE, YELLOW = range(9)
COLORS = np.array([(200, 205, 205), (207, 217, 217), (95, 68, 42), (120, 125, 60), (84, 105, 118),
                   (165, 90, 50), (225, 225, 220), (235, 235, 235), (90, 190, 235)], np.uint8)
HORIZON, CAMERA_Z = 245.4, 0.103
PX_AT_1M = 7.131 / LANE_WIDTH_M * CAMERA_DEPTH_K   # picture width of 1 m, seen from 1 m away
FRONT, REAR, HALF_WIDTH = 0.100, -0.179, 0.110     # robot outline in base_link
WHEELS = np.array([(x, y) for x in (-0.03, 0.0, 0.03) for y in (0.085, 0.11, -0.085, -0.11)])
OUTLINE = np.array([(x, y) for x in np.linspace(REAR, FRONT, 40) for y in (-HALF_WIDTH, HALF_WIDTH)]
                   + [(x, y) for x in (REAR, FRONT) for y in np.linspace(-HALF_WIDTH, HALF_WIDTH, 30)])
ORANGE, GREEN, WOOD, CARD = (40, 120, 235), (110, 190, 60), (30, 40, 60), (235, 235, 235)
STRIPES = (40, 40, 190), (200, 190, 195)           # the flag of the gate, as in the real pictures
STOP_LINE_X, ARM_X, FINISH_X = -0.62, -1.02, -1.42
# Marks that are not lane lines: finish squares, brake bars, stop line, front of the bays (x0, x1, y0, y1).
NOT_LINES = [(-1.48, -1.36, -2.03, -1.50), (1.12, 1.48, -2.0, -1.47), (-0.70, -0.58, -1.05, -0.72),
             (-1.54, -0.40, 0.24, 1.20)]


class Box:
    """An upright box: x and y range on the map, height range, colour, and whether the lidar sees it."""

    def __init__(self, x, y, size_x, size_y, z0, z1, color, lidar=True):
        self.x0, self.x1, self.y0, self.y1 = x - size_x / 2, x + size_x / 2, y - size_y / 2, y + size_y / 2
        self.z0, self.z1, self.color, self.lidar = z0, z1, color, lidar

    def distance(self, origin, directions):
        """Distance along each ray to the box, inf where the ray misses it."""
        with np.errstate(divide='ignore', invalid='ignore'):
            tx = (np.array([[self.x0], [self.x1]]) - origin[0]) / directions[:, 0]
            ty = (np.array([[self.y0], [self.y1]]) - origin[1]) / directions[:, 1]
        near = np.maximum(tx.min(axis=0), ty.min(axis=0))
        far = np.minimum(tx.max(axis=0), ty.max(axis=0))
        return np.where((far >= near) & (near > 0), near, np.inf)

    def contains(self, points):
        return ((points[:, 0] > self.x0) & (points[:, 0] < self.x1)
                & (points[:, 1] > self.y0) & (points[:, 1] < self.y1))


class World:
    """The track with its boxes, and the judge who writes down what the robot did."""

    def __init__(self, first='left', occupied='left', gate='closed', flag=True, block_shift=0.0, squeeze=0.0):
        self.map = cv.imread(str(Path(__file__).parent / 'data' / 'track_map.png'), cv.IMREAD_GRAYSCALE)
        self.lines = (self.map == WHITE) | (self.map == YELLOW)
        for x0, x1, y0, y1 in NOT_LINES:
            self.lines[self._row(y1):self._row(y0), self._col(x0):self._col(x1)] = False
        self.colors = COLORS[self.map]
        # squeeze: how much closer to the middle of the lane the blocks stand, i.e. a narrower gap
        left, right = 1.532 + block_shift + squeeze, 1.908 + block_shift - squeeze
        sides = (left, right, left) if first == 'left' else (right, left, right)
        self.blocks = [Box(x, y, 0.085, 0.18, 0, 0.2, ORANGE) for x, y in zip((-0.19, -0.68, -1.17), sides)]
        self.marker = Box(-1.22 if occupied == 'left' else -0.68, 0.87, 0.12, 0.18, 0, 0.2, GREEN)
        self.gate_foot = Box(ARM_X, -0.63, 0.05, 0.04, 0, 0.06, ORANGE, lidar=False)
        self.flag = flag
        self.set_gate(gate)

    @staticmethod
    def _col(x):
        return int((x + MAP_X0) * PX_PER_M)

    @staticmethod
    def _row(y):
        return int((MAP_Y0 - y) * PX_PER_M)

    def set_gate(self, state):
        self.gate = state
        if state == 'closed':
            self.arm = [Box(ARM_X, -0.815, 0.012, 0.33, 0.044, 0.056, WOOD, lidar=False),
                        Box(ARM_X, -0.72, 0.014, 0.06, 0.044, 0.056, (60, 60, 230), lidar=False),
                        *[Box(ARM_X, -0.983, 0.004, 0.05, z, z + 0.012, color, lidar=self.flag)
                          for i, z in enumerate(np.arange(0.05, 0.165, 0.012)) for color in [STRIPES[i % 2]]]]
        else:
            self.arm = [Box(ARM_X, -0.65, 0.012, 0.012, 0.05, 0.38, WOOD, lidar=False)]

    @property
    def boxes(self):
        return [*self.blocks, self.marker, self.gate_foot, *self.arm]

    def ground(self, points):
        col = ((points[:, 0] + MAP_X0) * PX_PER_M).astype(int)
        row = ((MAP_Y0 - points[:, 1]) * PX_PER_M).astype(int)
        inside = (col >= 0) & (col < self.map.shape[1]) & (row >= 0) & (row < self.map.shape[0])
        kinds, lines = np.zeros(len(points), np.uint8), np.zeros(len(points), bool)
        kinds[inside] = self.map[row[inside], col[inside]]
        lines[inside] = self.lines[row[inside], col[inside]]
        return kinds, lines


def place(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2])


COLUMN_RAYS = np.stack((np.ones(640), (320 - np.arange(640)) / PX_AT_1M), axis=-1)
# Picture (column, row, 1) -> ground (x, y, 1) in base_link, the inverse of the model in RoadScanner.
PICTURE_TO_GROUND = np.array([[0, CAMERA_X_M, CAMERA_DEPTH_K - CAMERA_X_M * HORIZON],
                              [-CAMERA_DEPTH_K / PX_AT_1M, 0, 320 * CAMERA_DEPTH_K / PX_AT_1M],
                              [0, 1, -HORIZON]])
FIRST_ROW = 247
SKY = np.tile(np.array((170, 175, 180), np.uint8), (480, 640, 1))


def picture(world, pose, rng):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    ground_to_map = np.array([[PX_PER_M * c, -PX_PER_M * s, PX_PER_M * (pose[0] + MAP_X0) - 0.5],
                              [-PX_PER_M * s, -PX_PER_M * c, PX_PER_M * (MAP_Y0 - pose[1]) - 0.5], [0, 0, 1]])
    skip_sky = np.array([[1, 0, 0], [0, 1, FIRST_ROW], [0, 0, 1]])
    image = SKY.copy()
    image[FIRST_ROW:] = cv.warpPerspective(
        world.colors, ground_to_map @ PICTURE_TO_GROUND @ skip_sky, (640, 480 - FIRST_ROW),
        flags=cv.INTER_NEAREST | cv.WARP_INVERSE_MAP, borderMode=cv.BORDER_CONSTANT,
        borderValue=tuple(int(v) for v in COLORS[OUTSIDE]))
    camera = place(np.array([[CAMERA_X_M, 0.0]]), pose)[0]
    rays = place(COLUMN_RAYS, (0, 0, pose[2]))
    seen = [(box, box.distance(camera, rays)) for box in world.boxes]
    for box, depth in sorted(seen, key=lambda item: -np.min(item[1])):
        columns = np.flatnonzero(depth < 5.0)
        if len(columns):
            k = CAMERA_DEPTH_K / CAMERA_Z / np.maximum(depth[columns], 0.02)
            top, bottom = HORIZON + k * (CAMERA_Z - box.z1), HORIZON + k * (CAMERA_Z - box.z0) + 1
            first = max(0, int(top.min()))
            rows = np.arange(first, min(480, int(bottom.max()) + 1))[:, None]
            part = image[first:first + len(rows), columns[0]:columns[-1] + 1]
            covered = np.zeros(part.shape[:2], bool)
            covered[:, columns - columns[0]] = (rows >= top.astype(int)) & (rows < bottom.astype(int))
            part[covered] = box.color
    return cv.add(image, NOISE[rng.integers(len(NOISE))])


NOISE = np.random.default_rng(1).integers(0, 11, (8, 480, 640, 1), np.uint8).repeat(3, axis=3)


LIDAR_ANGLES = np.linspace(-math.pi, math.pi, 500, endpoint=False)


def lidar(world, pose, rng):
    """Ranges as the driver sends them: scan_points() turns the scanner round by 180 degrees."""
    origin = place(np.array([[-0.130, 0.0]]), pose)[0]
    rays = -place(np.stack((np.cos(LIDAR_ANGLES), np.sin(LIDAR_ANGLES)), -1), (0, 0, pose[2]))
    room = Box(0, 0, 8.0, 7.4, 0, 2, CARD)
    with np.errstate(divide='ignore', invalid='ignore'):
        tx = np.maximum((room.x0 - origin[0]) / rays[:, 0], (room.x1 - origin[0]) / rays[:, 0])
        ty = np.maximum((room.y0 - origin[1]) / rays[:, 1], (room.y1 - origin[1]) / rays[:, 1])
    ranges = np.minimum(tx, ty)
    for box in world.boxes:
        if box.lidar:
            ranges = np.minimum(ranges, box.distance(origin, rays))
    ranges = ranges + rng.normal(0, 0.005, len(ranges))
    ranges[rng.random(len(ranges)) < 0.03] = np.inf
    return ranges


class Lap:
    """One attempt. run() returns the judge's notes."""

    def __init__(self, robot, world, seed=0, start=(-1.60, -1.74, 0.0), faults=True, rover=None,
                 camera_hz=15, keep_track=False, stage=None):
        self.robot, self.world, self.rng = robot, world, np.random.default_rng(seed)
        self.rover, self.speed_control = ModelRover(**(rover or {})), controller()
        self.pose = np.array(start, float)
        r = self.rng
        self.pose += (0.0, r.uniform(-0.03, 0.03), r.uniform(-0.05, 0.05)) if faults else 0.0
        self.gyro_bias = 0.014 * r.choice((-1, 1)) if faults else 0.0
        self.odom_scale = r.uniform(0.96, 1.04) if faults else 1.0
        self.turn_gain = r.uniform(0.92, 1.08) if faults else 1.0
        self.yaw_drift = r.uniform(-0.008, 0.008) if faults else 0.0
        self.stalls, self.stage = faults, stage
        self.commands = deque([0.0] * int(round(0.18 / DT)))
        self.w = self.wheel_speed = self.thrust = 0.0
        self.odom = np.zeros(3)
        self.camera_period = 1.0 / camera_hz
        self.keep_track, self.track = keep_track, []
        self.notes = dict(line=[], hit=[], brake_stop_s=0.0, brake_at=None, park_s=0.0, bay=None, gate_stop_m=None,
                          passed_gate=False, finished=None, stopped_after_finish=False, stages=[])
        self.gate_t = None
        self.travelled = self.stopped_s = self.waiting_s = self.t = 0.0

    def move(self):
        twist = self.robot.node.sent['/cmd_vel'].twist if '/cmd_vel' in self.robot.node.sent else None
        v, w = (twist.linear.x, twist.angular.z) if twist else (0.0, 0.0)
        k = int(round(self.t / DT))
        backwards = v < 0 or (v == 0 and self.thrust < 0 and self.rover_dir < 0)
        if k % 5 == 0:
            self.rover_dir = -1 if backwards else 1
            self.thrust = self.speed_control.step(v, self.wheel_speed, 0.1)
        # ModelRover only knows forwards: mirror it to drive backwards.
        self.wheel_speed = self.rover_dir * self.rover.step(self.rover_dir * self.thrust)
        real = self.rover_dir * self.rover.real_speed
        self.commands.append(w)
        self.w += (self.commands.popleft() * self.turn_gain - self.w) * DT / 0.06
        middle = self.pose[2] + 0.5 * self.w * DT
        self.pose += (real * DT * math.cos(middle), real * DT * math.sin(middle), self.w * DT)
        self.real = real
        self.travelled += abs(real) * DT
        yaw = self.odom[2]
        seen = self.wheel_speed * self.odom_scale
        self.odom += (seen * DT * math.cos(yaw), seen * DT * math.sin(yaw), (self.w + self.yaw_drift) * DT)

    def send_odom(self):
        msg = self.robot.odom()
        x, y, yaw = self.odom
        msg.pose.pose.position = SimpleNamespace(x=x, y=y)
        msg.pose.pose.orientation = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        msg.twist.twist.linear.x = self.wheel_speed * self.odom_scale
        msg.twist.twist.angular.z = self.w + self.gyro_bias + self.rng.normal(0, 0.01)
        self.robot.node.on_odom(msg)

    def judge(self):
        notes, world = self.notes, self.world
        x, y, yaw = self.pose
        kinds, lines = world.ground(place(WHEELS, self.pose))
        in_bays = -1.54 < x < -0.36 and y > -0.05
        where = (round(self.t, 1), round(float(x), 2), round(float(y), 2))
        if (lines.any() or (kinds == FLOOR).any()) and not in_bays:
            if not notes['line'] or self.t - notes['line'][-1][0] > 0.5:
                notes['line'].append(where)
        outline = place(OUTLINE, self.pose)
        for name, box in [(f'block{i + 1}', b) for i, b in enumerate(world.blocks)] + [
                ('marker', world.marker)] + [('arm', b) for b in world.arm if world.gate == 'closed']:
            if box.contains(outline).any() and name not in [h[0] for h in notes['hit']]:
                notes['hit'].append((name, *where))
        still = abs(self.real) < 0.005 and abs(self.w) < 0.02
        self.stopped_s = self.stopped_s + DT if still else 0.0
        if self.gate_t is None and x > -1.26:
            self.gate_t = self.t          # the first gate, 16 cm after the start line
        if 1.12 < x < 1.48 and y < -1.4:
            notes['brake_stop_s'] = max(notes['brake_stop_s'], round(self.stopped_s, 1))
            if notes['brake_at'] is None and self.stopped_s > 0.1:
                notes['brake_at'] = (round(self.t - self.gate_t, 1), round(float(x - 1.12), 2))
        if (world.ground(outline)[0] == BAY).mean() > 0.99 or (
                (outline[:, 1] > 0.48).all() and (abs(outline[:, 0] + 0.95) < 0.53).all()):
            notes['bay'] = 'left' if x < -0.95 else 'right'
            notes['park_s'] = max(notes['park_s'], round(self.stopped_s, 1))
        front = place(np.array([[FRONT, 0.0]]), self.pose)[0]
        if -1.1 < y < -0.6 and abs(math.cos(yaw) + 1) < 0.2:
            gap = front[0] - STOP_LINE_X
            if self.stopped_s > 0.5 and world.gate == 'closed' and gap < 0.6 and notes['gate_stop_m'] is None:
                notes['gate_stop_m'] = round(gap, 3)
            if notes['gate_stop_m'] is not None and world.gate == 'closed':
                self.waiting_s += DT
                if self.waiting_s > 3.5:
                    world.set_gate('open')
            if x < ARM_X - 0.2:
                notes['passed_gate'] = True
        if notes['finished'] is None and notes['passed_gate'] and y < -1.4 and -1.6 < x and x > FINISH_X:
            notes['finished'] = round(self.t, 1)
        if notes['finished'] is not None and self.stopped_s > 1.0:
            notes['stopped_after_finish'] = True
            notes['stop_after_m'] = round(x - FINISH_X, 2)

    def run(self, seconds=240.0, until=None):
        node, clock = self.robot.node, self.robot.clock
        start = clock.now
        next_image = next_scan = next_tick = next_odom = next_enable = 0.0
        pictures = deque()
        self.rover_dir, self.real, stage = 1, 0.0, ''
        while self.t < seconds:
            clock.now = start + self.t
            self.move()
            if self.t >= next_enable:
                self.robot.enable()
                next_enable += 0.5
            if self.t >= next_odom:
                self.send_odom()
                next_odom += 0.05
            if self.t >= next_scan:
                node.on_scan(SimpleNamespace(ranges=lidar(self.world, self.pose, self.rng).tolist(),
                                             angle_min=LIDAR_ANGLES[0], angle_increment=2 * math.pi / 500,
                                             range_min=0.05, range_max=12.0))
                next_scan += 0.1
            if self.t >= next_image:
                pictures.append((self.t + 0.06, picture(self.world, self.pose, self.rng)))
                stall = self.stalls and self.rng.random() < 0.01
                next_image = self.t + (0.4 if stall else self.camera_period)
            while pictures and pictures[0][0] <= self.t:
                node.on_image(SimpleNamespace(image=pictures.popleft()[1], header=None))
            if self.t >= next_tick:
                node.tick()
                next_tick += 0.05
                stage = node.course.state if node.course is not None else ''
                if not self.notes['stages'] or self.notes['stages'][-1][1] != stage:
                    self.notes['stages'].append((round(self.t, 1), stage))
                if self.keep_track:
                    status = json.loads(node.sent['/lane/status'].data) if '/lane/status' in node.sent else {}
                    self.track.append((round(self.t, 2), *self.pose.round(3).tolist(), round(self.real, 3), status))
                if self.stage and node.control_enabled and self.t > 0.5:
                    node.course.change(self.stage, clock.now)   # start in the middle of the lap
                    node.brake.state, self.stage = 'done', None
            self.judge()
            self.t += DT
            if until is not None and until(self):
                break
            if self.notes['stopped_after_finish'] or self.stopped_s > 40.0:
                break
        self.notes['time'] = round(self.t, 1)
        self.notes['blocks'] = node.course.blocks_passed if node.course is not None else None
        return self.notes


def drive_lap(world, params=None, seconds=240.0, until=None, **lap):
    """Run one attempt inside the node's main() and return (notes, Lap)."""
    result = []

    def scenario(robot):
        robot.node.last_report = -1e9
        attempt = Lap(robot, world, **lap)
        attempt.run(seconds, until)
        result.append(attempt)

    with pytest.MonkeyPatch.context() as patch:
        make_drive(patch)(scenario, **{**ROBOT_PARAMS, **(params or {})})
    return result[0].notes, result[0]


def robot_settings():
    """config/settings.yaml: the simulator drives with the same values as the robot."""
    path = Path(__file__).parents[1] / 'config' / 'settings.yaml'
    content = yaml.safe_load(path.read_text(encoding='utf-8'))
    return {**content['/**']['ros__parameters'], **content['lane_follower']['ros__parameters']}


ROBOT_PARAMS = {**robot_settings(), 'wait_for_green': False}


def points(notes, occupied):
    """Points as in the rules, without the traffic light (5), the bumps (4) and penalties."""
    free = 'right' if occupied == 'left' else 'left'
    hit = {h[0] for h in notes['hit']}
    parked = notes['bay'] == free and notes['park_s'] >= 2.0 and 'marker' not in hit
    stages = [s for _, s in notes['stages']]
    gate_ok = notes['gate_stop_m'] is not None and 0.0 < notes['gate_stop_m'] <= 0.40
    return ((6 if notes['brake_stop_s'] >= 1.0 else 0) + 4
            + 3 * sum(f'block{i}' not in hit for i in (1, 2, 3)) * (notes['blocks'] or 0) // 3
            + (7 if parked else 0) + (2 if parked and any(s.startswith('gate') for s in stages) else 0)
            + (4 if gate_ok else 0) + (4 if gate_ok and notes['passed_gate'] and 'arm' not in hit else 0)
            + (3 if notes['finished'] else 0) + (2 if notes['stopped_after_finish'] else 0))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--first', choices=('left', 'right'), default='left', help='side of the first block')
    parser.add_argument('--occupied', choices=('left', 'right'), default='left', help='occupied parking bay')
    parser.add_argument('--laps', type=int, default=1)
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()
    for seed in range(args.seed, args.seed + args.laps):
        notes, _ = drive_lap(World(args.first, args.occupied), seed=seed)
        print(f'seed {seed}: {points(notes, args.occupied)} points of 41', json.dumps(notes))


if __name__ == '__main__':
    main()
