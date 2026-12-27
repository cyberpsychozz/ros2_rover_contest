#!/usr/bin/env python3
"""Runs on the robot: listens to ROS topics and sends them to the relay.

It has no publishers for robot topics, no service clients and no service calls: it cannot
influence driving. If it crashes or the network is gone, nothing else on the robot notices.
"""
import argparse
import json
import math
import os
import time
from pathlib import Path

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

from sender import RunState, Sender, load_sender_config, load_track, phone_program_runs, read_meta, start_pose

HERE = Path(__file__).resolve().parent
NICE = 15               # low priority: driving always gets the processor first
SCAN_PERIOD_S = 0.2
RECORDING_FRESH_S = 10  # the recorder writes every second; older files are a previous run
LEVELS = {30: 'WARN', 40: 'ERROR', 50: 'FATAL'}

# Keep only the newest message and never ask the publisher to repeat a lost one.
NEWEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
LOGS = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)


def scan_points(msg: LaserScan) -> list:
    """Same mounting (lidar 0.13 m back, turned round) and same limits as tools/record_run.py."""
    points = []
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
            angle = msg.angle_min + i * msg.angle_increment
            x, y = -0.130 - r * math.cos(angle), -r * math.sin(angle)
            if abs(x) < 1.5 and abs(y) < 1.2:
                points.append([round(x, 3), round(y, 3)])
    return points[::len(points) // 700 + 1]  # never more than 700 points


class HudNode(Node):
    def __init__(self, state: RunState, runs_dir: Path, kinds: list[str]) -> None:
        super().__init__('hud_sender', enable_rosout=False, start_parameter_services=False)
        self.state = state
        self.runs_dir = runs_dir
        self.last_scan = 0.0
        self.create_subscription(String, '/lane/status', lambda m: self.on_json('lane', m), NEWEST_ONLY)
        self.create_subscription(String, '/mavlink/status', lambda m: self.on_json('mavlink', m), NEWEST_ONLY)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, NEWEST_ONLY)
        self.create_subscription(Odometry, '/odom', self.on_odom, NEWEST_ONLY)
        self.create_subscription(LaserScan, '/scan', self.on_scan, NEWEST_ONLY)
        self.create_subscription(Log, '/rosout', self.on_log, LOGS)
        # raw=True hands over the undecoded bytes. Only the few pictures we send get decoded,
        # later and in the sender thread.
        for kind, topic in (('raw', '/camera/image_raw'), ('debug', '/lane_follower/debug_image')):
            if kind in kinds:
                self.create_subscription(Image, topic, lambda data, k=kind: state.on_frame(k, data),
                                         NEWEST_ONLY, raw=True)
        self.create_timer(5.0, self.find_run)
        self.find_run()

    def on_json(self, name: str, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.state.on_topic(name, data)

    def on_cmd(self, msg: TwistStamped) -> None:
        self.state.on_topic('cmd', {'v': round(msg.twist.linear.x, 4), 'w': round(msg.twist.angular.z, 4)})

    def on_odom(self, msg: Odometry) -> None:
        p, q, twist = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.state.on_topic('odom', {'x': round(p.x, 4), 'y': round(p.y, 4), 'yaw_deg': round(math.degrees(yaw), 2),
                                     'v': round(twist.linear.x, 4), 'w': round(twist.angular.z, 4)})

    def on_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        if now - self.last_scan >= SCAN_PERIOD_S:
            self.last_scan = now
            self.state.on_scan(scan_points(msg))

    def on_log(self, msg: Log) -> None:
        level = msg.level if isinstance(msg.level, int) else msg.level[0]
        if level >= 30:
            self.state.on_log(LEVELS.get(level, str(level)), msg.name, msg.msg)

    def find_run(self) -> None:
        """Name and commit of the recording being written right now; empty when nothing records."""
        meta = {}
        try:
            newest = max(self.runs_dir.glob('run_*/telemetry.jsonl'), key=lambda p: p.stat().st_mtime, default=None)
            if newest and time.time() - newest.stat().st_mtime < RECORDING_FRESH_S:
                meta = read_meta(newest.parent)
        except OSError:
            pass
        self.state.meta = meta


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=HERE / 'config.robot.json')
    parser.add_argument('--track', type=Path, required=True, help='path to rover_contest/config/track.yaml')
    parser.add_argument('--relay', help='relay address, overrides the config')
    parser.add_argument('--start', help='start pose on the track map as x,y,degrees (default: spawn in track.yaml)')
    parser.add_argument('--runs-dir', type=Path, default=Path.home() / 'runs')
    parser.add_argument('--frames', choices=('both', 'raw', 'debug', 'none'), default='both',
                        help='which pictures to send; at most 5 per second in total')
    parser.add_argument('--allow-plain-ws', action='store_true', help='allow ws:// to another computer (local mode)')
    args = parser.parse_args()
    if phone_program_runs():
        print('[hud] not needed: the phone program (remote.py) already sends everything', flush=True)
        return
    os.nice(NICE)
    url, token = load_sender_config(args.config, args.relay, args.allow_plain_ws)
    track = load_track(args.track)
    state = RunState(track, start_pose(track, args.start))
    kinds = {'both': ['raw', 'debug'], 'none': []}.get(args.frames, [args.frames])
    bridge = CvBridge()

    def decode(data: bytes):
        return bridge.imgmsg_to_cv2(deserialize_message(data, Image), 'bgr8')

    rclpy.init()
    node = HudNode(state, args.runs_dir, kinds)
    sender = Sender(url, token, state, 'robot', decode)
    sender.start()
    # The phone program can also start later.
    node.create_timer(1.0, lambda: rclpy.shutdown() if phone_program_runs() else None)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        sender.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
