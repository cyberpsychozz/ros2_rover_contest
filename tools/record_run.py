#!/usr/bin/env python3
"""Lightweight ROS 2 run recorder for real-robot lane/checkpoint debugging.

Saves into <out_dir>:
  - telemetry.jsonl: /lane/status, /mavlink/status, /cmd_vel (<=10 Hz), /odom (<=5 Hz), frame indices
  - scans.jsonl: nearby base_link LiDAR points (|x| < 1.5, |y| < 1.2) from /scan (<=5 Hz)
  - debug/*.jpg: annotated /lane_follower/debug_image frames (<=5 Hz)
  - raw/*.jpg: raw /camera/image_raw frames (<=3 Hz)
"""
import argparse
import json
import math
import signal
import time
from pathlib import Path

import cv2 as cv
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String


class RunRecorder(Node):
    def __init__(self, out_dir: Path) -> None:
        super().__init__('run_recorder')
        self.out_dir = out_dir
        self.debug_dir = out_dir / 'debug'
        self.raw_dir = out_dir / 'raw'
        self.debug_dir.mkdir(parents=True, exist_ok=True)
        self.raw_dir.mkdir(parents=True, exist_ok=True)

        self.t0 = time.monotonic()
        self.tel_f = open(out_dir / 'telemetry.jsonl', 'a', encoding='utf-8')
        self.scan_f = open(out_dir / 'scans.jsonl', 'a', encoding='utf-8')
        self.bridge = CvBridge()

        self.last_cmd = 0.0
        self.last_odom = 0.0
        self.last_dbg = 0.0
        self.last_raw = 0.0
        self.last_scan = 0.0
        self.dbg_idx = 0
        self.raw_idx = 0
        self.scan_idx = 0

        self.create_subscription(String, '/lane/status', self.on_lane, 20)
        self.create_subscription(String, '/mavlink/status', self.on_mav, 20)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Image, '/lane_follower/debug_image', self.on_debug, 1)
        self.create_subscription(Image, '/camera/image_raw', self.on_raw, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(1.0, self.flush_all)
        self.get_logger().info(f'Recording to {out_dir}')

    def _rel(self) -> float:
        return round(time.monotonic() - self.t0, 3)

    def _write_tel(self, topic: str, data: dict) -> None:
        self.tel_f.write(json.dumps({'t': self._rel(), 'topic': topic, 'data': data}) + '\n')

    def flush_all(self) -> None:
        self.tel_f.flush()
        self.scan_f.flush()

    def on_lane(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {'raw': msg.data}
        self._write_tel('/lane/status', data)

    def on_mav(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {'raw': msg.data}
        self._write_tel('/mavlink/status', data)

    def on_cmd(self, msg: TwistStamped) -> None:
        now = time.monotonic()
        if now - self.last_cmd < 0.10:
            return
        self.last_cmd = now
        self._write_tel('/cmd_vel', {
            'v': round(float(msg.twist.linear.x), 4),
            'w': round(float(msg.twist.angular.z), 4),
        })

    def on_odom(self, msg: Odometry) -> None:
        now = time.monotonic()
        if now - self.last_odom < 0.20:
            return
        self.last_odom = now
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = msg.twist.twist
        self._write_tel('/odom', {
            'x': round(float(p.x), 4),
            'y': round(float(p.y), 4),
            'yaw_deg': round(math.degrees(yaw), 2),
            'v': round(float(t.linear.x), 4),
            'w': round(float(t.angular.z), 4),
        })

    def on_debug(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self.last_dbg < 0.20:
            return
        self.last_dbg = now
        try:
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        fname = f'{self.dbg_idx:05d}.jpg'
        cv.imwrite(str(self.debug_dir / fname), img, [int(cv.IMWRITE_JPEG_QUALITY), 80])
        self._write_tel('/lane_follower/debug_image', {'file': f'debug/{fname}'})
        self.dbg_idx += 1

    def on_raw(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self.last_raw < 0.333:
            return
        self.last_raw = now
        try:
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        fname = f'{self.raw_idx:05d}.jpg'
        cv.imwrite(str(self.raw_dir / fname), img, [int(cv.IMWRITE_JPEG_QUALITY), 80])
        self._write_tel('/camera/image_raw', {'file': f'raw/{fname}'})
        self.raw_idx += 1

    def on_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        if now - self.last_scan < 0.20:
            return
        if not msg.ranges or msg.angle_increment <= 0:
            return
        self.last_scan = now
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        xs = -0.130 - ranges[valid] * np.cos(angles[valid])
        ys = -ranges[valid] * np.sin(angles[valid])
        keep = (np.abs(xs) < 1.5) & (np.abs(ys) < 1.2)
        pts = [[round(float(x), 3), round(float(y), 3)] for x, y in zip(xs[keep], ys[keep])]
        self.scan_f.write(json.dumps({'t': self._rel(), 'idx': self.scan_idx, 'pts': pts}) + '\n')
        self.scan_idx += 1

    def close(self) -> None:
        try:
            self.flush_all()
            self.tel_f.close()
            self.scan_f.close()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description='Record ROS 2 telemetry, scans, and camera frames.')
    parser.add_argument('out_dir', type=str, help='Output directory for recorded run')
    args, ros_args = parser.parse_known_args()
    out_dir = Path(args.out_dir).expanduser().resolve()

    rclpy.init(args=ros_args)
    node = RunRecorder(out_dir)

    def _stop(_signum, _frame) -> None:
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
