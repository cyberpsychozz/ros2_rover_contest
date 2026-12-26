#!/usr/bin/env python3
"""Lightweight browser viewer for lane_follower debug camera + top-down LiDAR scan.

Open http://<host>:8080/ to watch what the robot sees from any laptop/phone browser without RViz or
X11 forwarding. "Camera" is the newest camera picture. "Detected lines" is /lane_follower/debug_image,
which comes at most 5 times a second and often gets lost on the way (it is large and sent only once).
It only listens. While no browser is watching it receives nothing, so it costs the driving nothing.
The web side is live_page.py.
http://<host>:8080/runs lists the recordings; each one can be downloaded as one zip file.
"""
import argparse
import json
import math
import time
from pathlib import Path

import cv2 as cv
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

from live_page import VIEWS, Pictures, read_config, serve

REPO_DIR = Path(__file__).resolve().parent.parent
SETTINGS = REPO_DIR / 'src/rover_contest/config/settings.yaml'
TOPICS = {'camera': '/camera/image_raw', 'lines': '/lane_follower/debug_image'}
CLOCK_ODD_S = 30.0      # a picture that just arrived cannot be older: its time stamp is unusable
# Keep only the newest message and never ask the sender to repeat a lost one.
NEWEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)


def draw_lidar_panel(
    scan_xy: np.ndarray | None,
    width: int = 480,
    height: int = 480,
    max_range_m: float = 2.0,
    is_blocked: bool = False,
) -> np.ndarray:
    canvas = np.full((height, width, 3), (24, 28, 34), dtype=np.uint8)
    cx, cy = width // 2, int(height * 0.62)
    scale = (min(width, height) * 0.45) / max_range_m

    # Range rings (0.5 m step)
    for r_m in (0.5, 1.0, 1.5, 2.0):
        r_px = int(round(r_m * scale))
        cv.circle(canvas, (cx, cy), r_px, (55, 62, 72), 1)
        cv.putText(canvas, f'{r_m:.1f}m', (cx + 4, cy - r_px + 14), cv.FONT_HERSHEY_SIMPLEX, 0.4, (130, 140, 155), 1)

    # Crosshair axes (+x forward is UP, +y left is LEFT)
    cv.line(canvas, (cx, 10), (cx, height - 10), (50, 56, 66), 1)
    cv.line(canvas, (10, cy), (width - 10, cy), (50, 56, 66), 1)

    # Forward stop zone matching lane_follower.is_stop_blocked() (stop_dist_m=0.24, half_width=0.125)
    stop_x = 0.24
    p1 = (int(cx - 0.125 * scale), int(cy - stop_x * scale))
    p2 = (int(cx + 0.125 * scale), int(cy - 0.05 * scale))
    cv.rectangle(canvas, p1, p2, (0, 0, 255) if is_blocked else (0, 180, 90), 1)

    # Robot footprint box
    r1 = (int(cx - 0.107 * scale), int(cy - 0.096 * scale))
    r2 = (int(cx + 0.107 * scale), int(cy + 0.215 * scale))
    cv.rectangle(canvas, r1, r2, (200, 210, 220), 2)
    cv.arrowedLine(canvas, (cx, cy), (cx, cy - 28), (0, 220, 255), 2, tipLength=0.35)

    # Scan points
    if scan_xy is not None and len(scan_xy) > 0:
        for x_m, y_m in scan_xy:
            if abs(x_m) > max_range_m * 1.2 or abs(y_m) > max_range_m * 1.2:
                continue
            px = int(round(cx - y_m * scale))
            py = int(round(cy - x_m * scale))
            if 0 <= px < width and 0 <= py < height:
                close = 0.05 < x_m < stop_x and abs(y_m) <= 0.125
                cv.circle(canvas, (px, py), 3 if close else 2, (0, 60, 255) if close else (80, 255, 160), -1)

    cv.putText(canvas, 'LiDAR (up = forward)', (10, 22), cv.FONT_HERSHEY_SIMPLEX, 0.55, (220, 225, 235), 1)
    return canvas


def scan_msg_to_xy(msg: LaserScan) -> np.ndarray:
    ranges = np.asarray(msg.ranges, dtype=float)
    angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
    valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
    # Match rover_contest.perception.scan_points convention
    return np.column_stack((
        -0.130 - ranges[valid] * np.cos(angles[valid]),
        -ranges[valid] * np.sin(angles[valid]),
    ))


class LiveViewNode(Node):
    def __init__(self, config) -> None:
        super().__init__('live_view')
        self.bridge = CvBridge()
        self.scan: LaserScan | None = None
        self.status: dict = {}
        self.pictures = Pictures(self.render, config)
        self.listening: dict[str, list] = {}        # view -> subscriptions, only while somebody watches
        self.create_timer(0.2, self.follow_viewers)

    def follow_viewers(self) -> None:
        """Subscribe when a browser opens a view and unsubscribe when it is gone."""
        for view in VIEWS:
            watched = self.pictures.watched(view)
            if watched and view not in self.listening:
                # raw=True hands over undecoded bytes. Only pictures that are really shown get decoded.
                self.listening[view] = [
                    self.create_subscription(Image, TOPICS[view], lambda data, v=view: self.on_image(v, data),
                                             NEWEST_ONLY, raw=True),
                    self.create_subscription(LaserScan, '/scan', self.on_scan, NEWEST_ONLY),
                    self.create_subscription(String, '/lane/status', self.on_status, NEWEST_ONLY)]
            elif not watched and view in self.listening:
                for subscription in self.listening.pop(view):
                    self.destroy_subscription(subscription)
                self.pictures.forget(view)
        if not self.listening:
            self.scan, self.status = None, {}

    def on_image(self, view: str, data: bytes) -> None:
        self.pictures.put(view, (data, time.time()))

    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg

    def on_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.status = data

    def render(self, _view: str, received: tuple[bytes, float]) -> tuple[np.ndarray, float]:
        """Runs in a web server thread, so it never holds up receiving."""
        data, arrived = received
        msg = deserialize_message(data, Image)
        cam = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        taken = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not 0 <= arrived - taken < CLOCK_ODD_S:
            taken = arrived
        if cam.shape[:2] != (480, 640):
            cam = cv.resize(cam, (640, 480))
        scan, st = self.scan, self.status
        xy = scan_msg_to_xy(scan) if scan and scan.ranges and scan.angle_increment > 0 else None
        combined = np.hstack((cam, draw_lidar_panel(xy, is_blocked=st.get('reason') == 'obstacle')))

        # Status bar along the bottom of the camera side
        bar = f"v={st.get('v', '-')}  w={st.get('w', '-')}  err={st.get('error', '-')}  rows={st.get('rows', '-')}  reason={st.get('reason', '') or 'ok'}"
        cv.rectangle(combined, (0, 452), (640, 480), (20, 20, 20), -1)
        cv.putText(combined, bar, (8, 472), cv.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)
        return combined, taken


def save_picture(node: LiveViewNode, path: str) -> None:
    end = time.monotonic() + 4.0
    while time.monotonic() < end:
        shot = node.pictures.get('camera', wait_s=0.0)
        if shot and node.scan is not None:
            Path(path).write_bytes(shot.jpeg)
            print(f'Saved {path}')
            return
        rclpy.spin_once(node, timeout_sec=0.05)
    raise SystemExit('No picture or no lidar scan within 4 s')


def main():
    parser = argparse.ArgumentParser(description='Live web viewer for rover camera + LiDAR')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--runs', default='~/runs', help='Folder of record_run.py, offered at /runs')
    parser.add_argument('--save', default='', help='Save a single combined picture (JPEG) to path and exit')
    parser.add_argument('--settings', type=Path, default=SETTINGS, help='Block live_view of this file is used')
    args, others = parser.parse_known_args()
    given = [arg for arg in others if ':=' in arg]      # name:=value, as for start_robot.sh

    rclpy.init(args=[arg for arg in others if arg not in given])
    node = LiveViewNode(read_config(args.settings, given))
    server = None
    try:
        if args.save:
            save_picture(node, args.save)
            return
        server = serve(node.pictures, Path(args.runs).expanduser(), args.host, args.port)
        print(f'Live view running at http://{args.host}:{args.port}/  (Ctrl+C to stop)', flush=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if server:
            server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
