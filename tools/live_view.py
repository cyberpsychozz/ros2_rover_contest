#!/usr/bin/env python3
"""Lightweight browser viewer for lane_follower debug camera + top-down LiDAR scan.

Serves a combined MJPEG stream at http://<host>:8080/ so you can watch what the
robot sees from any laptop/phone browser without RViz or X11 forwarding.
http://<host>:8080/runs lists the recordings; each one can be downloaded as one zip file.
"""
import argparse
import http.server
import json
import math
import threading
import time
from pathlib import Path

import cv2 as cv
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

import run_archive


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
    def __init__(self) -> None:
        super().__init__('live_view')
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.cam_frame: np.ndarray | None = None
        self.scan_xy: np.ndarray | None = None
        self.status: dict = {}
        self.latest_jpeg: bytes | None = None

        self.create_subscription(Image, '/lane_follower/debug_image', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/lane/status', self.on_status, 10)

    def on_image(self, msg: Image) -> None:
        try:
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        with self.lock:
            self.cam_frame = img

    def on_scan(self, msg: LaserScan) -> None:
        if msg.ranges and msg.angle_increment > 0:
            xy = scan_msg_to_xy(msg)
            with self.lock:
                self.scan_xy = xy

    def on_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self.lock:
            self.status = data

    def render(self) -> np.ndarray:
        with self.lock:
            cam = None if self.cam_frame is None else self.cam_frame.copy()
            xy = None if self.scan_xy is None else self.scan_xy.copy()
            st = dict(self.status)

        if cam is None:
            cam = np.full((480, 640, 3), (30, 30, 30), dtype=np.uint8)
            cv.putText(cam, 'Waiting for /lane_follower/debug_image...', (40, 240),
                       cv.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
        elif cam.shape[:2] != (480, 640):
            cam = cv.resize(cam, (640, 480))

        is_blocked = st.get('reason') == 'obstacle'
        lidar = draw_lidar_panel(xy, width=480, height=480, is_blocked=is_blocked)
        combined = np.hstack((cam, lidar))

        # Status bar along the bottom of the camera side
        bar = f"v={st.get('v', '-')}  w={st.get('w', '-')}  err={st.get('error', '-')}  rows={st.get('rows', '-')}  reason={st.get('reason', '') or 'ok'}"
        cv.rectangle(combined, (0, 452), (640, 480), (20, 20, 20), -1)
        cv.putText(combined, bar, (8, 472), cv.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)
        return combined


def make_handler(node: LiveViewNode, runs_dir: Path):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, _fmt, *_args):
            return

        def do_GET(self):
            if self.path == '/runs' or self.path.startswith('/runs/'):
                run_archive.handle(self, runs_dir)
                return

            if self.path == '/' or self.path.startswith('/index'):
                html = (
                    '<!doctype html><html><head><meta charset="utf-8">'
                    '<title>Rover Live View</title>'
                    '<style>body{margin:0;background:#111;display:flex;justify-content:center;align-items:center;height:100vh}'
                    'img{max-width:100%;max-height:100%;border:1px solid #333}'
                    'a{position:fixed;top:8px;right:12px;color:#6cf;font:16px sans-serif}'
                    '</style></head><body><img src="/stream.mjpg"><a href="/runs">Runs</a></body></html>'
                ).encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(html)))
                self.end_headers()
                self.wfile.write(html)
                return

            if self.path.startswith('/stream'):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                try:
                    while True:
                        frame = node.render()
                        ok, jpg = cv.imencode('.jpg', frame, [int(cv.IMWRITE_JPEG_QUALITY), 80])
                        if not ok:
                            time.sleep(0.05)
                            continue
                        data = jpg.tobytes()
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    return

            if self.path.startswith('/snapshot'):
                frame = node.render()
                ok, jpg = cv.imencode('.jpg', frame, [int(cv.IMWRITE_JPEG_QUALITY), 85])
                if not ok:
                    self.send_error(500)
                    return
                data = jpg.tobytes()
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return

            self.send_error(404)

    return Handler


def main():
    parser = argparse.ArgumentParser(description='Live web viewer for rover camera + LiDAR')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--runs', default='~/runs', help='Folder of record_run.py, offered at /runs')
    parser.add_argument('--save', default='', help='Save a single combined frame to path and exit')
    args = parser.parse_args()

    rclpy.init()
    node = LiveViewNode()
    if args.save:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 4.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            with node.lock:
                if node.cam_frame is not None and node.scan_xy is not None:
                    break
        cv.imwrite(args.save, node.render())
        print(f'Saved {args.save}')
        node.destroy_node()
        rclpy.shutdown()
        return

    server = http.server.ThreadingHTTPServer((args.host, args.port), make_handler(node, Path(args.runs).expanduser()))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    print(f'Live view running at http://{args.host}:{args.port}/  (Ctrl+C to stop)', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
