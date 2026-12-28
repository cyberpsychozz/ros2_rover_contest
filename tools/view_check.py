#!/usr/bin/env python3
"""Compare the live view and the driving code before and after a change. It changes nothing.

On the robot, with start_robot.sh --practice running and the motors off, all browser tabs closed:

    source tools/robot-env.bash && python3 tools/view_check.py

First nobody watches, then this program watches http://localhost:8080 like a browser would. It prints
  view     new pictures per second, the longest time without a new one, and their age
           (the page before this tool existed does not report the age)
  driving  how old the camera picture is that lane_follower works with, and how often it sends /cmd_vel
Compare the two "driving" lines: watching must not make them worse. This program reads only the small topics
/lane/status and /cmd_vel, never pictures from ROS. Without ROS (on a laptop) it checks only the view: --url.
"""
import argparse
import http.client
import json
import threading
import time
from urllib.parse import urlsplit


def summary(values, digits=2, unit='s'):
    if not values:
        return 'no data'
    v = sorted(values)
    return (f'median {v[len(v) // 2]:.{digits}f}, 95% below {v[int(0.95 * (len(v) - 1))]:.{digits}f}, '
            f'worst {v[-1]:.{digits}f} {unit}')


def stream_parts(reply):
    """The pictures of the old endless /stream.mjpg."""
    while True:
        size = None
        while True:
            line = reply.readline()
            if not line:
                return
            if line.lower().startswith(b'content-length:'):
                size = int(line.split(b':')[1])
            elif line in (b'\r\n', b'\n') and size is not None:
                break
        yield reply.read(size)


def camera_part(jpeg):
    """The old page repeats a picture with a new lidar drawing beside it: compare only the camera part."""
    import cv2
    import numpy
    return cv2.imdecode(numpy.frombuffer(jpeg, numpy.uint8), cv2.IMREAD_COLOR)[:430, :600].tobytes()


def watch(url, seconds, view='camera'):
    """Be a browser for some seconds. Returns (times of new pictures, their ages, bytes, name of the page)."""
    parts = urlsplit(url)
    connection = http.client.HTTPConnection(parts.hostname, parts.port or 80, timeout=10)
    times, ages, size, number = [], [], 0, 0
    started = time.monotonic()
    connection.request('GET', f'/frame?view={view}&after=0')
    reply = connection.getresponse()
    if reply.status == 404:
        connection.close()
        connection.request('GET', '/stream.mjpg')
        previous = None
        for jpeg in stream_parts(connection.getresponse()):
            now, size = time.monotonic(), size + len(jpeg)
            part = camera_part(jpeg)
            if part != previous:
                times.append(now)
                previous = part
            if now - started > seconds:
                break
        connection.close()
        return times, ages, size, 'old page, /stream.mjpg'
    asked = started
    while True:
        body = reply.read()
        now = time.monotonic()
        if reply.status == 200:
            number = int(reply.headers['X-Number'])
            times.append(now)
            size += len(body)
            ages.append(int(reply.headers['X-Age-Ms']) / 1000
                        + max(0.0, now - asked - int(reply.headers['X-Held-Ms']) / 1000))
        elif reply.status != 204:
            raise SystemExit(f'{url} answers {reply.status}')
        if now - started > seconds:
            break
        asked = time.monotonic()
        connection.request('GET', f'/frame?view={view}&after={number}')
        reply = connection.getresponse()
    connection.close()
    return times, ages, size, f'new page, view "{view}"'


def report_view(result, seconds):
    times, ages, size, name = result
    print(f'view    ({name})')
    if len(times) < 2:
        print('        NO PICTURES. Is the camera running?')
        return
    gaps = [b - a for a, b in zip(times, times[1:])]
    print(f'        {(len(times) - 1) / (times[-1] - times[0]):.1f} new pictures per second, '
          f'{size / seconds / 125000:.1f} Mbit/s')
    print(f'        time between new pictures: {summary(gaps)}')
    print(f'        age on arrival: {summary(ages) if ages else "this page does not report it"}')


class Driving:
    """Collects camera age and /cmd_vel times from ROS in the background."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import TwistStamped
        from std_msgs.msg import String
        self.rclpy, self.camera, self.commands = rclpy, [], []
        self.done = threading.Event()
        rclpy.init()
        self.node = rclpy.create_node('view_check')
        self.node.create_subscription(String, '/lane/status', self.on_status, 10)
        self.node.create_subscription(TwistStamped, '/cmd_vel', lambda _: self.commands.append(time.monotonic()), 50)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        while not self.done.is_set():
            self.rclpy.spin_once(self.node, timeout_sec=0.2)

    def on_status(self, msg):
        age = (json.loads(msg.data).get('ages_s') or {}).get('camera')
        if age is not None:
            self.camera.append(age)

    def clear(self):
        self.camera, self.commands = [], []

    def report(self, name):
        camera, commands = self.camera, self.commands
        print(f'driving ({name})')
        if not camera or len(commands) < 2:
            print('        NO DATA. Is start_robot.sh --practice running, and robot-env.bash sourced?')
            return
        gaps = [b - a for a, b in zip(commands, commands[1:])]
        print(f'        camera age in lane_follower: {summary(camera, 3)}, average {sum(camera) / len(camera):.3f} s')
        print(f'        /cmd_vel: {(len(commands) - 1) / (commands[-1] - commands[0]):.1f} per second, '
              f'longest pause {max(gaps):.3f} s')

    def close(self):
        self.done.set()
        self.thread.join(timeout=2)
        self.rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--url', default='http://localhost:8080')
    parser.add_argument('--view', choices=('camera', 'lines'), default='camera')
    parser.add_argument('--seconds', type=float, default=30.0, help='length of each of the two parts')
    args = parser.parse_args()
    try:
        driving = Driving()
    except ImportError:
        driving = None
        print('No ROS here: checking only the view')
    if driving:
        print(f'Nobody watches, {args.seconds:.0f} s ...', flush=True)
        time.sleep(4)       # discovery, and live_view notices that the last browser is gone
        driving.clear()
        time.sleep(args.seconds)
        driving.report('nobody watches')
        driving.clear()
    print(f'Watching {args.url}, {args.seconds:.0f} s ...', flush=True)
    try:
        report_view(watch(args.url, args.seconds, args.view), args.seconds)
    except (OSError, http.client.HTTPException) as error:
        print(f'view    cannot read {args.url}: {error}')
    if driving:
        driving.report('somebody watches')
        driving.close()


if __name__ == '__main__':
    main()
