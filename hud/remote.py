#!/usr/bin/env python3
"""Runs on the robot from power-on: connects it to ros.gehrman.me.

Sends telemetry and video, and carries out what the owner's phone asks for (control.py has the rules).
It uses only what the terminal uses too: tools/start_robot.sh and the services of mavlink_bridge.
The race code never waits for this program. If it crashes during a run, the run goes on.
"""
import argparse
import json
import os
import subprocess
import tempfile
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from control import Control, OwnerCode
from robot_node import NEWEST_ONLY, HudNode
from sender import RunState, Sender, hold_phone_lock, load_sender_config, load_track, start_pose
from video import Video, find_encoder
from wsclient import TEXT, WsClient, WsError

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
FRESH_S = 1.5
DRIVER = r'ros2 launch .*(checkpoints|lane)\.launch\.py|lib/rover_contest/lane_follower'
CAMERAS = {'raw': '/camera/image_raw', 'debug': '/lane_follower/debug_image'}
PIXELS = {'yuv422_yuy2': ('yuyv422', 2), 'yuyv': ('yuyv422', 2), 'uyvy': ('uyvy422', 2), 'yuv422': ('uyvy422', 2),
          'bgr8': ('bgr24', 3), 'rgb8': ('rgb24', 3), 'mono8': ('gray', 1)}


def read_settings(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding='utf-8'))['hud']['ros__parameters']


def unpack(data: bytes) -> tuple:
    msg = deserialize_message(data, Image)
    pix_fmt, size = PIXELS[msg.encoding]
    if msg.step != msg.width * size:
        raise ValueError(f'unexpected picture layout: {msg.encoding}, {msg.step} bytes a row')
    # How old it was on arrival, from the camera's own time stamp. Only plausible values count.
    age = time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
    return msg.width, msg.height, pix_fmt, memoryview(msg.data), age if 0 < age < 5 else 0.0


class RemoteNode(HudNode):
    """The robot as control.py sees it."""

    def __init__(self, state: RunState, runs_dir: Path, start_command: list, launcher: ThreadPoolExecutor) -> None:
        super().__init__(state, runs_dir, [])
        self.start_command, self.launcher = start_command, launcher
        self.wanted: frozenset = frozenset()
        self.camera_subs: dict = {}
        self.video = None
        self.poses: deque = deque()     # (time, x, y, yaw) of the last second or so
        self.sound = {}
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.sound_pub = self.create_publisher(String, '/hud/sound', 10)
        self.create_subscription(String, '/hud/sound_status', self.on_sound, NEWEST_ONLY)
        self.enable_client = self.create_client(SetBool, '/robocar/enable_control')
        self.guided_client = self.create_client(Trigger, '/robocar/set_guided')
        self.mode_client = self.create_client(GetParameters, '/lane_follower/get_parameters')
        self.create_timer(0.2, self.update_cameras)

    # ---- pictures: subscribe only to what somebody watches ----
    def update_cameras(self) -> None:
        for kind, topic in CAMERAS.items():
            watched = kind in self.wanted or f'{kind}_jpeg' in self.wanted
            if watched and kind not in self.camera_subs:
                self.camera_subs[kind] = self.create_subscription(
                    Image, topic, lambda data, k=kind: self.on_picture(k, data), NEWEST_ONLY, raw=True)
            elif not watched and kind in self.camera_subs:
                self.destroy_subscription(self.camera_subs.pop(kind))

    def on_picture(self, kind: str, data: bytes) -> None:
        if f'{kind}_jpeg' in self.wanted:
            self.state.on_frame(kind, data)
        if kind in self.wanted and self.video:
            try:
                self.video.on_frame(kind, data, time.monotonic())
            except (KeyError, ValueError, OSError) as error:
                self.get_logger().warning(f'video: {error!r}', throttle_duration_sec=10.0)

    def watch(self, streams) -> None:
        self.wanted = frozenset(s for s in streams if isinstance(s, str))
        if self.video:
            self.video.watch(self.wanted & CAMERAS.keys())

    # ---- what the robot reports ----
    def on_odom(self, msg) -> None:
        super().on_odom(msg)
        now, pose = time.monotonic(), self.state.topics['odom'][1]
        self.poses.append((now, pose['x'], pose['y'], pose['yaw_deg']))
        while now - self.poses[0][0] > 1.0:
            self.poses.popleft()

    def on_sound(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.state.sounds = [str(name)[:40] for name in data.pop('names')][:60]
            self.sound = data
        except (ValueError, KeyError, TypeError, AttributeError):
            pass

    def latest(self, name: str, max_age: float = FRESH_S) -> dict | None:
        entry = self.state.topics.get(name)
        return entry[1] if entry and time.monotonic() - entry[0] < max_age else None

    def enabled(self) -> bool | None:
        status = self.latest('mavlink', 3.0)
        return None if status is None else bool(status.get('enabled'))

    def problems(self) -> list:
        return (self.latest('mavlink', 3.0) or {}).get('problems') or []

    def pixhawk_mode(self) -> int | None:
        return (self.latest('mavlink', 3.0) or {}).get('mode')

    def missing(self) -> list:
        lane, scan = self.latest('lane'), self.state.scan
        camera = ((lane or {}).get('ages_s') or {}).get('camera')
        good = {
            'lidar': scan is not None and time.monotonic() - scan[0] < FRESH_S,
            'camera': lane is None or (camera is not None and camera < FRESH_S),  # without the race code nobody knows
            'pixhawk': bool((self.latest('mavlink', 3.0) or {}).get('hb_ok')),
            'odom': self.latest('odom') is not None,
            'driver': lane is not None,
        }
        return [name for name, ok in good.items() if not ok]

    def turn_rate(self) -> float | None:
        odom = self.latest('odom', 0.3)
        return None if odom is None else odom['w']

    def steady(self) -> bool:
        poses = list(self.poses)
        if len(poses) < 5 or poses[-1][0] - poses[0][0] < 0.8:
            return False
        spread = [max(p[i] for p in poses) - min(p[i] for p in poses) for i in (1, 2, 3)]
        return spread[0] < 0.02 and spread[1] < 0.02 and spread[2] < 1.0

    def other_drivers(self) -> int:
        return self.count_publishers('/cmd_vel') - 1

    # ---- what the robot is told ----
    def zero(self) -> None:
        self.state.zero()

    def request_guided(self) -> None:
        if self.guided_client.service_is_ready():
            self.guided_client.call_async(Trigger.Request())

    def send_enable(self, on: bool):
        """Sends at once. Returns a function that waits for the answer: (switched, text)."""
        if not self.enable_client.service_is_ready():
            return lambda _timeout: (False, 'the motor bridge is not running')
        future, done = self.enable_client.call_async(SetBool.Request(data=on)), threading.Event()
        future.add_done_callback(lambda _f: done.set())

        def answer(timeout: float) -> tuple:
            if not done.wait(timeout) or future.result() is None:
                return False, 'the motor bridge does not answer'
            return future.result().success, future.result().message
        return answer

    def running_mode(self) -> str | None:
        if not self.mode_client.wait_for_service(2.0):
            return None
        future, done = self.mode_client.call_async(
            GetParameters.Request(names=['checkpoints', 'wait_for_green'])), threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(3.0) or not future.result() or len(future.result().values) != 2:
            return None
        return 'race' if all(v.bool_value for v in future.result().values) else 'practice'

    def stop_driver(self) -> None:
        for name, wait_s in (('INT', 3.0), ('TERM', 1.5), ('KILL', 0.5)):
            if subprocess.run(['pkill', f'-{name}', '-f', DRIVER]).returncode:
                return
            end = time.monotonic() + wait_s
            while time.monotonic() < end:
                if subprocess.run(['pgrep', '-f', DRIVER], stdout=subprocess.DEVNULL).returncode:
                    return
                time.sleep(0.1)

    def start_script(self, mode: str, restart_base: bool) -> tuple:
        command = [*self.start_command, f'--{mode}', 'hud_enabled:=false', *(['--restart-base'] if restart_base else [])]
        # A file and not a pipe: programs started by the script would keep a pipe open.
        with tempfile.TemporaryFile('w+') as output:
            try:
                code = self.launcher.submit(subprocess.run, command, stdout=output, stderr=subprocess.STDOUT,
                                            stdin=subprocess.DEVNULL, timeout=120).result().returncode
            except (OSError, subprocess.TimeoutExpired) as error:
                return False, f'{type(error).__name__}: start_robot.sh'
            output.seek(0)
            text = output.read()
        print(text, flush=True)
        told = [line for line in text.splitlines() if line.startswith(('MISSING', 'ERROR'))]
        return code == 0, ' / '.join(told)[:300] or 'start_robot.sh failed, see the log'

    def publish_drive(self, output) -> None:
        if output is not None:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x, msg.twist.angular.z = float(output[0]), float(output[1])
            self.cmd_pub.publish(msg)

    def tell_sound(self, data: dict) -> None:
        self.sound_pub.publish(String(data=json.dumps(data)))


class CommandLink(threading.Thread):
    """Receives commands from the relay on a connection of its own, so video can never delay them."""

    def __init__(self, url: str, token: str, node: RemoteNode, control: Control, code: OwnerCode, max_late: float) -> None:
        super().__init__(daemon=True)
        self.url, self.token, self.node, self.control, self.code = url, token, node, control, code
        self.max_late = max_late

    def run(self) -> None:
        while True:
            ws = None
            try:
                ws = WsClient(self.url, self.token)
                self._listen(ws)
            except (OSError, WsError, ValueError) as error:
                print(f'[remote] no command connection: {error}', flush=True)
            finally:
                self.node.watch(())     # nobody can see the video now, so stop encoding it
                if ws:
                    ws.close()
            time.sleep(1.0)

    def _listen(self, ws: WsClient) -> None:
        fastest, beat = None, 0.0
        ws.send(TEXT, json.dumps(self.code.message()).encode())
        while True:
            if self.code.expired():
                self.code.renew()
                ws.send(TEXT, json.dumps(self.code.message()).encode())
            if time.monotonic() - beat > 1.0:
                beat = time.monotonic()
                ws.send(TEXT, b'{"type": "beat"}')
            text = ws.poll_text(0.25)
            if text is None:
                continue
            data = json.loads(text)
            # Robot and relay clocks differ; the fastest message so far counts as "not late".
            offset = time.monotonic() - float(data['clock'])
            fastest = offset if fastest is None else min(fastest, offset)
            name = data.get('cmd')
            if name == 'drive' and offset - fastest > self.max_late:
                continue
            if name == 'watch':
                self.node.watch(data.get('streams') or ())
            elif name == 'code_used':
                self.code.renew()
                ws.send(TEXT, json.dumps(self.code.message()).encode())
            elif name in ('sound', 'audio', 'engine'):
                self.node.tell_sound(data)
            else:
                self.control.command(data)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=Path.home() / 'hud/config.robot.json')
    parser.add_argument('--settings', type=Path, default=REPO / 'src/rover_contest/config/settings.yaml')
    parser.add_argument('--track', type=Path, default=REPO / 'src/rover_contest/config/track.yaml')
    parser.add_argument('--runs-dir', type=Path, default=Path.home() / 'runs')
    parser.add_argument('--code-file', type=Path, default=Path.home() / 'hud/owner_code.txt')
    parser.add_argument('--relay', help='relay address, overrides the config')
    parser.add_argument('--allow-plain-ws', action='store_true', help='allow ws:// to another computer (tests)')
    parser.add_argument('--start-command', nargs='+', help='for tests; default: start_robot.sh in a systemd scope')
    args = parser.parse_args()
    lock = hold_phone_lock()      # noqa: F841  held until the program ends
    # Driving goes first: this program lowers its own priority. Programs inherit it from the thread that starts them,
    # so the race code is started by a thread from before that and keeps the normal priority.
    launcher = ThreadPoolExecutor(1)
    launcher.submit(int).result()
    os.nice(5)
    url, token = load_sender_config(args.config, args.relay, args.allow_plain_ws)
    base_url = url.removesuffix('/robot')
    settings = read_settings(args.settings)
    # A scope of its own: otherwise systemd would stop the race code together with this program.
    start = args.start_command or ['systemd-run', '--user', '--scope', '--quiet', '--collect',
                                   str(REPO / 'tools/start_robot.sh')]
    track = load_track(args.track)
    state = RunState(track, start_pose(track, None))
    rclpy.init()
    node = RemoteNode(state, args.runs_dir, start, launcher)
    control = Control(node, settings)
    codec = find_encoder(settings['hud_video_encoder'])
    print(f'[remote] video encoder: {codec or "none, sending JPEG"}', flush=True)
    if codec:
        node.video = Video(base_url + '/video', token, settings['hud_video_levels'], codec, unpack)
        node.video.start()
    state.extras = lambda: {'control': control.snapshot(), 'sound': node.sound,
                            'video': node.video.status() if node.video else None}

    def decode(data: bytes):
        from cv_bridge import CvBridge
        return CvBridge().imgmsg_to_cv2(deserialize_message(data, Image), 'bgr8')

    sender = Sender(url, token, state, 'robot', decode)
    code = OwnerCode(token, args.code_file, settings['hud_code_valid_s'])
    node.create_timer(0.05, lambda: node.publish_drive(control.output()))
    node.create_timer(0.2, control.tick)
    for thread in (control, sender, CommandLink(base_url + '/commands', token, node, control, code,
                                                settings['hud_drive_timeout_s'])):
        thread.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A run goes on without us. Manual driving stops by itself: the bridge misses our commands.
        sender.stop()
        if node.video:
            node.video.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
