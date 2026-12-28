#!/usr/bin/env python3
"""ROS 2 run recorder: one folder per driving attempt.

The recorder runs all the time and watches `enabled` in /mavlink/status:
  control enabled  -> open a new <runs_dir>/run_YYYYMMDD_HHMMSS/
  control disabled -> record 2 more seconds (the rover still rolls), then close it

Each run folder contains:
  - meta.json: git commit, branch, start options, parameters in use, start and end time
  - telemetry.jsonl: /lane/status, /mavlink/status, /cmd_vel (<=10 Hz), /odom (10-20 Hz), frame indices
  - scans.jsonl: nearby base_link LiDAR points (|x| < 1.5, |y| < 1.2) from /scan
  - debug/*.jpg: annotated /lane_follower/debug_image frames
  - raw/*.jpg: raw /camera/image_raw frames
  - logs/*.log: what the programs printed since they were started
  - changes.patch: only if files on the robot differ from the commit
How often, and the disk limits: block run_recorder in config/settings.yaml.
`t` in both jsonl files is seconds since `started_unix` in meta.json.

It only listens and is a separate process, so if it crashes the rover drives on.
Old recordings are never deleted. To get one: http://<robot>:8080/runs (see run_archive.py).
"""
import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import time
from dataclasses import dataclass, fields, replace
from pathlib import Path

import cv2 as cv
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

REPO_DIR = Path(__file__).resolve().parent.parent
PARAM_NODES = ('lane_follower', 'mavlink_bridge')
STATUS_LOST_S = 3.0     # /mavlink/status normally comes every 0.5 s
SETTINGS = REPO_DIR / 'src/rover_contest/config/settings.yaml'
LOG_END_BYTES = 1_000_000       # of each log only the end, so that a talkative program cannot fill the disk


@dataclass(frozen=True)
class RecordConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    record_raw_fps: float = 3.0
    record_debug_fps: float = 5.0
    record_scan_fps: float = 5.0
    record_jpeg_quality: int = 80
    record_tail_s: float = 2.0
    record_warn_free_gb: float = 2.0
    record_min_free_gb: float = 0.3


def read_config(path: Path, given=()) -> RecordConfig:
    """Block run_recorder of the settings file. given: name:=value arguments, they win over the file."""
    content = yaml.safe_load(path.read_text(encoding='utf-8'))
    values = dict(content.get('run_recorder', {}).get('ros__parameters', {}))
    values.update((name, yaml.safe_load(value)) for name, _, value in (arg.partition(':=') for arg in given))
    known = {field.name: field.type for field in fields(RecordConfig)}
    return replace(RecordConfig(), **{name: known[name](value) for name, value in values.items() if name in known})


def git_info(repo: Path) -> dict:
    """Commit, branch and whether tracked files differ from the commit."""
    def git(*args):
        try:
            return subprocess.run(['git', '-C', str(repo), *args], capture_output=True,
                                  text=True, timeout=5, check=True).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return None
    changes = git('status', '--porcelain', '--untracked-files=no')
    return {
        'commit': git('rev-parse', 'HEAD'),
        'branch': git('rev-parse', '--abbrev-ref', 'HEAD'),
        'dirty': None if changes is None else bool(changes),
    }


def git_changes(repo: Path) -> bytes:
    """What differs from the commit, as a patch."""
    try:
        return subprocess.run(['git', '-C', str(repo), 'diff', 'HEAD'], capture_output=True,
                              timeout=5, check=True).stdout
    except (OSError, subprocess.SubprocessError):
        return b''


def new_run_dir(runs_dir: Path) -> Path:
    """Create run_YYYYMMDD_HHMMSS; add _2, _3... if that second is already taken."""
    base = time.strftime('run_%Y%m%d_%H%M%S')
    n = 1
    while True:
        path = runs_dir / (base if n == 1 else f'{base}_{n}')
        try:
            path.mkdir(parents=True)
            return path
        except FileExistsError:
            n += 1


class RunRecorder(Node):
    def __init__(self, runs_dir: Path, options: str = '', base_commit: str = '',
                 record_now: bool = False, config: RecordConfig = RecordConfig(), logs: Path | None = None) -> None:
        super().__init__('run_recorder')
        self.runs_dir = runs_dir
        self.record_now = record_now
        self.config = config
        self.logs = logs
        # Read git once, at start: this is the code that was started together with the recorder.
        self.info = {**git_info(REPO_DIR), 'base_commit': base_commit or None, 'options': options}
        self.changes = git_changes(REPO_DIR) if self.info['dirty'] else b''
        self.bridge = CvBridge()

        self.run_dir: Path | None = None    # None = no run is open
        self.meta: dict = {}
        self.enabled = False
        self.status_mono = 0.0
        self.close_at: float | None = None

        # Answers with the parameters arrive later, so opening a run never waits for them.
        self.param_clients = {
            name: (self.create_client(ListParameters, f'/{name}/list_parameters'),
                   self.create_client(GetParameters, f'/{name}/get_parameters'))
            for name in PARAM_NODES
        }

        self.create_subscription(String, '/lane/status', self.on_lane, 20)
        self.create_subscription(String, '/mavlink/status', self.on_mav, 20)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 20)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Image, '/lane_follower/debug_image', self.on_debug, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_raw, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.2, self.check_state)
        self.create_timer(1.0, self.flush_all)

        free = self.free_gb()
        self.get_logger().info(f'Ready, runs go to {runs_dir}, {free:.1f} GB free')
        if free < config.record_warn_free_gb:
            self.get_logger().warning(f'LOW DISK SPACE: {free:.1f} GB. Copy old runs away and delete them')
        if record_now:
            self.open_run()

    # --- opening and closing a run ---

    def free_gb(self) -> float:
        path = self.runs_dir
        while not path.exists():
            path = path.parent
        return shutil.disk_usage(path).free / 1e9

    def open_run(self) -> None:
        free = self.free_gb()
        if free < self.config.record_min_free_gb:
            self.get_logger().error(f'NOT RECORDING: only {free:.2f} GB free')
            return
        try:
            run_dir = new_run_dir(self.runs_dir)
            self.debug_dir = run_dir / 'debug'
            self.raw_dir = run_dir / 'raw'
            self.debug_dir.mkdir()
            self.raw_dir.mkdir()
            if self.changes:
                (run_dir / 'changes.patch').write_bytes(self.changes)
            self.tel_f = open(run_dir / 'telemetry.jsonl', 'w', encoding='utf-8')
            self.scan_f = open(run_dir / 'scans.jsonl', 'w', encoding='utf-8')
        except OSError as exc:
            self.get_logger().error(f'NOT RECORDING: {exc}')
            return
        self.t0 = time.monotonic()
        self.last_cmd = self.last_odom = self.last_dbg = self.last_raw = self.last_scan = 0.0
        self.dbg_idx = self.raw_idx = self.scan_idx = 0
        self.close_at = None
        self.meta = {
            'run': run_dir.name, **self.info, 'params': {},
            'started_unix': round(time.time(), 3), 'ended_unix': None, 'end_reason': None,
            'disk_free_gb': round(free, 1),
        }
        self.run_dir = run_dir
        self.write_meta()
        self.get_logger().info(f'RECORDING to {run_dir}')
        for name in PARAM_NODES:
            self.request_params(name, run_dir)

    def close_run(self, reason: str) -> None:
        if self.run_dir is None:
            return
        run_dir, self.run_dir, self.close_at = self.run_dir, None, None
        for f in (self.tel_f, self.scan_f):
            try:
                f.flush()
                os.fsync(f.fileno())    # survive pulling the battery right after the run
                f.close()
            except OSError as exc:
                self.get_logger().error(f'Closing {f.name}: {exc}')
        self.meta['ended_unix'] = round(time.time(), 3)
        self.meta['end_reason'] = reason
        self.write_meta(run_dir)
        self.copy_logs(run_dir)
        self.get_logger().info(f'Closed {run_dir} ({reason})')

    def copy_logs(self, run_dir: Path) -> None:
        """The end of what lane_follower, the bridge and the others printed. start_robot.sh makes these files."""
        if self.logs is None:
            return
        try:
            (run_dir / 'logs').mkdir(exist_ok=True)
            for name in ('lane', 'base', 'sllidar', 'record_run', 'live_view', 'hud'):
                path = self.logs / f'{name}.log'
                if path.is_file():
                    with open(path, 'rb') as f:
                        f.seek(max(0, path.stat().st_size - LOG_END_BYTES))
                        (run_dir / 'logs' / path.name).write_bytes(f.read())
        except OSError as exc:
            self.get_logger().error(f'Copying the logs: {exc}')

    def write_meta(self, run_dir: Path | None = None) -> None:
        """Write a temporary file and rename it, so meta.json is never half-written."""
        path = (run_dir or self.run_dir) / 'meta.json'
        tmp = path.with_suffix('.tmp')
        try:
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(self.meta, f, indent=2, ensure_ascii=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
        except OSError as exc:
            self.get_logger().error(f'meta.json: {exc}')

    def request_params(self, name: str, run_dir: Path) -> None:
        """Ask a running node for all its parameters; both answers come as callbacks."""
        list_cli, get_cli = self.param_clients[name]
        if not list_cli.service_is_ready():
            self.get_logger().warning(f'{name} is not answering, its parameters are not in meta.json yet')
            return

        def on_names(future):
            if future.exception() is not None or future.result() is None:
                return      # the node went away; flush_all asks again
            names = sorted(future.result().result.names)
            get_cli.call_async(GetParameters.Request(names=names)).add_done_callback(
                lambda reply: on_values(names, reply))

        def on_values(names, future):
            if self.run_dir != run_dir:     # that run has already been closed
                return
            if future.exception() is not None or future.result() is None:
                return
            values = future.result().values
            self.meta['params'][name] = {
                n: parameter_value_to_python(v) for n, v in zip(names, values)}
            self.write_meta()

        list_cli.call_async(ListParameters.Request()).add_done_callback(on_names)

    def check_state(self) -> None:
        """Five times a second: is it time to close the run?"""
        if self.run_dir is None:
            return
        now = time.monotonic()
        if self.close_at is not None and now >= self.close_at:
            self.close_run('control disabled')
        elif self.enabled and now - self.status_mono > STATUS_LOST_S:
            self.enabled = False
            if not self.record_now:
                self.close_run('/mavlink/status lost')

    # --- writing ---

    def _rel(self) -> float:
        return round(time.monotonic() - self.t0, 3)

    def _write_line(self, f, data: dict) -> None:
        try:
            f.write(json.dumps(data) + '\n')
        except OSError as exc:
            self.get_logger().error(f'Write failed: {exc}')
            self.close_run(f'write failed: {exc}')

    def _write_tel(self, topic: str, data: dict) -> None:
        if self.run_dir is not None:
            self._write_line(self.tel_f, {'t': self._rel(), 'topic': topic, 'data': data})

    def flush_all(self) -> None:
        if self.run_dir is None:
            return
        try:
            self.tel_f.flush()
            self.scan_f.flush()
        except OSError as exc:
            self.close_run(f'write failed: {exc}')
            return
        if self.free_gb() < self.config.record_min_free_gb:
            self.get_logger().error('Disk is full, recording stopped')
            self.close_run('disk full')
            return
        for name in PARAM_NODES:    # a node that was not ready when the run opened
            if name not in self.meta['params'] and self.param_clients[name][0].service_is_ready():
                self.request_params(name, self.run_dir)

    # --- topics ---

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
        enabled = isinstance(data, dict) and bool(data.get('enabled', False))
        self.status_mono = time.monotonic()
        if not self.record_now:
            if enabled and not self.enabled:
                self.close_run('enabled again')     # only if the last run is still in its tail
                self.open_run()
            elif self.enabled and not enabled:
                self.close_at = time.monotonic() + self.config.record_tail_s
        self.enabled = enabled
        self._write_tel('/mavlink/status', data)

    def on_cmd(self, msg: TwistStamped) -> None:
        now = time.monotonic()
        if self.run_dir is None or now - self.last_cmd < 0.10:
            return
        self.last_cmd = now
        self._write_tel('/cmd_vel', {
            'v': round(float(msg.twist.linear.x), 4),
            'w': round(float(msg.twist.angular.z), 4),
        })

    def on_odom(self, msg: Odometry) -> None:
        now = time.monotonic()
        if self.run_dir is None or now - self.last_odom < 0.045:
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
        if self.run_dir is None or (now - self.last_dbg) * self.config.record_debug_fps < 1.0:
            return
        self.last_dbg = now
        try:
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        fname = f'{self.dbg_idx:05d}.jpg'
        cv.imwrite(str(self.debug_dir / fname), img, [int(cv.IMWRITE_JPEG_QUALITY), self.config.record_jpeg_quality])
        self._write_tel('/lane_follower/debug_image', {'file': f'debug/{fname}'})
        self.dbg_idx += 1

    def on_raw(self, msg: Image) -> None:
        now = time.monotonic()
        if self.run_dir is None or (now - self.last_raw) * self.config.record_raw_fps < 1.0:
            return
        self.last_raw = now
        try:
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        fname = f'{self.raw_idx:05d}.jpg'
        cv.imwrite(str(self.raw_dir / fname), img, [int(cv.IMWRITE_JPEG_QUALITY), self.config.record_jpeg_quality])
        self._write_tel('/camera/image_raw', {'file': f'raw/{fname}'})
        self.raw_idx += 1

    def on_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        if self.run_dir is None or (now - self.last_scan) * self.config.record_scan_fps < 1.0:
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
        self._write_line(self.scan_f, {'t': self._rel(), 'idx': self.scan_idx, 'pts': pts})
        self.scan_idx += 1


def main() -> None:
    parser = argparse.ArgumentParser(description='Record every driving attempt into its own folder.')
    parser.add_argument('runs_dir', nargs='?', default='~/runs', help='Where run folders are created')
    parser.add_argument('--options', default='', help='Start options to note in meta.json')
    parser.add_argument('--base-commit', default='', help='Commit the bridge was started from')
    parser.add_argument('--now', action='store_true',
                        help='One recording from now until Ctrl-C, e.g. while pushing the rover by hand')
    parser.add_argument('--settings', type=Path, default=SETTINGS, help='Block run_recorder of this file is used')
    parser.add_argument('--logs', type=Path, help='Folder with the logs of start_robot.sh, copied into each run')
    args, others = parser.parse_known_args()
    given = [arg for arg in others if ':=' in arg]      # name:=value, as for start_robot.sh

    rclpy.init(args=[arg for arg in others if arg not in given])
    node = RunRecorder(Path(args.runs_dir).expanduser().resolve(), args.options,
                       args.base_commit, args.now, read_config(args.settings, given), args.logs)

    def _stop(_signum, _frame) -> None:
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_run('recorder stopped')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
