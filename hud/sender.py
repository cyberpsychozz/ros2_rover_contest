"""Shared by the robot node and the replay: turns topic data into messages and sends them.

RunState  keeps only the NEWEST value of every topic.
Sender    is a background thread: every 0.2 s it sends one picture and one state message,
          then waits for the relay's "ack". Nothing is ever queued: if the network is slow,
          the next message simply contains newer data and everything in between is skipped.
"""
import fcntl
import json
import math
import secrets
import threading
import time
from pathlib import Path
from urllib.parse import urlsplit

import cv2
import yaml

from wsclient import BINARY, TEXT, WsClient, WsError, is_local

PERIOD_S = 0.2          # 5 messages per second, each with at most one picture
FRAME_WIDTH = 480
JPEG_QUALITY = 60


def clean(value):
    """Make a value safe for JSON: NaN and infinity become None ("not known")."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


def load_sender_config(path: Path, relay_url: str | None, allow_plain: bool) -> tuple[str, str]:
    config = json.loads(path.read_text(encoding='utf-8'))
    url, token = relay_url or config.get('relay_url', ''), config.get('robot_token', '')
    if len(token) < 32 or 'CHANGE_ME' in token:
        raise SystemExit(f'{path}: robot_token is missing or still the example value')
    parts = urlsplit(url)
    if parts.scheme == 'ws' and not is_local(parts.hostname or '') and not allow_plain:
        raise SystemExit('ws:// is not encrypted. Use wss://, or add --allow-plain-ws on a network you trust.')
    return url, token


def encode_frame(image) -> bytes:
    """Shrink a BGR picture and compress it to JPEG."""
    height, width = image.shape[:2]
    if width > FRAME_WIDTH:
        image = cv2.resize(image, (FRAME_WIDTH, round(height * FRAME_WIDTH / width)), interpolation=cv2.INTER_AREA)
    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise ValueError('JPEG encoding failed')
    return jpeg.tobytes()


PHONE_LOCK = Path('/tmp/robocar_phone.lock')


def phone_program_runs() -> bool:
    """remote.py sends everything robot_node.py does. Two senders would keep closing each other's connection."""
    with PHONE_LOCK.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def hold_phone_lock():
    """For remote.py. Keep the result: the lock is gone when the program ends, also after a crash."""
    lock = PHONE_LOCK.open('a')
    for _ in range(20):         # robot_node.py looks at it for a moment now and then
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return lock
        except BlockingIOError:
            time.sleep(0.1)
    raise SystemExit('ERROR: the phone program is already running, see hud/deploy/on_robot.sh status')


class RunState:
    def __init__(self, track: dict, start: list[float], clock=time.monotonic) -> None:
        """start: [x, y, heading in degrees] where the robot stands on the track map."""
        self.lock = threading.Lock()
        self.clock = clock
        self.track = track
        self.start = start
        self.meta: dict = {}
        self.topics: dict[str, tuple[float, dict]] = {}   # name -> (time received, data)
        self.scan = None
        self.scan_count = 0
        self.frames: dict[str, tuple[float, object]] = {}  # 'raw'/'debug' -> (time, picture)
        self.logs = None    # None = this source has no log messages
        self.attempt = 0
        self.align = None
        self.enabled = None
        self.extras = dict      # returns more fields for every state message, see remote.py
        self.sounds = None      # names on the soundboard, sent only when they change

    def zero(self) -> None:
        """Position and heading count from here: the robot stands at the start pose now."""
        with self.lock:
            self.attempt += 1
            self.align = None
            if 'odom' in self.topics:
                self._set_align('zeroed')

    def on_topic(self, name: str, data: dict) -> None:
        with self.lock:
            if name == 'mavlink' and 'enabled' in data:
                enabled = bool(data['enabled'])
                # lane_follower restarts its checkpoint course at this same moment.
                if enabled and self.enabled is False:
                    self.attempt += 1
                    self.align = None
                    if 'odom' in self.topics:
                        self._set_align('control enabled')
                self.enabled = enabled
            self.topics[name] = (self.clock(), clean(data))
            if name == 'odom' and self.align is None:
                self._set_align('control enabled' if self.attempt else 'sender started')

    def _set_align(self, taken_at: str) -> None:
        """Remember once which /odom pose corresponds to the start pose on the track."""
        odom = self.topics['odom'][1]
        pose = [odom.get('x'), odom.get('y'), odom.get('yaw_deg')]
        if None not in pose:
            self.align = {'odom': pose, 'track': self.start, 'taken_at': taken_at}

    def on_scan(self, points: list) -> None:
        """points: [[x, y], ...] in metres, x forward, y left, relative to the robot."""
        with self.lock:
            odom = self.topics.get('odom')
            pose = None
            if odom:
                pose = [odom[1].get('x'), odom[1].get('y'), odom[1].get('yaw_deg')]
            self.scan_count += 1
            # Keep the pose reported when the scan arrived, otherwise turning would smear walls.
            self.scan = (self.clock(), self.scan_count, pose if pose and None not in pose else None, points)

    def on_frame(self, kind: str, picture) -> None:
        with self.lock:
            self.frames[kind] = (self.clock(), picture)

    def on_log(self, level: str, node: str, text: str) -> None:
        with self.lock:
            entry = {'time': time.time(), 'level': level, 'node': node[:60], 'text': text[:200]}
            self.logs = ((self.logs or []) + [entry])[-6:]

    def message(self) -> dict:
        with self.lock:
            now = self.clock()
            state = {
                'type': 'state', 't': round(now, 3), 'attempt': self.attempt, 'align': self.align,
                'meta': clean(self.meta), 'logs': self.logs, 'scan': None,
            }
            for name in ('odom', 'cmd', 'lane', 'mavlink'):
                entry = self.topics.get(name)
                state[name] = {'age_s': round(now - entry[0], 3), 'data': entry[1]} if entry else None
            if self.scan:
                t, count, pose, points = self.scan
                state['scan'] = {'age_s': round(now - t, 3), 'n': count, 'pose': pose, 'pts': points}
            return state

    def take_frame(self, last_kind: str):
        """Return (kind, age, picture), alternating raw and debug, or None if nothing is new."""
        with self.lock:
            order = ('debug', 'raw') if last_kind == 'raw' else ('raw', 'debug')
            for kind in order:
                if kind in self.frames:
                    t, picture = self.frames.pop(kind)
                    return kind, self.clock() - t, picture
        return None


class Sender(threading.Thread):
    def __init__(self, url: str, token: str, state: RunState, source: str, decode=lambda picture: picture) -> None:
        super().__init__(daemon=True)
        self.url, self.token, self.state, self.source = url, token, state, source
        self.decode = decode            # turns a stored picture into a BGR array, in this thread
        self.session = secrets.token_hex(8)
        self.stopping = threading.Event()
        self.sent = 0
        self.connections = 0

    def run(self) -> None:
        wait = 0.5
        while not self.stopping.is_set():
            ws = None
            sent_before = self.sent
            try:
                ws = WsClient(self.url, self.token)
                self.connections += 1
                print(f'[hud] connected to {self.url}', flush=True)
                self._stream(ws)
            except (OSError, WsError, ValueError) as error:
                print(f'[hud] no connection: {error}', flush=True)
            finally:
                if ws:
                    ws.close()
            wait = 0.5 if self.sent > sent_before else min(wait * 2, 5.0)
            self.stopping.wait(wait)

    def _stream(self, ws: WsClient) -> None:
        hello = {'type': 'hello', 'source': self.source, 'session': self.session, 'track': self.state.track}
        ws.send(TEXT, json.dumps(hello, allow_nan=False).encode())
        seq, round_trip, last_kind, sounds = 0, None, 'raw', None
        while not self.stopping.is_set():
            started = time.monotonic()
            frame = self.state.take_frame(last_kind)
            if frame:
                last_kind, age, picture = frame
                try:
                    jpeg = encode_frame(self.decode(picture))
                    age += time.monotonic() - started
                    header = json.dumps({'kind': last_kind, 'age_s': round(age, 3), 'mono': time.monotonic()})
                    ws.send(BINARY, header.encode() + b'\n' + jpeg)
                except (ValueError, cv2.error) as error:
                    print(f'[hud] skipped a picture: {error}', flush=True)
            seq += 1
            if self.state.sounds is not None and self.state.sounds != sounds:
                sounds = self.state.sounds
                ws.send(TEXT, json.dumps({'type': 'sounds', 'names': sounds}).encode())
            message = {**self.state.message(), **self.state.extras()}
            message.update(seq=seq, mono=time.monotonic(), robot_time=time.time(), round_trip_s=round_trip)
            ws.send(TEXT, json.dumps(message, allow_nan=False).encode())
            sent_at = time.monotonic()
            # Wait for the relay before sending more. This is what prevents a backlog.
            while json.loads(ws.receive_text()).get('ack') != seq:
                pass
            round_trip = round(time.monotonic() - sent_at, 3)
            self.sent += 1
            self.stopping.wait(max(0.0, PERIOD_S - (time.monotonic() - started)))

    def stop(self) -> None:
        self.stopping.set()
        self.join(timeout=5)


def load_track(path: Path) -> dict:
    return clean(yaml.safe_load(path.read_text(encoding='utf-8')))


def start_pose(track: dict, override: str | None) -> list[float]:
    """The start pose on the track map: from track.yaml, or "x,y,degrees" given by hand."""
    if override:
        x, y, degrees = (float(v) for v in override.split(','))
        return [x, y, degrees]
    x, y, radians = track['spawn']
    return [x, y, math.degrees(radians)]


def read_meta(run_dir: Path) -> dict:
    """Facts about a run from its meta.json. A missing file or key stays missing."""
    meta = {'run': run_dir.name}
    try:
        data = json.loads((run_dir / 'meta.json').read_text(encoding='utf-8'))
        for key in ('run', 'commit', 'branch', 'dirty', 'started_unix'):
            if data.get(key) is not None:
                meta[key] = data[key]
    except (OSError, ValueError, AttributeError):
        pass
    return meta
