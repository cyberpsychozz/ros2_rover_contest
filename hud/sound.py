#!/usr/bin/env python3
"""Runs on the robot from power-on: everything the speaker plays. mixer.py does the mixing.

It only listens to the robot. The engine sound comes from ~/dynamic_rev, unchanged. If the speaker is
missing it tries again every 5 seconds, and if this program crashes nothing else notices.
"""
import argparse
import fcntl
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from mixer import BLOCK, Mixer, stage_of

JACK_SWITCHES = ('OUT1', 'Headphone', 'hp switch')     # OUT1 off = silent jack
REPO = Path(__file__).resolve().parent.parent
NEWEST_ONLY = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)


class Engine:
    """dynamic_rev's engine as blocks of the size the mixer wants. `on` is the start/kill button."""

    def __init__(self, synth, signals, convert) -> None:
        self.synth, self.signals, self.convert = synth, signals, convert
        self.rest = np.zeros((0, 2), np.int16)
        self.on = False

    def __call__(self) -> np.ndarray:
        car = self.synth.car
        if self.on:
            car.start()         # does nothing while it runs
        elif car.running or car.crank > 0:
            car.stop()
        while len(self.rest) < BLOCK:
            self.signals.update(time.monotonic())
            sound = np.frombuffer(self.convert(self.synth.render(4)), np.int16).reshape(-1, 2)
            self.rest = np.concatenate([self.rest, sound])
        out, self.rest = self.rest[:BLOCK], self.rest[BLOCK:]
        return out.astype(np.float32) / 32768


class SoundNode(Node):
    def __init__(self, mixer: Mixer, signals, engine: Engine) -> None:
        super().__init__('hud_sound', enable_rosout=False, start_parameter_services=False)
        self.mixer, self.signals, self.engine = mixer, signals, engine
        self.lane, self.enabled, self.save_at = {}, False, None
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, NEWEST_ONLY)
        self.create_subscription(Odometry, '/odom', self.on_odom, NEWEST_ONLY)
        self.create_subscription(String, '/mavlink/status', self.on_mavlink, NEWEST_ONLY)
        self.create_subscription(String, '/lane/status', self.on_lane, NEWEST_ONLY)
        self.create_subscription(String, '/hud/sound', self.on_order, 10)
        self.status_pub = self.create_publisher(String, '/hud/sound_status', 10)
        self.create_timer(0.5, self.publish_status)

    @staticmethod
    def parse(msg: String) -> dict:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return {}
        return data if isinstance(data, dict) else {}

    def on_cmd(self, msg: TwistStamped) -> None:
        self.signals.cmd_vel(time.monotonic(), msg.twist.linear.x)

    def on_odom(self, msg: Odometry) -> None:
        self.signals.odom(time.monotonic(), msg.twist.twist.linear.x)

    def on_mavlink(self, msg: String) -> None:
        data = self.parse(msg)
        self.enabled = bool(data.get('enabled'))
        self.signals.mavlink(time.monotonic(), data)
        self.follow()

    def on_lane(self, msg: String) -> None:
        self.lane = self.parse(msg)
        self.follow()

    def follow(self) -> None:
        self.mixer.follow(stage_of(self.enabled, self.lane.get('checkpoint') or ''), self.lane.get('reason') or '')

    def on_order(self, msg: String) -> None:
        data = self.parse(msg)
        if data.get('cmd') == 'sound' and isinstance(data.get('id'), int):
            self.mixer.play(data['id'])
        elif data.get('cmd') == 'audio':
            self.mixer.set_levels(data)
            self.save_at = time.monotonic() + 1.0     # not for every step of a moving slider
            self.publish_status()
        elif data.get('cmd') == 'engine' and isinstance(data.get('on'), bool):
            self.engine.on = data['on']
            self.publish_status()

    def publish_status(self) -> None:
        self.status_pub.publish(String(data=json.dumps({'names': self.mixer.names, **self.mixer.status(), 'engine_on': self.engine.on})))
        if self.save_at and time.monotonic() > self.save_at:
            self.save_at = None
            self.mixer.save()


def keep_jack_on(aux_device, quit_now: threading.Event) -> None:
    """A safety net in case something switches the jack off. 'hp switch' may read "off" while nothing plays, that is normal."""
    told = ''
    while not quit_now.is_set():
        problem = ''
        try:
            card = aux_device().split('CARD=')[1].split(',')[0]
            for switch in JACK_SWITCHES:
                done = subprocess.run(['amixer', '-q', '-c', card, 'sset', switch, 'on'], capture_output=True, text=True, timeout=5)
                problem = problem or (done.stderr.strip() if done.returncode else '')
        except (OSError, subprocess.SubprocessError) as error:
            problem = str(error)
        if problem and problem != told:
            print(f'[sound] cannot switch the AUX jack on: {problem}', flush=True)
        told = problem
        quit_now.wait(3.0)


def play(mixer: Mixer, car, open_speaker, quit_now: threading.Event) -> None:
    """The speaker takes sound only as fast as it plays it, and that sets the pace."""
    while not quit_now.is_set():
        if mixer.silent():
            quit_now.wait(0.1)      # switched off: no processor time, and the speaker is free for others
            continue
        speaker = None
        try:
            speaker, write_all = open_speaker()
            while not quit_now.is_set() and not mixer.silent():
                write_all(speaker.stdin, mixer.block().tobytes())
        except (OSError, subprocess.SubprocessError) as error:
            print(f'[sound] no sound: {error}. Trying again in 5 s', flush=True)
            quit_now.wait(5.0)
        finally:
            if speaker:
                speaker.kill()
                speaker.wait()
            car.stop()
            mixer.reset()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--settings', type=Path, default=REPO / 'src/rover_contest/config/settings.yaml')
    parser.add_argument('--sounds', type=Path, default=Path.home() / 'hud/sounds')
    parser.add_argument('--engine-dir', type=Path, default=Path.home() / 'dynamic_rev')
    parser.add_argument('--saved', type=Path, default=Path.home() / 'hud/audio.json')
    parser.add_argument('--device', help='exact ALSA output; default: the AUX jack')
    parser.add_argument('--to-file', type=Path, help='write raw sound here instead of the speaker (tests)')
    args = parser.parse_args()
    if not (args.engine_dir / 'engine.py').exists():
        sys.exit(f'ERROR: no engine sound in {args.engine_dir}, copy the dynamic_rev folder there')
    sys.path.append(str(args.engine_dir))
    import yaml
    from audio import ToCard, aux_device, player, write_all
    from engine import Synth
    from signals import Signals

    # The same lock as dynamic_rev/run.sh: the jack cannot play two.
    lock = open('/tmp/dynamic_rev.lock', 'w', encoding='utf-8')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit('ERROR: dynamic_rev/run.sh is running, stop it first')
    os.nice(10)     # driving goes first
    settings = yaml.safe_load(args.settings.read_text(encoding='utf-8'))
    speeds, own = settings['/**']['ros__parameters'], settings['hud']['ros__parameters']
    synth = Synth()
    signals = Signals(synth.car, speeds['max_linear'])
    engine = Engine(synth, signals, ToCard())
    mixer = Mixer(engine, args.sounds, own['hud_duck_db'], own['hud_driver_gap_s'],
                  own['hud_song_fade_s'], own['hud_board_max_s'], args.saved)

    def open_speaker():
        if args.to_file:
            return subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-re', '-f', 's16le', '-ar', '48000', '-ac', '2',
                                     '-i', '-', '-f', 's16le', str(args.to_file)], stdin=subprocess.PIPE,
                                    bufsize=0), write_all
        return player(args.device or aux_device()), write_all

    quit_now = threading.Event()
    rclpy.init()
    node = SoundNode(mixer, signals, engine)
    threading.Thread(target=mixer.load, daemon=True).start()
    if not args.to_file and not args.device:
        threading.Thread(target=keep_jack_on, args=(aux_device, quit_now), daemon=True).start()
    playing = threading.Thread(target=play, args=(mixer, synth.car, open_speaker, quit_now), daemon=True)
    playing.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        quit_now.set()
        playing.join(3.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
