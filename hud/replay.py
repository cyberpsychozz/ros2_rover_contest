#!/usr/bin/env python3
"""Play a recorded run as if it were the robot, through the same sender."""
import argparse
import json
import time
from pathlib import Path

import cv2

from sender import RunState, Sender, load_sender_config, load_track, read_meta, start_pose

HERE = Path(__file__).resolve().parent
TOPICS = {'/odom': 'odom', '/cmd_vel': 'cmd', '/lane/status': 'lane', '/mavlink/status': 'mavlink'}
FRAMES = {'/camera/image_raw': 'raw', '/lane_follower/debug_image': 'debug'}


def load_events(run_dir: Path) -> list[tuple[float, str, object]]:
    events = []
    for line in (run_dir / 'telemetry.jsonl').read_text(encoding='utf-8').splitlines():
        item = json.loads(line)
        events.append((item['t'], item['topic'], item['data']))
    scans = run_dir / 'scans.jsonl'
    if scans.exists():
        for line in scans.read_text(encoding='utf-8').splitlines():
            item = json.loads(line)
            events.append((item['t'], 'scan', item['pts']))
    events.sort(key=lambda event: event[0])
    return events


class PlaybackClock:
    """Seconds since the start of the recording."""

    def __init__(self, speed: float, start_at: float) -> None:
        self.speed, self.start_at, self.zero = speed, start_at, time.monotonic()

    def __call__(self) -> float:
        return self.start_at + (time.monotonic() - self.zero) * self.speed

    def wait_until(self, t: float) -> None:
        delay = (t - self()) / self.speed
        if delay > 0:
            time.sleep(delay)


def read_picture(path: Path):
    image = cv2.imread(str(path))
    if image is None:
        raise ValueError(f'cannot read {path.name}')
    return image


def play(run_dir: Path, events: list, url: str, token: str, track: dict, start: list[float],
         speed: float, start_at: float) -> Sender:
    clock = PlaybackClock(speed, start_at)
    state = RunState(track, start, clock)
    state.meta = read_meta(run_dir)
    sender = Sender(url, token, state, 'replay', decode=read_picture)
    sender.start()
    try:
        for t, topic, data in events:
            if t < start_at:
                continue
            clock.wait_until(t)
            if topic in TOPICS:
                state.on_topic(TOPICS[topic], data)
            elif topic in FRAMES:
                state.on_frame(FRAMES[topic], run_dir / data['file'])
            elif topic == 'scan':
                state.on_scan(data)
        time.sleep(0.4)  # let the last state go out
    finally:
        sender.stop()
    return sender


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir', type=Path, nargs='?',
                        default=HERE.parents[1] / 'run_captures/run_20261225_152319')
    parser.add_argument('--config', type=Path, default=HERE / 'config.local.json')
    parser.add_argument('--relay', help='relay address, overrides the config')
    parser.add_argument('--track', type=Path, default=HERE.parent / 'src/rover_contest/config/track.yaml')
    parser.add_argument('--start', help='start pose on the track map as x,y,degrees (default: spawn in track.yaml)')
    parser.add_argument('--speed', type=float, default=1.0, help='1 = real speed; larger only for testing')
    parser.add_argument('--from', dest='start_at', type=float, default=0.0, help='skip to this second')
    parser.add_argument('--loop', action='store_true', help='start again when the recording ends')
    parser.add_argument('--allow-plain-ws', action='store_true')
    args = parser.parse_args()
    if args.speed <= 0:
        parser.error('--speed must be positive')
    url, token = load_sender_config(args.config, args.relay, args.allow_plain_ws)
    track, events = load_track(args.track), load_events(args.run_dir)
    print(f'{args.run_dir.name}: {events[-1][0]:.0f} s, speed x{args.speed:g}. Ctrl+C stops it.', flush=True)
    try:
        while True:
            sender = play(args.run_dir, events, url, token, track, start_pose(track, args.start),
                          args.speed, args.start_at)
            print(f'end of recording: {sender.sent} states sent, {sender.connections} connection(s)', flush=True)
            if not args.loop:
                break
    except KeyboardInterrupt:
        print('stopped')


if __name__ == '__main__':
    main()
