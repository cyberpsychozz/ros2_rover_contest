#!/usr/bin/env python3
"""Run the lane code over recorded camera frames, without ROS and without the robot.

  python3 tools/replay_lane.py run_captures/run_20261225_152319
  python3 tools/replay_lane.py datasets/hand_walk            (after unpacking hand_walk.tgz)

Useful options:
  --package DIR   use lane_follower.py from another checkout, to compare old and new code
  --frames 114-119 --verbose   print these frames only
  --draw DIR      save the frames with the guard points drawn on them

The recording was driven by the old code, so this shows what the new code SEES and ASKS for.
It cannot show how the robot would have moved.
"""
import argparse
import json
import sys
import time
from bisect import bisect_left
from pathlib import Path

import cv2 as cv
import numpy as np


def nearest(items, t):
    """Item of a time-sorted list [(time, value), ...] closest to t, or None if over 0.5 s away."""
    if not items:
        return None
    k = bisect_left(items, t, key=lambda item: item[0])
    best = min(items[max(0, k - 1):k + 1], key=lambda item: abs(item[0] - t))
    return best[1] if abs(best[0] - t) <= 0.5 else None


def load_run(folder: Path):
    """A folder made by tools/record_run.py: frames, odometry poses, lidar points."""
    frames, poses, w_cmds = [], [], []
    for line in open(folder / 'telemetry.jsonl', encoding='utf-8'):
        rec = json.loads(line)
        data = rec['data']
        if rec['topic'] == '/camera/image_raw':
            frames.append((rec['t'], folder / data['file']))
        elif rec['topic'] == '/odom':
            poses.append((rec['t'], (data['x'], data['y'], np.radians(data['yaw_deg']))))
        elif rec['topic'] == '/cmd_vel':
            w_cmds.append((rec['t'], data['w']))
    scans = [json.loads(line) for line in open(folder / 'scans.jsonl', encoding='utf-8')]
    scans = [(s['t'], np.array(s['pts'], dtype=float).reshape(-1, 2)) for s in scans]
    return frames, poses, scans, w_cmds


def load_hand_walk(folder: Path):
    """The unpacked hand_walk archive. It has no odometry, so the line memory stays off."""
    frames, scans = [], []
    for line in open(folder / 'meta.jsonl', encoding='utf-8'):
        rec = json.loads(line)
        if rec['k'] == 'raw':
            frames.append((rec['t'], folder / 'raw' / f"{rec['i']:04d}.jpg"))
        else:
            data = np.load(folder / 'scans' / f"{rec['i']:04d}.npz")
            r = data['ranges'].astype(float)
            a = float(data['angle_min']) + np.arange(len(r)) * float(data['angle_inc'])
            ok = np.isfinite(r) & (r >= float(data['rmin'])) & (r <= float(data['rmax']))
            xy = np.column_stack((-0.130 - r[ok] * np.cos(a[ok]), -r[ok] * np.sin(a[ok])))
            scans.append((rec['t'], xy))
    # meta.jsonl stops at frame 461 of 697; the rest gets the usual frame interval and no lidar.
    for number in range(len(frames) + 1, len(list((folder / 'raw').glob('*.jpg'))) + 1):
        frames.append((frames[-1][0] + 0.4, folder / 'raw' / f'{number:04d}.jpg'))
    return frames, [], scans, []


def draw(image, view, lane, horizon: float, out: Path, text: str) -> None:
    def pixel(x, y):
        depth = x - lane.CAMERA_X_M
        below = lane.CAMERA_DEPTH_K / depth
        return int(320 - y * 7.131 / lane.LANE_WIDTH_M * below), int(horizon + below)
    vis = image.copy()
    for points, color in ((view.yellow, (0, 0, 255)), (view.white, (255, 0, 255))):
        for x, y in points:
            cv.circle(vis, pixel(x, y), 5, color, -1)
    cv.line(vis, (300, pixel(view.clear_m + lane.CAMERA_X_M, 0)[1]),
            (340, pixel(view.clear_m + lane.CAMERA_X_M, 0)[1]), (0, 255, 0), 3)
    cv.putText(vis, text, (8, 40), cv.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    cv.imwrite(str(out), vis)


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--package', type=Path, default=root / 'src/rover_contest')
    parser.add_argument('--config', type=Path, default=root / 'lane_thresholds.yaml')
    parser.add_argument('--frames', default='', help='first-last, numbered as in the file names')
    parser.add_argument('--verbose', action='store_true')
    parser.add_argument('--draw', type=Path)
    parser.add_argument('--horizon', type=float, help='camera horizon row; the robot measures it at the start')
    args = parser.parse_args()

    sys.path.insert(0, str(args.package))
    import yaml
    from rover_contest import lane_follower as lane
    thresholds = yaml.safe_load(args.config.read_text())['lane_follower']['ros__parameters']
    if args.horizon:
        thresholds['lane_width_y0'] = args.horizon
    detector = lane.LaneDetector(**thresholds)
    is_run = (args.folder / 'telemetry.jsonl').exists()
    frames, poses, scans, w_cmds = (load_run if is_run else load_hand_walk)(args.folder)
    first, last = (int(v) for v in args.frames.split('-')) if args.frames else (0, 10**9)

    new_code = hasattr(lane, 'safe_turn')
    if new_code:
        guard = lane.GuardConfig()
        scanner, tracker = lane.RoadScanner(detector), lane.LaneTracker()
        yellow_memory, white_memory = lane.LineMemory(), lane.LineMemory()
    prev_center, spent, rows = None, 0.0, []
    for t, path in frames:
        image = cv.imread(str(path))
        number = int(path.stem)
        begin = time.perf_counter()
        det = (detector.detect(image, tracker.center_x, tracker.width_scale) if new_code
               else detector.detect(image, prev_center))
        if new_code:
            view = scanner.scan(image)
            spent += time.perf_counter() - begin
            valid_raw = det.valid
            det = tracker.update(det, t, detector)
            pose, scan = nearest(poses, t), nearest(scans, t)
            scan = np.empty((0, 2)) if scan is None else scan
            yellow = yellow_memory.update(lane.hide_blocks(view.yellow, scan), pose, t)
            white = white_memory.update(lane.hide_blocks(view.white, scan), pose, t)
            # What the robot would want here: only the P part of the steering, at 0.25 m/s.
            wanted = float(np.clip(1.4 * det.error, -0.85, 0.85)) if det.valid else 0.0
            push = (lane.safe_turn(wanted, yellow, white, 0.25, wanted, 0.85, guard) - wanted) / 0.85
            row = dict(n=number, t=t, valid=valid_raw, both=det.both_edges_rows, err=det.error,
                       push=push, side='white' if push > 0 else 'yellow' if push < 0 else '-',
                       points=(len(yellow), len(white)), clear=view.clear_m,
                       speed=lane.bend_speed(view.clear_m, scanner.limit_m, 0.20, 0.30),
                       width=tracker.width_scale, jump=tracker.suspicious, stop=tracker.must_stop(t),
                       crossed=lane.line_crossed(yellow, white), w_rec=nearest(w_cmds, t))
        else:
            spent += time.perf_counter() - begin
            prev_center = det.center_x if det.valid else prev_center
            row = dict(n=number, t=t, valid=det.valid, both=det.both_edges_rows, err=det.error)
        if first <= number <= last:
            rows.append(row)
            if args.verbose:
                print(' '.join(f'{k}={v:+.2f}' if isinstance(v, float) else f'{k}={v}' for k, v in row.items()))
            if args.draw and new_code:
                args.draw.mkdir(parents=True, exist_ok=True)
                draw(image, view, lane, detector.lane_width_y0, args.draw / path.name, f"push={push:+.2f} {row['side']} clear={view.clear_m:.2f}")

    n = len(rows)
    print(f'frames {n}, valid {sum(r["valid"] for r in rows)}, both lines {sum(r["both"] > 0 for r in rows)}')
    if new_code:
        for name, test in (('guard steers', lambda r: abs(r['push']) > 0.01), ('guard steers hard', lambda r: abs(r['push']) > 0.5), ('jumped lane', lambda r: r['jump']),
                           ('stop: jumped lane', lambda r: r['stop']), ('stop: line crossed', lambda r: r['crossed'])):
            hit = [r['n'] for r in rows if test(r)]
            print(f'{name}: {len(hit)} ({100 * len(hit) / max(1, n):.1f}%) {hit if len(hit) < 60 else ""}')
    print(f'detector time {1000 * spent / max(1, len(frames)):.2f} ms per frame')


if __name__ == '__main__':
    main()
