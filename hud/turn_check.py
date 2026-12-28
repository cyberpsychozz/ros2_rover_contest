#!/usr/bin/env python3
"""Why does turning start late? Prints the wanted turn, the motor power and the real turn from recorded runs.

On the robot:  python3 hud/turn_check.py          (the newest 3 runs in ~/runs)
Only reads files. Motor power (left, right): 1100 = off, 1900 = full. It does not show the direction.
"""
import json
import sys
from pathlib import Path

runs = [Path(p) for p in sys.argv[1:]] or sorted((Path.home() / 'runs').glob('run_[0-9]*/telemetry.jsonl'))[-3:]
for path in runs:
    print(f'== {path.parent.name}\n    time  wanted v     w | real v     w    yaw | motors')
    last, start, lines = {}, None, 0
    for line in path.open(encoding='utf-8'):
        try:
            row = json.loads(line)
        except ValueError:
            continue        # the last line of a run that was cut off
        if 'topic' not in row or 'data' not in row:
            continue        # a remark of the recorder
        last[row['topic']] = row['data']
        start = row['t'] if start is None else start
        cmd, odom = last.get('/cmd_vel'), last.get('/odom')
        if row['topic'] != '/mavlink/status' or not cmd or not odom or not row['data'].get('enabled') or lines >= 100:
            continue
        lines += 1
        servo = row['data'].get('servo') or []
        print(f"{row['t'] - start:8.1f}   {cmd['v']:6.2f} {cmd['w']:6.2f} | {odom['v']:6.2f} {odom['w']:6.2f} "
              f"{odom['yaw_deg']:6.1f} | {servo[0:1]} {servo[2:3]}")
