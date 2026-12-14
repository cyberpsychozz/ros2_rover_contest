#!/usr/bin/env python3
"""Act as the simulator judge and save the autonomous controller's telemetry."""
import argparse
import json
from pathlib import Path
import subprocess
from time import monotonic

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def judge(*args):
    subprocess.run(['ros2', 'run', 'referee_console', 'sim_track_control', *args],
                   check=True, timeout=30)


class Trial(Node):
    def __init__(self, stream):
        super().__init__('trial_telemetry')
        self.report = None
        self.last_state = None
        self.stream = stream
        self.create_subscription(String, '/race/status', self.status, 20)

    def status(self, msg):
        self.report = json.loads(msg.data)
        self.stream.write(msg.data + '\n')
        self.stream.flush()
        if self.report['state'] != self.last_state:
            self.last_state = self.report['state']
            print(msg.data, flush=True)

    def wait(self, condition, seconds):
        end = monotonic() + seconds
        while monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.25)
            if self.report is not None and condition(self.report):
                return self.report
        raise TimeoutError(f'No expected state before timeout. Last report: {self.report}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first', choices=['left', 'right'], default='left')
    parser.add_argument('--occupied', choices=['left', 'right'], default='left')
    parser.add_argument('--seed', type=int, default=41)
    parser.add_argument('--timeout', type=float, default=300, help='Wall timeout in seconds')
    parser.add_argument('--output', type=Path, default=Path('runs/trial.jsonl'))
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    with args.output.open('x', encoding='utf-8') as stream:
        node = Trial(stream)
        try:
            node.wait(lambda report: report['state'] == 'wait_start' and report['ready'], 30)
            judge('layout', '--first', args.first, '--occupied', args.occupied)
            judge('gate', 'close')
            with subprocess.Popen(['ros2', 'run', 'referee_console', 'sim_track_control',
                                   'light', 'cycle', '--seed', str(args.seed)]) as signal:
                try:
                    node.wait(lambda _report: signal.poll() is not None, 35)
                finally:
                    if signal.poll() is None:
                        signal.kill()
                if signal.returncode != 0:
                    raise RuntimeError('Traffic light cycle failed')
            report = node.wait(lambda r: r['state'] in ('wait_gate', 'fault', 'done'), args.timeout)
            if report['state'] == 'wait_gate':
                opens_at = report['sim_s'] + 3.5
                report = node.wait(lambda r: r['sim_s'] >= opens_at or r['state'] == 'fault', 40)
                if report['state'] != 'fault':
                    judge('gate', 'open')
                    report = node.wait(lambda r: r['state'] in ('done', 'fault'), args.timeout)
            return 0 if report['state'] == 'done' else 1
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
