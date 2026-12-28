#!/usr/bin/env python3
"""Checks used by start_robot.sh. One Python process instead of many slow `ros2` calls.

  robot_ready.py disabled          make sure control is off (exit 1 if it is on)
  robot_ready.py stop              switch control off
  robot_ready.py base              wait until lidar, camera and Pixhawk send fresh data
  robot_ready.py driver            wait until lane_follower works
  robot_ready.py go practice|race  switch control on: THE ROVER CAN MOVE. The only command that does it
"""
import argparse
import json
import select
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

FRESH_S = 1.5
HINTS = {
    'lidar': 'no /scan: check the lidar cable and power, log /tmp/sllidar.log',
    'camera': 'no /camera/image_raw: check the USB camera, log /tmp/base.log',
    'bridge': 'no /mavlink/status: mavlink_bridge is not running, log /tmp/base.log',
    'pixhawk': 'the bridge runs, but no heartbeat from the Pixhawk: check its power and serial cable',
    'odom': 'no fresh /odom: the Pixhawk has no position estimate yet',
    'driver': 'no /lane/status: lane_follower is not running, log /tmp/lane.log',
}


class Checker(Node):
    def __init__(self) -> None:
        super().__init__('robot_ready')
        self.seen = {}          # name -> time of the last message
        self.status = {}        # last /mavlink/status
        sensor = qos_profile_sensor_data
        self.create_subscription(LaserScan, '/scan', lambda _m: self.mark('lidar'), sensor)
        self.create_subscription(Image, '/camera/image_raw', lambda _m: self.mark('camera'), sensor)
        self.create_subscription(Odometry, '/odom', lambda _m: self.mark('odom'), sensor)
        self.create_subscription(String, '/lane/status', lambda _m: self.mark('driver'), 10)
        self.create_subscription(String, '/mavlink/status', self.on_status, 10)

    def mark(self, name: str) -> None:
        self.seen[name] = time.monotonic()

    def on_status(self, msg: String) -> None:
        self.status = json.loads(msg.data)
        self.mark('bridge')
        if self.status.get('hb_ok'):
            self.mark('pixhawk')

    def missing(self, names) -> list:
        now = time.monotonic()
        return [n for n in names if now - self.seen.get(n, -1e9) > FRESH_S]

    def wait(self, condition, timeout: float) -> bool:
        """Handle messages until condition() is true; False when time is up."""
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > end:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def wait_fresh(self, names, timeout: float) -> bool:
        if self.wait(lambda: not self.missing(names), timeout):
            return True
        for name in self.missing(names):
            print(f'MISSING {name}: {HINTS[name]}')
        return False

    def call(self, srv_type, name: str, request, timeout: float = 4.0):
        client = self.create_client(srv_type, name)
        if not self.wait(client.service_is_ready, timeout):
            return None
        future = client.call_async(request)
        self.wait(future.done, timeout)
        return future.result() if future.done() else None

    def set_control(self, on: bool):
        return self.call(SetBool, '/robocar/enable_control', SetBool.Request(data=on))

    def running_mode(self) -> str | None:
        """Ask the running lane_follower itself; do not trust notes about how it was started."""
        reply = self.call(GetParameters, '/lane_follower/get_parameters',
                          GetParameters.Request(names=['checkpoints', 'wait_for_green']))
        if reply is None or not reply.values:
            return None
        return 'race' if all(v.bool_value for v in reply.values) else 'practice'


def check_disabled(node: Checker) -> bool:
    if not node.wait_fresh(['bridge'], 6.0):
        return False
    if node.status.get('enabled'):
        print('CONTROL IS ON: the rover may be driving. Stop it first.')
        return False
    return True


def stop(node: Checker) -> bool:
    reply = node.set_control(False)
    print('Control is off' if reply else 'mavlink_bridge does not answer')
    return reply is not None


def go(node: Checker, wanted: str) -> bool:
    mode = node.running_mode()
    if mode is None:
        print(f'MISSING driver: {HINTS["driver"]}')
        return False
    if mode != wanted:
        print(f'REFUSED: you asked for {wanted.upper()}, but the rover was started in {mode.upper()} mode.')
        print(f'Run first: tools/start_robot.sh --{wanted}')
        return False
    if not check_disabled(node) or not node.wait_fresh(['lidar', 'camera', 'pixhawk', 'odom', 'driver'], 6.0):
        return False
    if 'run_recorder' not in node.get_node_names():
        print('WARNING: the recorder is not running, this attempt will NOT be recorded')

    print(f'\n######## {mode.upper()} ########')
    print('The rover will wait for the GREEN light, then drive the course.' if mode == 'race' else
          'The rover starts moving AT ONCE. It does not look at the traffic light.')
    print('Clear the track, keep a hand on the safety button.')
    print('Type  go  and Enter to drive, anything else cancels: ', end='', flush=True)
    if sys.stdin.readline().strip().lower() != 'go':
        print('Cancelled, control stays off')
        return False

    # Every stop puts the Pixhawk into Hold, so Guided is requested before each attempt.
    node.call(Trigger, '/robocar/set_guided', Trigger.Request())
    node.wait(lambda: node.status.get('mode') == 15, 4.0)
    reply = node.set_control(True)
    if reply is None or not reply.success:
        # No answer does not prove that control stayed off, so switch it off explicitly.
        node.set_control(False)
        print(f'NOT STARTED: {reply.message if reply else "mavlink_bridge does not answer"}')
        return False
    print('CONTROL IS ON. Press Enter to STOP. (If the connection drops, the rover keeps driving.)', flush=True)
    node.wait(lambda: node.status.get('enabled'), 2.0)

    watch_keyboard = True
    while node.status.get('enabled'):
        rclpy.spin_once(node, timeout_sec=0.05)
        if watch_keyboard and select.select([sys.stdin], [], [], 0)[0]:
            if sys.stdin.readline():
                return stop(node)
            watch_keyboard = False      # end of input = lost connection, not a stop command
    print('Control went off by itself, see /tmp/base.log for the reason')
    return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=['disabled', 'stop', 'base', 'driver', 'go'])
    parser.add_argument('mode', nargs='?', choices=['practice', 'race'])
    args = parser.parse_args()
    if args.command == 'go' and args.mode is None:
        parser.error('go needs practice or race')
    rclpy.init()
    node = Checker()
    try:
        if args.command == 'disabled':
            ok = check_disabled(node)
        elif args.command == 'stop':
            ok = stop(node)
        elif args.command == 'base':
            ok = node.wait_fresh(['lidar', 'camera', 'bridge', 'pixhawk', 'odom'], 20.0)
        elif args.command == 'driver':
            ok = node.wait_fresh(['driver'], 12.0)
        else:
            ok = go(node, args.mode)
    except KeyboardInterrupt:
        # Ctrl-C while the rover drives must stop it.
        ok = False
        if args.command == 'go' and rclpy.ok():
            stop(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
