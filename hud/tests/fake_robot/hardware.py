#!/usr/bin/env python3
"""Pretends to be the robot's hardware, so that the real programs can run without a robot.

  pixhawk   answers on a serial port like the Pixhawk and "drives". The switch on the robot: echo off > /tmp/fake_switch
  camera    plays recorded pictures as /camera/image_raw
  lidar     plays recorded scans as /scan
"""
import json
import math
import os
import pty
import select
import struct
import sys
import time
import tty
from pathlib import Path

RECORDING = Path.home() / 'recording'
SWITCH, PORT, SEEN = Path('/tmp/fake_switch'), Path('/dev/ttyS3'), Path('/tmp/fake_pixhawk.json')


def turning(w: float, kept: float, wanted: float, rolling: bool, dt: float) -> tuple:
    """The turn as in run_20261228_033354: push builds up until the wheels break loose, and is kept while standing."""
    kept += 176 * (wanted - w) * dt
    push = kept + 120 * wanted + 80 * (wanted - w)
    if rolling:
        goal = push / 350
    elif abs(push) < (430 if abs(w) < 0.02 else 330):
        goal = 0.0
    else:
        goal = math.copysign(abs(push) - 330, push) / 230
    return w + (goal - w) * min(1, dt / 0.15), kept


def pixhawk() -> None:
    from rover_contest import mavlink_bridge as mav
    ours, theirs = pty.openpty()
    tty.setraw(theirs)
    PORT.unlink(missing_ok=True)
    PORT.symlink_to(os.ttyname(theirs))
    SWITCH.write_text('on')
    seq, buffer, mode = 0, bytearray(), 4
    x = y = yaw = v = w = 0.0
    thrust = turn = kept = 0.0
    told, last, beat = 0.0, time.monotonic(), 0.0

    def send(msgid: int, payload: bytes) -> None:
        nonlocal seq
        os.write(ours, mav.encode_frame(msgid, payload, seq, 1, 1))
        seq = (seq + 1) & 255

    while True:
        if select.select([ours], [], [], 0.02)[0]:
            buffer.extend(os.read(ours, 4096))
        for _sys, _comp, msgid, payload in mav.decode_frames(buffer):
            if msgid == mav.MSG_COMMAND_LONG:
                p = struct.unpack('<fffffffHBBB', payload.ljust(33, b'\0'))
                if p[7] == mav.MAV_CMD_DO_SET_MODE:
                    mode = int(p[1])
            elif msgid == mav.MSG_SET_ATTITUDE_TARGET:
                p = struct.unpack('<IffffffffBBB', payload.ljust(39, b'\0'))
                turn, thrust, told = p[7], p[8], time.monotonic()
        now = time.monotonic()
        dt, last = now - last, now
        armed = SWITCH.read_text().strip() == 'on'
        drives = armed and mode == mav.ROVER_MODE_GUIDED and now - told < 1.0
        v += ((thrust * 2.0 if drives else 0.0) - v) * min(1, dt / 0.3)
        if drives:
            w, kept = turning(w, kept, turn, abs(v) > 0.05, min(dt, 0.05))
        else:
            w, kept = 0.0, 0.0
        yaw = mav.wrap_angle(yaw + w * dt)
        x, y = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt
        ms = int(now * 1000) & 0xFFFFFFFF
        send(mav.MSG_ATTITUDE, struct.pack('<Iffffff', ms, 0, 0, yaw, 0, 0, w))
        send(mav.MSG_LOCAL_POSITION_NED, struct.pack('<Iffffff', ms, x, y, 0, v * math.cos(yaw), v * math.sin(yaw), 0))
        if now - beat > 0.5:
            beat = now
            send(mav.MSG_HEARTBEAT, struct.pack('<IBBBBB', mode, 10, 3, 1 | (0x80 if armed else 0), 4, 3))
        part = SEEN.with_suffix('.part')
        part.write_text(json.dumps({'mode': mode, 'drives': drives, 'v': round(v, 3), 'w': round(w, 3), 'x': x, 'y': y}))
        part.replace(SEEN)


def camera() -> None:
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node('v4l2_camera')
    pub = node.create_publisher(Image, '/camera/image_raw', 10)
    pictures = [cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2YUV_YUY2).tobytes()
                for p in sorted((RECORDING / 'raw').glob('*.jpg'))]
    n = [0]

    def publish() -> None:
        msg = Image(height=480, width=640, encoding='yuv422_yuy2', step=1280)
        msg.header.stamp, msg.header.frame_id = node.get_clock().now().to_msg(), 'camera_optical_frame'
        msg.data = pictures[n[0] // 4 % len(pictures)]      # recorded at 3 a second, played a bit faster
        n[0] += 1
        pub.publish(msg)
    node.create_timer(1 / 30, publish)
    rclpy.spin(node)


def lidar() -> None:
    import rclpy
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('sllidar_node')
    pub = node.create_publisher(LaserScan, '/scan', 10)
    scans = [json.loads(line)['pts'] for line in (RECORDING / 'scans.jsonl').read_text().splitlines()]
    n = [0]

    def publish() -> None:
        ranges = [math.inf] * 720
        for x, y in scans[n[0] % len(scans)]:       # undo the mounting: lidar 0.13 m back, turned round
            a = math.atan2(-y, -(x + 0.130))
            ranges[int((a + math.pi) / (2 * math.pi) * 720) % 720] = math.hypot(x + 0.130, y)
        n[0] += 1
        msg = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=2 * math.pi / 720, range_min=0.05,
                        range_max=12.0, scan_time=0.1, ranges=ranges)
        msg.header.stamp, msg.header.frame_id = node.get_clock().now().to_msg(), 'lidar_link'
        pub.publish(msg)
    node.create_timer(0.1, publish)
    rclpy.spin(node)


if __name__ == '__main__':
    {'pixhawk': pixhawk, 'camera': camera, 'lidar': lidar}[sys.argv[1]]()
