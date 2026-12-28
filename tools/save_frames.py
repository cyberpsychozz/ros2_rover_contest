#!/usr/bin/env python3
"""Save raw /camera/image_raw frames as PNG, e.g. for tuning the traffic light detector.

Only listens to the camera, publishes nothing. Record one whole traffic light cycle:
python3 save_frames.py cycle --count 200 --every 0.2 --timeout 60
"""
import argparse
import time
from pathlib import Path

import cv2 as cv
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('label', help='file name prefix, e.g. cycle')
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--every', type=float, default=0.3, help='seconds between saved frames')
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--out', type=Path, default=Path.home() / 'light_frames')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('save_frames')
    bridge = CvBridge()
    prefix = f'{args.label}_{time.strftime("%H%M%S")}'
    saved, received, last = 0, 0, 0.0

    def on_image(msg):
        nonlocal saved, received, last
        received += 1
        now = time.monotonic()
        if saved < args.count and now - last >= args.every:
            path = args.out / f'{prefix}_{saved + 1:03d}.png'
            if cv.imwrite(str(path), bridge.imgmsg_to_cv2(msg, 'bgr8')):
                saved, last = saved + 1, now

    node.create_subscription(Image, '/camera/image_raw', on_image, qos_profile_sensor_data)
    start = time.monotonic()
    while saved < args.count and time.monotonic() - start < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    elapsed = time.monotonic() - start
    print(f'Saved {saved} of {args.count} frames to {args.out}/{prefix}_*.png, '
          f'camera delivers {received / elapsed:.1f} frames/s')
    if not received:
        print('No images on /camera/image_raw: is the camera node running with the same ROS_DOMAIN_ID?')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
