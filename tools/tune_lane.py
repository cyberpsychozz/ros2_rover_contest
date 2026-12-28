#!/usr/bin/env python3
"""Interactive HSV threshold tuner using the actual LaneDetector masks.

Reads an image, video, camera, or ROS image topic. Never publishes commands.
"""
import argparse
from pathlib import Path
import sys
import time

import cv2 as cv
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'rover_contest'))
from rover_contest.lane_follower import LaneDetector


CONTROLS = {
    'road_h_min': 179, 'road_h_max': 179, 'road_s_min': 255,
    'road_v_min': 255, 'road_v_max': 255, 'road_b_minus_r': 255,
    'yellow_h_min': 179, 'yellow_h_max': 179,
    'yellow_s_min': 255, 'yellow_v_min': 255,
    'white_s_max': 255, 'white_v_min': 255, 'yellow_r_minus_b': 255,
}
WINDOW = 'Lane thresholds'


def load_settings(path):
    settings = vars(LaneDetector()).copy()
    if path:
        data = yaml.safe_load(Path(path).read_text())
        values = data['lane_follower']['ros__parameters']
        unknown = set(values) - set(settings)
        if unknown:
            raise ValueError(f'Unknown detector parameters: {sorted(unknown)}')
        settings.update(values)
    for name, maximum in CONTROLS.items():
        value = settings[name]
        if not isinstance(value, int) or not 0 <= value <= maximum:
            raise ValueError(f'{name} must be an integer in 0..{maximum}')
    validate(settings)
    return settings


def validate(settings):
    for low, high in [('road_h_min', 'road_h_max'), ('road_v_min', 'road_v_max'),
                      ('yellow_h_min', 'yellow_h_max'), ('roi_y_start', 'roi_y_end')]:
        if settings[low] > settings[high]:
            raise ValueError(f'{low} must be <= {high}')
    if settings['roi_y_start'] < 0 or settings['roi_y_step'] < 2:
        raise ValueError('ROI start must be >= 0 and step >= 2')


def save_settings(path, settings):
    validate(settings)
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump({'lane_follower': {'ros__parameters': settings}}, sort_keys=False))
    print(f'Saved {output.resolve()}', flush=True)


def render(frame, settings):
    detector = LaneDetector(**settings)
    det = detector.detect(frame)
    panels = [detector.annotate(frame, det)]
    y0 = min(frame.shape[0] - 1, settings['roi_y_start'])
    y1 = min(frame.shape[0], settings['roi_y_end'] + 1)
    for mask in detector.masks(frame[y0:y1]):
        panel = np.zeros_like(frame)
        panel[y0:y1] = cv.cvtColor(mask, cv.COLOR_GRAY2BGR)
        panels.append(panel)
    for panel, title in zip(panels, ['Detection', 'Road (opened)', 'Yellow: R-B > 10', 'White']):
        cv.putText(panel, title, (12, 50), cv.FONT_HERSHEY_SIMPLEX, .7, (0, 200, 255), 2)
    return np.vstack([np.hstack(panels[:2]), np.hstack(panels[2:])])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--image', help='Still image')
    source.add_argument('--video', help='Video file (loops at EOF)')
    source.add_argument('--camera', help='Camera index or /dev/videoN')
    source.add_argument('--topic', help='ROS sensor_msgs/Image topic')
    parser.add_argument('--load', help='Previously saved detector YAML')
    parser.add_argument('--output', default='lane_thresholds.yaml', help='YAML destination on S')
    parser.add_argument('--preview', help='Save one preview image without opening GUI')
    args = parser.parse_args()
    capture = node = ros = None
    try:
        settings = load_settings(args.load)
        initial = settings.copy()
        frame = None
        if args.image:
            frame = cv.imread(args.image)
            if frame is None:
                raise ValueError(f'Cannot read image: {args.image}')
        elif args.topic:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            from cv_bridge import CvBridge, CvBridgeError
            ros = rclpy
            ros.init(args=[])
            node = ros.create_node('lane_threshold_tuner')
            bridge = CvBridge()

            def receive(msg):
                nonlocal frame
                try:
                    frame = bridge.imgmsg_to_cv2(msg, 'bgr8')
                except CvBridgeError as error:
                    node.get_logger().warning(str(error))

            node.create_subscription(Image, args.topic, receive, qos_profile_sensor_data)
        else:
            device = args.video or args.camera
            if args.camera and device.isdigit():
                device = int(device)
            capture = cv.VideoCapture(device)
            if not capture.isOpened():
                raise ValueError(f'Cannot open source: {device}')
            if args.camera:
                capture.set(cv.CAP_PROP_FRAME_WIDTH, 640)
                capture.set(cv.CAP_PROP_FRAME_HEIGHT, 480)

        if not args.preview:
            cv.namedWindow(WINDOW, cv.WINDOW_NORMAL)
            cv.resizeWindow(WINDOW, 600, 800)
            for name, maximum in CONTROLS.items():
                cv.createTrackbar(name, WINDOW, settings[name], maximum, lambda _: None)
            for name in ('roi_y_start', 'roi_y_end'):
                cv.createTrackbar(name, WINDOW, min(settings[name], 479), 479, lambda _: None)
            cv.namedWindow('Lane masks', cv.WINDOW_NORMAL)
            cv.resizeWindow('Lane masks', 1280, 960)
            print('S: save YAML | Space: freeze frame | R: reset loaded values | Q/Esc: quit')
            print('HSV: H=0..179, S/V=0..255. Input is resized to 640x480.')

        frozen = None
        waiting_since = time.monotonic()
        while True:
            if node:
                ros.spin_once(node, timeout_sec=0.01)
                if not ros.ok():
                    break
            if capture:
                ok, new_frame = capture.read()
                if not ok and args.video:
                    capture.set(cv.CAP_PROP_POS_FRAMES, 0)
                    ok, new_frame = capture.read()
                if not ok:
                    raise ValueError('Failed to read frame from source')
                frame = new_frame
            if frame is None:
                if time.monotonic() - waiting_since > 10:
                    raise ValueError('No ROS image received in 10 seconds; check topic and ROS_DOMAIN_ID')
                continue
            shown = cv.resize(frame, (640, 480)) if frozen is None else frozen
            error = ''
            if not args.preview:
                for name in [*CONTROLS, 'roi_y_start', 'roi_y_end']:
                    settings[name] = cv.getTrackbarPos(name, WINDOW)
            try:
                validate(settings)
                view = render(shown, settings)
            except ValueError as exc:
                error = str(exc)
                view = shown.copy()
                cv.putText(view, 'Invalid min/max or ROI', (10, 30), cv.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 255), 2)
            if args.preview:
                if error:
                    raise ValueError(error)
                if not cv.imwrite(args.preview, view):
                    raise ValueError(f'Cannot write preview: {args.preview}')
                print(f'Saved preview: {args.preview}')
                break
            cv.imshow('Lane masks', view)
            key = cv.waitKey(30) & 0xFF
            if key in (27, ord('q')):
                break
            if key == ord('s'):
                if error:
                    print(f'Not saved: {error}')
                else:
                    save_settings(args.output, settings)
            elif key == ord(' '):
                frozen = shown.copy() if frozen is None else None
            elif key == ord('r'):
                settings = initial.copy()
                for name in [*CONTROLS, 'roi_y_start', 'roi_y_end']:
                    cv.setTrackbarPos(name, WINDOW, settings[name])
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        parser.exit(1, f'Error: {exc}\n')
    except KeyboardInterrupt:
        pass
    finally:
        if capture:
            capture.release()
        if node:
            node.destroy_node()
        if ros and ros.ok():
            ros.shutdown()
        if not args.preview:
            cv.destroyAllWindows()


if __name__ == '__main__':
    main()
