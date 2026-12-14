"""OpenCV image cues and LaserScan geometry for the course robocar."""
from math import cos, sin

import cv2 as cv
import numpy as np

from .track import local_point, world_points


class Camera:
    def __init__(self, pitch=0.20):
        self.pitch = pitch
        self.intrinsics = None
        self.hsv = None

    def calibrate(self, intrinsics):
        if intrinsics[0] > 0 and intrinsics[4] > 0:
            self.intrinsics = intrinsics[0], intrinsics[4], intrinsics[2], intrinsics[5]

    def update(self, image):
        self.hsv = cv.cvtColor(image, cv.COLOR_BGR2HSV)

    def project(self, point, pose):
        if self.intrinsics is None or self.hsv is None:
            return None
        forward, left = local_point(point[:2], pose)
        forward -= 0.065
        left += 0.00567
        z = point[2] - 0.103
        depth = cos(self.pitch)*forward - sin(self.pitch)*z
        if depth <= 0.025:
            return None
        fx, fy, cx, cy = self.intrinsics
        return (round(cx - fx*left/depth),
                round(cy + fy*(-sin(self.pitch)*forward - cos(self.pitch)*z)/depth))

    def patch(self, point, pose, x_radius, y_radius):
        pixel = self.project(point, pose)
        if pixel is None:
            return None
        u, v = pixel
        rows, cols = self.hsv.shape[:2]
        if not (x_radius <= u < cols-x_radius and y_radius <= v < rows-y_radius):
            return None
        return self.hsv[v-y_radius:v+y_radius+1, u-x_radius:u+x_radius+1]

    def traffic_light(self, pose):
        # The three LED centres have the same x/y but distinct heights.
        scores = {}
        for label, height in [('red', 0.164), ('yellow', 0.146), ('green', 0.128)]:
            patch = self.patch((-0.6054, -1.3215, height), pose, 9, 3)
            if patch is None:
                continue
            h, s, v = cv.split(patch)
            color = {'red': (h <= 11) | (h >= 170), 'yellow': (h >= 17) & (h <= 43),
                     'green': (h >= 45) & (h <= 100)}[label]
            scores[label] = np.count_nonzero(color & (s >= 95) & (v >= 105))
        if not scores:
            return 'unknown'
        best = max(scores, key=scores.get)
        return best if scores[best] >= 3 else 'unknown'

    def gate_open(self, pose):
        # After lifting, the upper red stripe is ~185 mm above the floor.
        patch = self.patch((-1.02, -0.65, 0.185), pose, 22, 16)
        if patch is None:
            return False
        h, s, v = cv.split(patch)
        return np.count_nonzero(((h < 13) | (h > 170)) & (s > 100) & (v > 100)) >= 8

    def lane_error(self, pose, target, width):
        """Compare observed yellow/white tape against its expected lateral positions."""
        errors = []
        for side in (-1, 1):
            offsets = np.linspace(-0.15, 0.15, 31)
            values = []
            for shift in offsets:
                point = world_points([[target, side*width/2 + shift]], pose)[0]
                patch = self.patch((*point, 0), pose, 1, 1)
                if patch is None:
                    values.append(0)
                    continue
                h, s, v = cv.split(patch)
                mask = ((h < 44) & (s > 100) & (v > 100) if side > 0
                        else (s < 85) & (v > 158))
                values.append(np.count_nonzero(mask))
            visible = np.flatnonzero(np.asarray(values) >= 5)
            if 0 < len(visible) <= 10:
                errors.append(float(np.median(offsets[visible])))
        return float(np.mean(errors)) if errors else None


def scan_points(msg):
    ranges = np.asarray(msg.ranges, dtype=float)
    angle = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
    valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
    return np.column_stack((-0.130 - ranges[valid]*np.cos(angle[valid]),
                            -ranges[valid]*np.sin(angle[valid])))


def hits(points, x, y, dx, dy):
    return np.count_nonzero((abs(points[:, 0] - x) <= dx) & (abs(points[:, 1] - y) <= dy))


def blocked(points, v):
    if abs(v) < 1e-4:
        return False
    x, y = points.T
    stopping = abs(v) * 0.18 + v*v / 0.85
    swept = ((x > 0.070) & (x < 0.096 + stopping) if v > 0
             else (x < -0.189) & (x > -0.215 - stopping))
    return np.count_nonzero(swept & (abs(y) < 0.107)) >= 2
