"""Track coordinates and local path following."""
from math import atan2, cos, sin, sqrt

import numpy as np


def clamp(value, low, high):
    return min(high, max(low, value))


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def local_point(position, pose):
    dx, dy = np.asarray(position) - pose[:2]
    h = pose[2]
    return np.array([cos(h) * dx + sin(h) * dy, -sin(h) * dx + cos(h) * dy])


def world_points(points, pose):
    h = pose[2]
    rotation = np.array([[cos(h), sin(h)], [-sin(h), cos(h)]])
    return np.asarray(points) @ rotation + pose[:2]


def local_points(points, pose):
    """The opposite of world_points: many points seen from the pose."""
    h = pose[2]
    rotation = np.array([[cos(h), -sin(h)], [sin(h), cos(h)]])
    return (np.asarray(points) - np.asarray(pose[:2])) @ rotation


def smooth_path(anchors):
    """Sample a Catmull–Rom spline so pursuit also works between sparse anchors."""
    anchors = np.asarray(anchors, dtype=float)
    padded = np.vstack((2 * anchors[0] - anchors[1], anchors, 2 * anchors[-1] - anchors[-2]))
    segments = []
    for a, b, c, d in zip(padded, padded[1:], padded[2:], padded[3:]):
        samples = max(4, int(np.linalg.norm(c - b) / 0.012))
        t = np.linspace(0, 1, samples, endpoint=False)[:, None]
        segments.append(0.5 * (2*b + (-a+c)*t + (2*a-5*b+4*c-d)*t*t
                               + (-a+3*b-3*c+d)*t*t*t))
    return np.vstack((*segments, anchors[-1]))


class Track:
    def __init__(self, config):
        self.spawn = np.array(config['spawn'])
        self.points = smooth_path(config['route'])
        self.distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(self.points, axis=0), axis=1))]
        self.brake = self.station(config['brake'], 0, 4)
        self.gate = self.station(config['gate'], 12)
        self.finish = self.distance[-1]
        self.blocks = [(self.station(point, 6, 12), point[0]) for point in config['blocks']]
        self.bays = config['parking']['bays']
        self.road_y = config['parking']['road_y']
        self.depth_y = config['parking']['depth_y']
        self.parking = [self.station((x, self.road_y), 10, 15) for x in self.bays]
        self.slow = [(self.station(start), self.station(end), speed)
                     for start, end, speed in config['slow']]

    def station(self, point, low=0.0, high=np.inf):
        ids = np.flatnonzero((self.distance >= low) & (self.distance <= high))
        return self.distance[ids[np.argmin(np.linalg.norm(self.points[ids] - point, axis=1))]]

    def progress(self, position, previous):
        return self.station(position, max(0, previous - 0.12), previous + 0.46)

    def point(self, progress):
        return np.array([np.interp(progress, self.distance, self.points[:, axis])
                         for axis in (0, 1)])

    def speed(self, progress):
        return min([0.34] + [v for start, end, v in self.slow if start <= progress <= end])

    def drive(self, pose, progress, stop, offset, velocity, lane_trim=0.0):
        """Pure pursuit with a speed cap for the turn and distance left to stop."""
        remaining = max(0.0, stop - progress)
        lookahead = 0.16 + 0.40 * abs(velocity)
        goal_s = min(stop, progress + lookahead)
        goal = self.point(goal_s)
        goal[1] += offset(goal_s)
        x, y = local_point(goal, pose)
        direction = atan2(y, x)
        curvature = 2 * y / max(0.012, x*x + y*y)
        if abs(direction) > 0.70 and remaining > 0.055:
            return 0.0, clamp(1.7 * direction, -1.13, 1.13)
        speed = min(self.speed(progress), 1.04 / max(0.01, abs(curvature)),
                    sqrt(0.58 * max(0.0, remaining - 0.015)),
                    max(0.075, remaining * 1.8))
        return speed, clamp(speed * curvature + lane_trim, -1.15, 1.15)
