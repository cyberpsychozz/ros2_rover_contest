"""Drive into the free parking bay, stand there, and back out into the lane. No ROS in this file.

search: the robot follows the lane slowly. Every picture that shows the bays gives their place, and
        every lidar scan says in which bay something stands.
enter:  along a drawn way: a quarter circle to the left and then straight to the middle of the bay.
hold:   stand still.
exit:   the same way backwards. After it the robot is back in the lane and lane keeping goes on.

Places are kept in the frame of ShortRangePose (wheels and gyro). The whole manoeuvre is about 2 m
long, so the drift of that frame does not matter, and the wandering compass is not used at all.
"""
from dataclasses import dataclass
from math import cos, pi, sin

import numpy as np

from .bays import BAY_FAR_M, BAY_M, BAY_NEAR_M
from .block_gap import free_way
from .geometry import FRONT_M, REAR_M
from .stopping import STANDING_MS, StandTimer, StopConfig, speed_to_stop
from .track import clamp, local_points, world_points, wrap

WAY_STEP_M = 0.02
SPARE_M = 0.45          # the way begins this far before the turn, so that backing out can end straight


@dataclass(frozen=True)
class ParkConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    park_speed: float = 0.15
    park_radius_m: float = 0.20
    park_lookahead_m: float = 0.14
    park_hold_s: float = 2.5
    park_pictures: int = 3
    park_scans: int = 4
    park_marker_points: int = 5
    park_unclear_s: float = 4.0
    park_gap_m: float = 0.06
    park_correct_m: float = 0.12
    park_timeout_s: float = 50.0


class Parking:
    """search -> enter -> hold -> exit -> done, or failed. The bays are called 0 (near) and 1 (far)."""

    def __init__(self, config=ParkConfig(), stop=StopConfig(), slowest=0.10, max_angular=0.85):
        self.config, self.stop, self.slowest, self.max_angular = config, stop, slowest, max_angular
        self.reset()

    def reset(self):
        self.state = 'search'
        self.marks = []               # places of the far end of the bays, one per picture
        self.frame = None             # (x, y, direction): far end of the bays on the middle of the lane
        self.votes, self.vote = 0, None
        self.points = (0, 0)          # lidar points in both bays, for the log
        self.bay = None               # the bay we drive into
        self.taken = set()            # bays that turned out to be occupied
        self.waiting_since = self.blocked_since = self.begun = None
        self.standing = StandTimer()
        self.path, self.progress = None, 0
        self.back_up = self.finished = False
        self.shift = 0.0              # how far the camera has moved the way along the lane

    @property
    def busy(self):
        """The robot leaves the lane on purpose: lane keeping and the line guard are off."""
        return self.state in ('enter', 'hold', 'exit')

    @property
    def found(self):
        return self.frame is not None

    def see(self, lane, end_m, divider_m, pose):
        """One picture: the lane as a Lane, and find_bay_marks()."""
        if self.state != 'search' or lane is None:
            return
        if divider_m is not None:
            end_m = divider_m + BAY_M     # it is closer to us, so a tilted camera matters less
        if end_m is None:
            return
        x, y = world_points([lane.to_robot(end_m, 0.0)], pose)[0]
        self.marks = [*self.marks[-5:], (x, y, pose[2] + lane.heading)]
        marks = np.array(self.marks)
        middle = np.median(marks, axis=0)
        agree = (np.hypot(*(marks[:, :2] - middle[:2]).T) < 0.07) & (np.abs(marks[:, 2] - middle[2]) < 0.12)
        if agree.sum() >= self.config.park_pictures:
            self.frame = marks[agree].mean(axis=0)

    def see_bay(self, centre, pose):
        """One picture on the way in: find_bay_centre(). Move the way to the middle of the bay."""
        if self.state != 'enter' or centre is None or abs(wrap(pose[2] - self.frame[2] - pi / 2)) > 0.5:
            return
        if (len(self.path) - self.progress) * WAY_STEP_M < 0.22:
            return                    # too late to move sideways without ending up askew
        along = local_points(world_points([centre], pose), self.frame)[0, 0] - self._centre(self.bay)
        shift = clamp(along, -self.config.park_correct_m, self.config.park_correct_m) - self.shift
        self.shift += 0.4 * shift
        self.path = self.path + 0.4 * shift * np.array([cos(self.frame[2]), sin(self.frame[2])])

    def _centre(self, bay):
        """Middle of a bay along the lane; the far end of the bays is 0."""
        return -BAY_M * (1.5 if bay == 0 else 0.5) + 0.01

    def _count_points(self, scan, pose):
        """Which bay is occupied? The marker is a box, 12 x 18 cm and 20 cm high."""
        points = local_points(world_points(scan, pose), self.frame) if len(scan) else np.empty((0, 2))
        inside = (points[:, 1] > BAY_NEAR_M + 0.03) & (points[:, 1] < BAY_FAR_M)
        self.points = tuple(int(np.count_nonzero(inside & (np.abs(points[:, 0] - self._centre(bay)) < 0.20)))
                            for bay in (0, 1))
        full = [count >= self.config.park_marker_points or bay in self.taken
                for bay, count in enumerate(self.points)]
        vote = None if full[0] == full[1] else int(full[0])        # the bay that is free
        self.votes = self.votes + 1 if vote == self.vote else 1
        self.vote = vote
        return full

    def step(self, now, pose, speed, scan, new_scan):
        """Return (v, w), or (highest speed, None) while the robot follows the lane, or None."""
        if self.state == 'search':
            return self._search(now, pose, speed, scan, new_scan)
        if self.state == 'enter':
            return self._enter(now, pose, speed, scan)
        if self.state == 'hold':
            if self.standing.update(now, speed) >= self.config.park_hold_s:
                self._leave(now, pose)
            return 0.0, 0.0
        if self.state == 'exit':
            return self._exit(now, pose, speed, scan)
        return None

    def _search(self, now, pose, speed, scan, new_scan):
        cfg = self.config
        if self.frame is None:
            return cfg.park_speed, None
        along = local_points([pose[:2]], self.frame)[0, 0]
        if new_scan:
            self._count_points(scan, pose)
        if self.begun is not None and now - self.begun > cfg.park_timeout_s:
            self.state = 'failed'
            return None
        if self.vote is not None and self.votes >= cfg.park_scans:
            self.bay = self.vote       # may still change until the turn begins: from close by we see better
        # Before the choice: go on until the last place where we can still turn into the near bay.
        remaining = self._centre(self.bay or 0) - cfg.park_radius_m - along
        if self.bay is None:
            limit = speed_to_stop(remaining, max(speed, 0.0), self.slowest, cfg.park_speed, self.stop)
            if limit > 0.0:
                return limit, None
            self.waiting_since = now if self.waiting_since is None else self.waiting_since
            if now - self.waiting_since > cfg.park_unclear_s:
                full = [count >= cfg.park_marker_points or i in self.taken for i, count in enumerate(self.points)]
                if all(full):
                    self.state = 'failed'
                else:
                    self.bay = 0       # nothing seen in either: try, the lidar looks again on the way in
            return 0.0, None
        if remaining > 0.02 + 0.2 * abs(speed):      # it takes 0.2 s until the robot really turns
            return cfg.park_speed, None
        self._begin(now, pose)
        return self._enter(now, pose, speed, scan)

    def _begin(self, now, pose):
        """Draw the way: back up if we are too far already, a quarter circle, and straight in."""
        self.state, self.begun, self.progress, self.shift = 'enter', self.begun or now, 0, 0.0
        self.blocked_since = None
        centre, r = self._centre(self.bay), self.config.park_radius_m
        deep = 0.5 * (BAY_NEAR_M + BAY_FAR_M) - 0.5 * (FRONT_M + REAR_M)    # the body in the middle of the bay
        angles = np.linspace(-pi / 2, 0.0, 16)
        arc = np.column_stack((centre - r + r * np.cos(angles), r + r * np.sin(angles)))
        straight = np.column_stack((np.full(60, centre), np.linspace(r, deep, 60)))
        self.path = world_points(self._even(np.vstack(([centre - r - SPARE_M, 0.0], arc, straight))), self.frame)
        self.back_up = local_points([pose[:2]], self.frame)[0, 0] > centre - r + 0.06

    @staticmethod
    def _even(points):
        """The same line with a point every WAY_STEP_M."""
        length = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))))
        keep = np.concatenate(([True], np.diff(length) > 1e-6))
        steps = np.arange(0.0, length[-1] + 1e-6, WAY_STEP_M)
        return np.column_stack([np.interp(steps, length[keep], points[keep, i]) for i in (0, 1)])

    def _follow(self, pose, v, path, beyond):
        """Pure pursuit: turn so that the robot meets the way park_lookahead_m farther on.
        Returns the turn and how much of the way is left. beyond: direction of the way after its end."""
        local = local_points(path, pose)
        window = slice(self.progress, self.progress + 25)      # never jump to another part of the way
        self.progress += int(np.argmin(np.hypot(*local[window].T)))
        ahead = self.progress + int(round(self.config.park_lookahead_m / WAY_STEP_M))
        if ahead < len(local):
            x, y = local[ahead]
        else:
            extra = (ahead - len(local) + 1) * WAY_STEP_M
            x, y = local[-1] + extra * np.array([cos(beyond - pose[2]), sin(beyond - pose[2])])
        w = v * 2.0 * y / max(x * x + y * y, 0.01)
        return clamp(w, -self.max_angular, self.max_angular), (len(local) - 1 - self.progress) * WAY_STEP_M

    def _enter(self, now, pose, speed, scan):
        cfg = self.config
        if now - self.begun > cfg.park_timeout_s:
            self._leave(now, pose)
            return 0.0, 0.0
        along = local_points([pose[:2]], self.frame)[0]
        if self.back_up:
            # We noticed too late: go back along the lane to where the turn begins.
            if along[0] > self._centre(self.bay) - cfg.park_radius_m - 0.02 and along[1] < 0.25:
                heading = wrap(self.frame[2] - pose[2])
                return -cfg.park_speed, clamp(1.5 * heading + 1.5 * along[1], -0.4, 0.4)
            self.back_up = False
            return 0.0, 0.0
        inwards = self.frame[2] + pi / 2
        w, left = self._follow(pose, cfg.park_speed, self.path, inwards)
        v = speed_to_stop(left, max(speed, 0.0), self.slowest, cfg.park_speed, self.stop)
        if v == 0.0:
            self.state, self.standing = 'hold', StandTimer()
            return 0.0, 0.0
        way = free_way(scan, v, w, 0.50)
        if way is not None and way - cfg.park_gap_m < max(speed, self.slowest) * self.stop.stop_roll_s:
            # Something stands in this bay after all, or somebody walked by.
            self.blocked_since = now if self.blocked_since is None else self.blocked_since
            if now - self.blocked_since > 2.0:
                self.taken.add(self.bay)
                self._leave(now, pose)
            return 0.0, 0.0
        self.blocked_since = None
        # Without speed the robot would turn on the spot, so turn only as fast as it rolls.
        return v, w * clamp(abs(speed) / v, 0.3, 1.0)

    def _leave(self, now, pose):
        """Back out along the way we came, as far as we got."""
        self.state, self.blocked_since = 'exit', None
        done = local_points(self.path, pose)
        nearest = int(np.argmin(np.hypot(*done.T)))
        self.path = self.path[:nearest + 1][::-1]
        self.progress = 0

    def _exit(self, now, pose, speed, scan):
        cfg = self.config
        w, left = self._follow(pose, -cfg.park_speed, self.path, self.frame[2] + pi)
        turned, side = wrap(pose[2] - self.frame[2]), local_points([pose[:2]], self.frame)[0, 1]
        rolling = abs(speed) * self.stop.stop_roll_s
        straight = left < SPARE_M and abs(turned) < 0.15 and abs(side) < 0.10
        if straight or left <= rolling or self.finished:
            self.finished = True
            if abs(speed) < STANDING_MS:
                self._next()
            return 0.0, 0.0
        behind = scan[scan[:, 0] < 0.0] if len(scan) else scan
        if free_way(behind, -cfg.park_speed, w, 0.12) is not None:
            return 0.0, 0.0          # wait: this station has given its points, a collision costs more
        return -cfg.park_speed, w * clamp(abs(speed) / cfg.park_speed, 0.3, 1.0)

    def _next(self):
        """Back in the lane. If that bay was occupied, try the other one."""
        self.finished = False
        other = 1 - self.bay
        if self.bay not in self.taken:
            self.state = 'done'
        elif other in self.taken:
            self.state = 'failed'
        else:
            self.bay, self.state = None, 'search'
            self.votes, self.vote, self.waiting_since = 0, None, None
