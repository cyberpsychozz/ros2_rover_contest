"""Stop before the line of the gate, wait for the arm, and cross the finish. No ROS in this file.

The camera finds the marks (marks.py). Between two pictures, and when a mark has disappeared under
the robot, the wheels count the way.
"""
from dataclasses import dataclass

import numpy as np

from .geometry import CAMERA_X_M, FRONT_M
from .stopping import StandTimer, StopConfig, speed_to_stop

LINE_TO_ARM_M = 0.40      # from the near edge of the stop line to the arm, from the track map
FAR_FLAG_PX = 160         # a flag farther from the middle of the picture is not in our lane
FLAG_ABOVE_PX = 15        # a closed flag ends near the horizon or below it


@dataclass(frozen=True)
class GateConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    gate_before_line_m: float = 0.12
    gate_confirm_frames: int = 2
    gate_slow: float = 0.20
    gate_flag_px: int = 10
    gate_lifted_m: float = 0.20
    gate_half_width_m: float = 0.15
    gate_open_frames: int = 5
    gate_open_wait_s: float = 1.0
    gate_unseen_wait_s: float = 6.0


class GateStop:
    """off -> looking -> approach -> holding -> done"""

    def __init__(self, config=GateConfig(), stop=StopConfig(), slowest=0.10, fastest=0.30):
        self.config, self.stop, self.slowest, self.fastest = config, stop, slowest, fastest
        self.reset()

    def reset(self, state='off'):
        self.state = state
        self.frames = 0
        self.line_m = None                    # from the axle to the near edge of the stop line
        self.time = self.flag_time = None
        self.standing = StandTimer()
        self.stood_s = 0.0
        self.closed_frames = self.open_frames = 0
        self.was_closed = False
        self.open_since = None
        self.limit = self.fastest

    def look(self):
        """Start looking for the gate. Does nothing if it was already found or passed."""
        if self.state == 'off':
            self.reset('looking')

    @property
    def remaining_m(self):
        """How far the robot should still drive."""
        return None if self.line_m is None else self.line_m - FRONT_M - self.config.gate_before_line_m

    def _arm_in_scan(self, scan, around=None):
        """Distance to what the lidar sees in the lane where the arm should be, or None."""
        if not len(scan):
            return None
        x, y = scan[:, 0], scan[:, 1]
        near, far = (0.30, 1.10) if around is None else (around - 0.12, around + 0.12)
        there = x[(np.abs(y) < self.config.gate_half_width_m) & (x > near) & (x < far)]
        return float(np.median(there)) if len(there) >= 2 else None

    def see(self, now, line_m, flag, scan, px_per_m):
        """One camera picture: distance of the stop line, the striped flag, and the last lidar scan."""
        if self.state not in ('looking', 'approach', 'holding'):
            return
        cfg = self.config
        flag = flag if flag is not None and flag.size_px >= cfg.gate_flag_px else None
        if self.state == 'looking':
            in_lane = flag is not None and abs(flag.across_px) < FAR_FLAG_PX and flag.below_px > -FLAG_ABOVE_PX
            if in_lane:
                self.flag_time = now
                arm = self._arm_in_scan(scan)
                if line_m is None and arm is not None:   # the line was missed: work it out from the arm
                    line_m = arm - LINE_TO_ARM_M
            self.frames = self.frames + 1 if line_m is not None else 0
            if self.frames >= cfg.gate_confirm_frames:
                self.state, self.line_m, self.time = 'approach', line_m, now
            return
        if line_m is not None and abs(line_m - self.line_m) < 0.15:
            self.line_m += 0.5 * (line_m - self.line_m)
        arm_m = self.line_m + LINE_TO_ARM_M
        depth = max(0.15, arm_m - CAMERA_X_M)
        closed = self._arm_in_scan(scan, arm_m) is not None or (
            flag is not None and flag.height(depth) < cfg.gate_lifted_m
            and abs(flag.left(depth, px_per_m)) < cfg.gate_half_width_m)
        if closed:
            self.closed_frames += 1
            self.was_closed |= self.closed_frames >= 2
            self.open_frames, self.open_since = 0, None
        else:
            self.closed_frames = 0
            self.open_frames += 1
            self.open_since = now if self.open_since is None else self.open_since

    def _is_open(self, now):
        cfg = self.config
        if self.open_since is None or self.open_frames < cfg.gate_open_frames \
                or now - self.open_since < cfg.gate_open_wait_s:
            return False
        # The arm was never seen: it may be open already, or we do not recognise it. The judge
        # lifts it 3 to 4 s after the robot has stopped, so after a longer wait it is up in any case.
        return self.was_closed or self.stood_s >= cfg.gate_unseen_wait_s

    def step(self, now, speed):
        """Return the highest speed allowed now, or None. speed: from the wheels, None if unknown."""
        dt = 0.0 if self.time is None else now - self.time
        self.time = now
        rolling = self.limit if speed is None else speed
        if self.line_m is not None:
            self.line_m -= rolling * dt
        if self.state == 'looking':
            flag_ahead = self.flag_time is not None and now - self.flag_time < 1.0
            return self.config.gate_slow if flag_ahead else None
        if self.state == 'approach':
            self.limit = speed_to_stop(self.remaining_m, max(rolling, 0.0), self.slowest, self.fastest, self.stop)
            if self.limit == 0.0:
                self.state = 'holding'
        elif self.state == 'holding':
            self.stood_s = self.standing.update(now, 0.0 if speed is None else speed)
            if self.stood_s > 0.0 and self._is_open(now):
                self.state = 'done'
        return self.limit if self.state in ('approach', 'holding') else None


@dataclass(frozen=True)
class FinishConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    finish_past_m: float = 0.15
    finish_pictures: int = 2


class FinishLine:
    """Count the way to the finish squares and say when the wheels are over them."""

    def __init__(self, config=FinishConfig()):
        self.config = config
        self.reset()

    def reset(self):
        self.finish_m = self.time = None      # from the axle to the middle of the squares
        self.pictures = 0

    def see(self, now, finish_m):
        if finish_m is None:
            return
        self.pictures += 1
        self.finish_m, self.time = finish_m, now

    def step(self, now, speed):
        """Return True as soon as the axle is finish_past_m behind the squares."""
        if self.finish_m is None or self.pictures < self.config.finish_pictures:
            return False
        self.finish_m -= speed * (now - self.time)
        self.time = now
        return self.finish_m <= -self.config.finish_past_m
