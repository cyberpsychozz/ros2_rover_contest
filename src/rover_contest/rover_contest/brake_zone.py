"""Stop inside the braking zone. No ROS in this file.

The zone is 36 cm long with five yellow bars across the lane. The camera sees them from half a
metre away, so the robot measures how far the LAST bar is, counts down that distance with the
wheels, and stops with its driving axle in the middle of the zone. Before 2026-12-25 it simply
drove on for 0.35 s, which is right for one speed only.
"""
from dataclasses import dataclass

import numpy as np

from .geometry import CAMERA_DEPTH_K, CAMERA_X_M
from .stopping import StandTimer, StopConfig, speed_to_stop

LAST_BAR_TO_END_M = 0.07    # from the middle of the last bar to the end of the zone, from the track map
FARTHEST_M = 0.55           # farther away two bars melt into one in the picture


@dataclass(frozen=True)
class BrakeConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    brake_yellow_frac: float = 0.20
    brake_confirm_frames: int = 3
    brake_before_end_m: float = 0.18
    brake_blind_m: float = 0.45
    brake_hold_s: float = 1.5
    brake_wait_still_s: float = 3.0


def last_bar(yellow, value, horizon):
    """Distance from the axle to the farthest bar of a 640x480 picture, None if there is none.
    yellow: mask of the yellow pixels, value: brightness (V of HSV)."""
    top = int(np.ceil(horizon + CAMERA_DEPTH_K / (FARTHEST_M - CAMERA_X_M)))
    yellow, value = yellow[top:, 285:355], value[top:, 285:355]        # a strip in the middle
    # In some light the brown floor between the bars counts as yellow too, but the bars are brighter.
    dark, bright = np.percentile(value, (10, 90))
    across = np.count_nonzero(yellow & (value > 0.5 * (dark + bright)), axis=1) >= 42     # 60% of the strip
    edges = np.flatnonzero(np.diff(np.concatenate(([False], across, [False])).astype(int)))
    if not len(edges):
        return None
    first, end = edges[0], edges[1]
    if first == 0:          # cut off by the upper limit: we do not know where it ends
        return None
    return CAMERA_X_M + CAMERA_DEPTH_K / (top + 0.5 * (first + end - 1) - horizon)


class BrakeStop:
    """waiting (not started yet) -> armed -> approach -> holding -> done"""

    def __init__(self, config=BrakeConfig(), stop=StopConfig(), slowest=0.10, fastest=0.30):
        self.config, self.stop, self.slowest, self.fastest = config, stop, slowest, fastest
        self.reset('armed')

    def reset(self, state):
        self.state = state
        self.frames = 0
        self.remaining_m, self.bar_seen = None, False
        self.limit = self.fastest
        self.time = self.hold_since = None
        self.standing = StandTimer()

    def see(self, yellow_share, bar_m):
        """One camera picture. bar_m comes from last_bar(). Returns True when the zone is confirmed."""
        if self.state == 'armed':
            self.frames = self.frames + 1 if yellow_share >= self.config.brake_yellow_frac else 0
            if self.frames < self.config.brake_confirm_frames:
                return False
            self.state, self.remaining_m = 'approach', self.config.brake_blind_m
        elif self.state != 'approach':
            return False
        if bar_m is not None:
            self._measured(bar_m + LAST_BAR_TO_END_M - self.config.brake_before_end_m)
        return self.time is None     # True only for the picture that confirmed the zone

    def _measured(self, remaining):
        """A picture may miss the last bar and show the one before it. So a measurement that is a bar
        too short is ignored, and a longer one is believed."""
        shorter = self.remaining_m - remaining
        if not self.bar_seen:
            self.bar_seen, self.remaining_m = True, remaining
        elif abs(shorter) < 0.035:
            self.remaining_m -= 0.4 * shorter
        elif -0.20 < shorter < 0.0:
            self.remaining_m = remaining

    def step(self, now, speed):
        """Return the highest speed allowed now, None when there is nothing to do.
        speed: real speed from the wheels, None if the odometry is silent."""
        dt = 0.0 if self.time is None else now - self.time
        if self.state == 'approach':
            self.time = now
            rolling = self.limit if speed is None else max(speed, 0.0)   # without odometry: trust the command
            self.remaining_m -= rolling * dt
            self.limit = speed_to_stop(self.remaining_m, rolling, self.slowest, self.fastest, self.stop)
            if self.limit == 0.0:
                self.state, self.hold_since = 'holding', now
        elif self.state == 'holding':
            stood = self.standing.update(now, 0.0 if speed is None else speed)
            waited = now - self.hold_since
            if stood >= self.config.brake_hold_s or waited >= self.config.brake_hold_s + self.config.brake_wait_still_s:
                self.state = 'done'
        return self.limit if self.state in ('approach', 'holding') else None
