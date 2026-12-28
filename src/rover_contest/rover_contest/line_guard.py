"""Keep the wheels off the lines, whatever else wants to steer. No ROS in this file.

For every possible turn the guard works out where the wheels would go over the next 30 cm and how
close they would come to the lines. The wanted turn is used if it keeps the margin. If not, the
guard takes the turn closest to it that does; if none does, the one that stays farthest away.
A robot that is already too close must get away from the line step by step (guard_return).

Until 2026-12-25 the guard only looked straight ahead. In the zigzag the robot turns all the time,
so it noticed the inner corners too late and touched them (in the simulator).
"""
from dataclasses import dataclass

import numpy as np

from .geometry import WHEEL_HALF_M

STEP_M = 0.03           # the path is checked every 3 cm
WHEEL_REACH_M = 0.045   # line points this far ahead of or behind the axle are beside the wheels


@dataclass(frozen=True)
class GuardConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    guard_margin_m: float = 0.05
    guard_margin_avoid_m: float = 0.015
    guard_path_m: float = 0.30
    guard_path_avoid_m: float = 0.09
    guard_turn_delay_s: float = 0.20
    guard_return: float = 0.30


def wheel_clearance(yellow, white, v, w_now, turns, path_m=GuardConfig.guard_path_m,
                    turn_delay_s=GuardConfig.guard_turn_delay_s):
    """Distance between the wheels and the nearest line, + is inside the lane. Returns an array
    turns x steps, one step every STEP_M of the way; step 0 is where the robot is now.

    yellow, white: line points in base_link. The yellow line belongs on our left, the white one on
    our right, so a line that would pass under the robot counts as negative."""
    turns = np.asarray(turns, float)
    points = np.vstack((np.reshape(yellow, (-1, 2)), np.reshape(white, (-1, 2))))
    side = np.concatenate((np.ones(len(yellow)), -np.ones(len(white))))
    way = np.arange(0.0, path_m + 1e-6, STEP_M)
    if len(points) < 2:
        return np.full((len(turns), len(way)), np.inf)
    time = way / max(abs(v), 0.05)
    # The robot starts to turn late: until then it goes on with the turn it has now.
    late = np.minimum(time, turn_delay_s)
    heading = w_now * late + turns[:, None] * (time - late)                  # turns x way
    middle = np.concatenate((heading[:, :1], 0.5 * (heading[:, 1:] + heading[:, :-1])), axis=1)
    length = np.diff(way, prepend=0.0)
    x, y = np.cumsum(np.cos(middle) * length, axis=1), np.cumsum(np.sin(middle) * length, axis=1)
    c, s = np.cos(heading)[..., None], np.sin(heading)[..., None]
    dx, dy = points[:, 0] - x[..., None], points[:, 1] - y[..., None]        # turns x way x points
    ahead, left = dx * c + dy * s, -dx * s + dy * c
    beside = (np.abs(ahead) < WHEEL_REACH_M) & (np.abs(left) < 0.45)
    clearance = np.where(beside, side * left - WHEEL_HALF_M, np.inf)
    return np.partition(clearance, 1, axis=2)[..., 1]     # the second smallest: one false point cannot steer


def safe_turn(wanted, yellow, white, v, w_now, max_w, config=GuardConfig(), avoiding=False):
    """Return the turn to use: the wanted one, or the closest one that keeps the margin to the lines.

    avoiding: we pass a block. There the robot has to come nearer to the line, and it changes its
    turn every few centimetres, so it makes no sense to look far ahead with one and the same turn."""
    margin = config.guard_margin_avoid_m if avoiding else config.guard_margin_m
    path_m = config.guard_path_avoid_m if avoiding else config.guard_path_m
    turns = np.append(np.linspace(-max_w, max_w, 35), wanted)
    clearance = wheel_clearance(yellow, white, v, w_now, turns, path_m, config.guard_turn_delay_s)
    way = STEP_M * np.arange(clearance.shape[1])
    late = max(abs(v), 0.05) * config.guard_turn_delay_s                        # no turn helps before that
    needed = np.minimum(margin, clearance[0, 0] + config.guard_return * (way - late))
    spare = (clearance - needed)[:, 1:].min(axis=1)
    if spare[-1] >= 0.0:
        return float(wanted)
    good = spare >= 0.0 if (spare >= 0.0).any() else spare >= spare.max() - 0.003
    return float(turns[good][np.argmin(np.abs(turns[good] - wanted))])
