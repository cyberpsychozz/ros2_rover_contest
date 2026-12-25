"""Marks across the lane, found by the camera: stop line, finish squares, the arm of the gate. No ROS here.

ground_view() turns the road in front of the robot into a picture seen from above. There a stop
line is simply "white across the whole lane", and the finish is "white and dark squares in turn".
"""
from dataclasses import dataclass

import cv2 as cv
import numpy as np

from .geometry import CAMERA_DEPTH_K, CAMERA_X_M, CAMERA_Z_M, LANE_WIDTH_M

CELL_M = 0.005                    # one pixel of the view from above
NEAR_M, FAR_M = 0.12, 0.75        # part of the road that is used, measured from the camera
HALF_M = 0.30                     # ... and this far to both sides


@dataclass(frozen=True)
class MarkConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    mark_white_share: float = 0.85
    finish_squares: int = 5
    flag_hue_width: int = 10
    flag_s_min: int = 100
    flag_v_min: int = 80
    flag_stripes: int = 3
    flag_columns: int = 5


def ground_view(bgr, horizon, px_per_m_at_1m):
    """The road from above: first row = farthest, middle column = straight ahead."""
    rows, cols = int(round((FAR_M - NEAR_M) / CELL_M)), int(round(2 * HALF_M / CELL_M))
    depth = lambda row: FAR_M - row * CELL_M
    corners = [(0, 0), (cols, 0), (0, rows), (cols, rows)]
    there = [(320 + (col * CELL_M - HALF_M) * px_per_m_at_1m / depth(row), horizon + CAMERA_DEPTH_K / depth(row))
             for col, row in corners]
    matrix = cv.getPerspectiveTransform(np.float32(there), np.float32(corners))
    return cv.warpPerspective(bgr, matrix, (cols, rows), flags=cv.INTER_LINEAR)


def px_per_m(detector):
    """Picture width of 1 m that is 1 m away."""
    return detector.lane_width_k / LANE_WIDTH_M * CAMERA_DEPTH_K


def view_from_above(bgr, detector):
    """White and road masks of ground_view(), or None for a picture of another size."""
    if bgr.shape[:2] != (480, 640):
        return None
    view = ground_view(bgr, detector.lane_width_y0, px_per_m(detector))
    hsv = cv.cvtColor(view, cv.COLOR_BGR2HSV)
    yellow, bright = detector.line_masks(view, hsv)
    return bright & ~yellow, ~(yellow | bright)


def _runs(flags):
    """Start and end of every run of True."""
    edges = np.flatnonzero(np.diff(np.concatenate(([0], flags.astype(np.int8), [0]))))
    return edges.reshape(-1, 2)


def _row_to_x(row):
    return CAMERA_X_M + FAR_M - row * CELL_M


def find_stop_line(above, config=MarkConfig()):
    """Distance from the wheel axle to the near edge of a white line across the lane, or None.

    The line is 4 cm thick with road in front of and behind it. The outer line of a bend also lies
    across the picture, but behind that one there is floor and not road."""
    if above is None:
        return None
    white, road = above
    middle = slice(int((HALF_M - 0.11) / CELL_M), -int((HALF_M - 0.11) / CELL_M))
    white, road = white[:, middle], road[:, middle]
    # The robot may stand a little askew, so every column is measured alone: near and far edge.
    edges = []
    for col in range(0, white.shape[1], 3):
        found = None
        for start, end in _runs(white[:, col]):
            thick = (end - start) * CELL_M
            behind, before = road[max(0, start - 30):max(0, start - 2), col], road[end + 2:end + 14, col]
            if 0.02 <= thick <= 0.08 and len(behind) >= 20 and behind.mean() >= 0.9 \
                    and len(before) >= 4 and before.mean() >= 0.9:
                found = end                      # keep the nearest one
        edges.append(np.nan if found is None else found)
    edges = np.array(edges, float)
    seen = np.flatnonzero(np.isfinite(edges))
    if len(seen) < max(3, config.mark_white_share * len(edges)):
        return None
    slope, offset = np.polyfit(seen, edges[seen], 1)
    if np.abs(edges[seen] - slope * seen - offset).max() > 0.03 / CELL_M or abs(slope) > 3 * 0.45:
        return None          # not straight, or askew by more than 24 degrees
    return float(_row_to_x(np.median(edges[seen])))


def find_finish(above, config=MarkConfig()):
    """Distance from the wheel axle to the middle of the finish squares, or None.

    The robot comes out of a bend here and sees the squares at an angle. So we do not look at rows:
    we want several separate white spots, each as big as one square, that lie along one line."""
    if above is None:
        return None
    white = cv.erode(above[0].astype(np.uint8), np.ones((3, 3), np.uint8))   # part squares that touch
    count, _, stats, centres = cv.connectedComponentsWithStats(white, connectivity=4)
    size = np.maximum(stats[:, cv.CC_STAT_WIDTH], stats[:, cv.CC_STAT_HEIGHT]) * CELL_M
    filled = stats[:, cv.CC_STAT_AREA] / (stats[:, cv.CC_STAT_WIDTH] * stats[:, cv.CC_STAT_HEIGHT])
    square = (size > 0.02) & (size < 0.12) & (filled > 0.40)
    square[0] = False                                                          # 0 is the background
    if square.sum() < config.finish_squares:
        return None
    x = _row_to_x(centres[square, 1])
    left = HALF_M - centres[square, 0] * CELL_M
    # The line that most squares lie on, among the lines through any two of them.
    i, j = np.triu_indices(len(x), 1)
    length = np.hypot(x[j] - x[i], left[j] - left[i])
    i, j, length = i[length > 0.12], j[length > 0.12], length[length > 0.12]
    if not len(i):
        return None
    off = np.abs((left[j] - left[i])[:, None] * (x - x[i][:, None])
                 - (x[j] - x[i])[:, None] * (left - left[i][:, None])) / length[:, None]
    near = off < 0.035
    best = np.argmax(near.sum(axis=1))
    x, left = x[near[best]], left[near[best]]
    if len(x) < config.finish_squares or np.ptp(left) < 0.12:
        return None
    spread = np.sort(left)
    if np.diff(spread).max() > 0.12:                                           # squares have no big gaps
        return None
    slope, middle = np.polyfit(left, x, 1)
    return float(middle) if abs(slope) < 1.7 else None


@dataclass
class Flag:
    """The red and white striped flag at the end of the arm, in the picture."""
    across_px: float  # middle of the flag, + is left of the middle of the picture
    below_px: float   # its lower end, + is below the horizon
    size_px: int      # number of picture columns with stripes

    def height(self, distance_m):
        """Height of the lower end above the ground if the arm is this far from the camera."""
        return CAMERA_Z_M - self.below_px * distance_m * CAMERA_Z_M / CAMERA_DEPTH_K

    def left(self, distance_m, px_per_m_at_1m):
        return self.across_px * distance_m / px_per_m_at_1m


def find_flag(bgr, horizon, config=MarkConfig()):
    """Look for a stack of red and white stripes. Nothing else on the track looks like that."""
    if bgr.shape[:2] != (480, 640):
        return None
    top, bottom = max(0, int(horizon) - 200), int(horizon) + 110
    h, s, v = cv.split(cv.cvtColor(bgr[top:bottom], cv.COLOR_BGR2HSV))
    width = config.flag_hue_width
    red = ((h < width) | (h >= 180 - width)) & (s > config.flag_s_min) & (v > config.flag_v_min)
    light = (s < 90) & (v > 110)
    stripes = red & (cv.dilate(light.astype(np.uint8), np.ones((9, 1), np.uint8)) > 0)   # red with white close to it
    starts = np.diff(stripes.astype(np.int8), axis=0, prepend=0) == 1
    good = starts.sum(axis=0) >= config.flag_stripes
    runs = [run for run in _runs(cv.dilate(good.astype(np.uint8)[None], np.ones((1, 5), np.uint8))[0] > 0)
            if good[run[0]:run[1]].sum() >= config.flag_columns]
    if not runs:
        return None
    first, last = max(runs, key=lambda run: good[run[0]:run[1]].sum())
    rows = np.flatnonzero(stripes[:, first:last][:, good[first:last]].sum(axis=1) >= 2)
    if not len(rows):
        return None
    return Flag(320 - 0.5 * float(first + last), float(top + rows[-1] - horizon), int(good[first:last].sum()))
