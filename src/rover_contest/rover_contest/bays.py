"""Find the two parking bays and tell which one is free. No ROS in this file.

Both bays are blue and lie to the left of the lane, next to each other along it. The camera finds two
marks: the far end of the blue area, where the light floor begins, and the white divider between the
bays, 53 cm before it. Everything is measured in lane coordinates: along the lane and to the left of
its middle. So the wandering compass does not matter.
"""
from dataclasses import dataclass
from math import cos, sin

import cv2 as cv
import numpy as np

from .geometry import CAMERA_DEPTH_K, CAMERA_X_M, LANE_WIDTH_M

BAY_M = 0.53                    # width of one bay along the lane, with its divider
BAY_NEAR_M, BAY_FAR_M = 0.44, 1.12       # the blue area across the lane, from the middle of the lane
STEP_M = 0.01
ALONG = np.arange(0.20, 1.36, STEP_M)    # part of the lane ahead that is looked at
ACROSS = np.arange(0.47, 0.86, 0.02)     # ... and the strip to the left of it


@dataclass(frozen=True)
class BayConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    bay_hue_min: int = 96
    bay_hue_max: int = 116
    bay_s_min: int = 90
    bay_v_min: int = 80


def _look_beside(bgr, lane, horizon, px_per_m_at_1m, config):
    """Share of blue and of light floor beside the lane, for every step of ALONG. NaN: not visible."""
    s, a = np.meshgrid(ALONG, ACROSS, indexing='ij')
    x, y = lane.to_robot(s, a)
    depth = x - CAMERA_X_M
    ok = depth > 0.15
    depth = np.where(ok, depth, 1.0)
    row, col = np.rint(horizon + CAMERA_DEPTH_K / depth).astype(int), np.rint(320 - y * px_per_m_at_1m / depth).astype(int)
    ok &= (row >= 0) & (row < 480) & (col >= 0) & (col < 640)
    pixels = bgr[np.where(ok, row, 0), np.where(ok, col, 0)]
    h, sat, v = cv.split(cv.cvtColor(pixels, cv.COLOR_BGR2HSV))
    blue = (h >= config.bay_hue_min) & (h <= config.bay_hue_max) & (sat >= config.bay_s_min) & (v >= config.bay_v_min)
    light = (sat < 70) & (v > 130)
    count = ok.sum(axis=1)
    with np.errstate(invalid='ignore', divide='ignore'):
        shares = [np.where(count >= 4, (mask & ok).sum(axis=1) / count, np.nan) for mask in (blue, light)]
    return shares


def find_bay_marks(bgr, lane, horizon, px_per_m_at_1m, config=BayConfig()):
    """Return (far end of the bays, divider) along the lane from the axle; None for what is not seen."""
    if bgr.shape[:2] != (480, 640) or lane is None:
        return None, None
    blue, light = _look_beside(bgr, lane, horizon, px_per_m_at_1m, config)
    end = divider = None
    best = 0.7
    for i in range(12, len(ALONG) - 12):
        before, behind = blue[i - 12:i - 2], light[i + 3:i + 12]
        if not (np.isfinite(before).all() and np.isfinite(behind).all()):
            continue
        contrast = min(before.mean(), behind.mean())
        if contrast > best:
            best, end = contrast, float(ALONG[i])
        # The divider: light for 2 to 6 cm, blue on both sides.
    white = np.nan_to_num(light) > 0.5
    edges = np.flatnonzero(np.diff(np.concatenate(([0], white.astype(np.int8), [0])))).reshape(-1, 2)
    for start, stop in edges:
        around = np.concatenate((blue[max(0, start - 8):max(0, start - 1)], blue[stop + 1:stop + 8]))
        if stop - start <= 7 and start >= 8 and len(around) >= 13 and np.nan_to_num(around).mean() > 0.7:
            divider = float(ALONG[start] + ALONG[min(stop, len(ALONG)) - 1]) / 2
    return end, divider


def find_bay_centre(bgr, horizon, px_per_m_at_1m, config=BayConfig()):
    """The robot looks into a bay. Return a point (x ahead of the axle, y to the left) on the middle line
    of the blue area in front of it, or None. Blue between two borders one bay apart, nothing else."""
    if bgr.shape[:2] != (480, 640):
        return None
    depth = np.arange(0.18, 0.56, STEP_M)
    left = np.arange(0.40, -0.401, -STEP_M)
    row = np.rint(horizon + CAMERA_DEPTH_K / depth).astype(int)[:, None]
    col = np.rint(320 - left * px_per_m_at_1m / depth[:, None]).astype(int)
    ok = (row < 480) & (col >= 0) & (col < 640)
    h, s, v = cv.split(cv.cvtColor(bgr[np.where(ok, row, 0), np.where(ok, col, 0)], cv.COLOR_BGR2HSV))
    blue = ok & (h >= config.bay_hue_min) & (h <= config.bay_hue_max) & (s >= config.bay_s_min) & (v >= config.bay_v_min)
    blue = cv.medianBlur(blue.astype(np.uint8), 3)      # single wrong pixels must not cut the blue in two
    middles = []
    for i in range(len(depth)):
        edges = np.flatnonzero(np.diff(np.concatenate(([0], blue[i].astype(np.int8), [0])))).reshape(-1, 2)
        for start, stop in edges:
            # Both borders must really be in the picture, and one bay apart (50 cm of blue).
            if 0.43 <= (stop - start) * STEP_M <= 0.58 and start > 0 and stop < len(left) and ok[i, start - 1] and ok[i, stop]:
                middles.append((CAMERA_X_M + depth[i], 0.5 * (left[start] + left[stop - 1])))
    if len(middles) < 6:
        return None
    x, y = np.array(middles).T
    return (float(np.median(x)), float(np.median(y))) if np.ptp(y) < 0.15 else None
