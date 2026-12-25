"""Find the lit green lamp of the start traffic light in a camera frame.

Works in plain image pixels. Unlike perception.Camera.traffic_light() it needs no
camera calibration, odometry or Gazebo world coordinates.
"""
from dataclasses import dataclass

import cv2 as cv
import numpy as np


@dataclass(frozen=True)
class LightConfig:
    """Pixel values are for a 640x480 frame and are scaled to the actual size."""

    light_x_min: int = 0
    light_x_max: int = 640
    light_y_min: int = 140
    light_y_max: int = 255
    light_h_min: int = 60
    light_h_max: int = 88
    light_s_min: int = 150
    light_v_min: int = 110
    light_blob_min_px: int = 40
    light_blob_max_px: int = 400

    def __post_init__(self):
        if not (
            0 <= self.light_x_min < self.light_x_max <= 640
            and 0 <= self.light_y_min < self.light_y_max <= 480
            and 0 <= self.light_h_min < self.light_h_max <= 179
            and 0 <= self.light_s_min <= 255
            and 0 <= self.light_v_min <= 255
            and 0 < self.light_blob_min_px < self.light_blob_max_px
        ):
            raise ValueError('Invalid traffic light region, HSV thresholds or blob size')


@dataclass(frozen=True)
class LightDetection:
    # 'green', or why not: 'no_green', 'too_small', 'too_big', 'outside_region'.
    # 'off' means the light is not being watched.
    state: str = 'off'
    blob: tuple | None = None  # (x, y, area) of the blob behind that verdict, 640x480 pixels

    @property
    def green(self):
        return self.state == 'green'


def find_green_light(bgr: np.ndarray, cfg: LightConfig) -> LightDetection:
    """Look for one green blob of lamp size whose centre is inside the region.

    Blobs are measured on the whole frame: a large green object that only pokes into the
    region keeps its full size and is rejected, rather than being cropped to lamp size.
    """
    h, w = bgr.shape[:2]
    scale_x, scale_y = 640.0 / w, 480.0 / h
    mask = cv.inRange(
        cv.cvtColor(bgr, cv.COLOR_BGR2HSV),
        (cfg.light_h_min, cfg.light_s_min, cfg.light_v_min),
        (cfg.light_h_max, 255, 255),
    )
    count, _, stats, centers = cv.connectedComponentsWithStats(mask, connectivity=8)

    best = {}  # verdict -> largest blob with that verdict
    for i in range(1, count):  # 0 is the background
        x, y = centers[i][0] * scale_x, centers[i][1] * scale_y
        area = stats[i][cv.CC_STAT_AREA] * scale_x * scale_y
        inside = (cfg.light_x_min <= x <= cfg.light_x_max
                  and cfg.light_y_min <= y <= cfg.light_y_max)
        if area < cfg.light_blob_min_px:
            verdict = 'too_small' if inside else None
        elif not inside:
            verdict = 'outside_region'
        else:
            verdict = 'green' if area <= cfg.light_blob_max_px else 'too_big'
        if verdict and (verdict not in best or area > best[verdict][2]):
            best[verdict] = (round(x), round(y), round(area))

    for verdict in ('green', 'too_big', 'too_small', 'outside_region'):
        if verdict in best:
            return LightDetection(verdict, best[verdict])
    return LightDetection('no_green')
