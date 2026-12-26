"""Camera-based lane follower (OpenCV HSV + blue road boundary) with LiDAR stop.

Publishes geometry_msgs/TwistStamped to /cmd_vel without depending on Pixhawk
LOCAL_POSITION_NED odometry. Intended for real-robot lane keeping via mavlink_bridge.
"""
import json
from collections import deque
from dataclasses import dataclass, field
from math import atan2, isfinite
from time import monotonic

import cv2 as cv
import numpy as np

from .bays import BayConfig, find_bay_centre, find_bay_marks
from .block_gap import BlockConfig, BlockPilot, fit_lane, free_way, something_ahead
from .brake_zone import BrakeConfig, BrakeStop, last_bar
from .checkpoint_course import CheckpointConfig, CheckpointCourse
from .geometry import CAMERA_DEPTH_K, CAMERA_X_M, LANE_WIDTH_M, WHEEL_HALF_M
from .gate import FinishConfig, FinishLine, GateConfig, GateStop
from .line_guard import GuardConfig, safe_turn
from .marks import MarkConfig, find_finish, find_flag, find_stop_line, px_per_m, view_from_above
from .perception import blocked, scan_points
from .parking import ParkConfig, Parking
from .stopping import StopConfig, speed_to_stop
from .track import clamp, local_points, world_points
from .traffic_light import LightConfig, LightDetection, find_green_light


@dataclass
class LaneDetection:
    valid: bool
    error: float  # >0: lane center is left of image center (steer left, +angular.z)
    center_x: float | None
    rows_used: int
    both_edges_rows: int
    samples: list  # list of (y, left_x, right_x, mid_x, has_yellow, has_white)


class LaneDetector:
    """Detect lane center from dark-blue road surface + yellow/white inner tape edges."""

    def __init__(
        self,
        roi_y_start: int = 278,
        roi_y_end: int = 318,
        roi_y_step: int = 10,
        road_h_min: int = 72,
        road_h_max: int = 135,
        road_s_min: int = 45,
        road_v_min: int = 15,
        road_v_max: int = 220,
        road_b_minus_r: int = 18,
        yellow_h_min: int = 8,
        yellow_h_max: int = 30,
        yellow_s_min: int = 60,
        yellow_v_min: int = 100,
        white_s_max: int = 58,
        white_v_min: int = 155,
        white_min_dv: int = 30,
        min_road_run_px: int = 60,
        edge_search_px: int = 30,
        max_gap_px: int = 220,
        target_offset_px: float = 0.0,
        yellow_r_minus_b: int = 45,
        lane_width_k: float = 7.131,
        lane_width_y0: float = 245.4,
        use_width_prior: bool = True,
    ) -> None:
        self.roi_y_start = int(roi_y_start)
        self.roi_y_end = int(roi_y_end)
        self.roi_y_step = max(2, int(roi_y_step))
        self.road_h_min = int(road_h_min)
        self.road_h_max = int(road_h_max)
        self.road_s_min = int(road_s_min)
        self.road_v_min = int(road_v_min)
        self.road_v_max = int(road_v_max)
        self.road_b_minus_r = int(road_b_minus_r)
        self.yellow_h_min = int(yellow_h_min)
        self.yellow_h_max = int(yellow_h_max)
        self.yellow_s_min = int(yellow_s_min)
        self.yellow_v_min = int(yellow_v_min)
        self.white_s_max = int(white_s_max)
        self.white_v_min = int(white_v_min)
        self.white_min_dv = int(white_min_dv)
        self.min_road_run_px = int(min_road_run_px)
        self.edge_search_px = int(edge_search_px)
        self.max_gap_px = int(max_gap_px)
        self.target_offset_px = float(target_offset_px)
        self.yellow_r_minus_b = int(yellow_r_minus_b)
        self.lane_width_k = float(lane_width_k)
        self.lane_width_y0 = float(lane_width_y0)
        self.use_width_prior = bool(use_width_prior)

    def line_masks(self, bgr: np.ndarray, hsv: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return boolean masks of yellow tape and of bright neutral (white tape, light floor)."""
        ch_h, ch_s, ch_v = cv.split(hsv)
        rb = bgr[:, :, 2].astype(np.int16) - bgr[:, :, 0].astype(np.int16)
        yellow = (
            (ch_h >= self.yellow_h_min) & (ch_h <= self.yellow_h_max)
            & (ch_s >= self.yellow_s_min) & (ch_v >= self.yellow_v_min)
            & (rb >= self.yellow_r_minus_b)
        )
        white = (
            (ch_s <= self.white_s_max) & (ch_v >= self.white_v_min)
            & (rb <= 55) & (rb >= -30)
            & ~yellow
        )
        return yellow, white

    def expected_width_px(self, y: int, image_h: int) -> float:
        """Lane width in pixels at image row y: width = k * (y - y0).

        k and y0 were fitted on the recorded `hand_walk` lap (tools/auto_tune_lane.py)
        and must be re-fitted if the camera is moved or re-tilted.
        """
        y_norm = y * (480.0 / max(1, image_h))
        return float(clamp(self.lane_width_k * (y_norm - self.lane_width_y0), 120.0, 620.0))

    def masks(self, bgr: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return road, yellow and white uint8 (0/255) masks for the supplied BGR region."""
        roi_hsv = cv.cvtColor(bgr, cv.COLOR_BGR2HSV)
        ch_h, ch_s, ch_v = cv.split(roi_hsv)
        ch_b, _ch_g, ch_r = cv.split(bgr)
        rb = ch_r.astype(np.int16) - ch_b.astype(np.int16)
        road = (
            (ch_h >= self.road_h_min) & (ch_h <= self.road_h_max)
            & (ch_s >= self.road_s_min)
            & (ch_v >= self.road_v_min) & (ch_v <= self.road_v_max)
            & ((-rb) >= self.road_b_minus_r)
        ).astype(np.uint8) * 255
        road = cv.morphologyEx(road, cv.MORPH_OPEN, cv.getStructuringElement(cv.MORPH_RECT, (9, 3)))
        yellow, white = self.line_masks(bgr, roi_hsv)
        return road, yellow.astype(np.uint8) * 255, white.astype(np.uint8) * 255

    def detect(self, bgr: np.ndarray, prev_center_x: float | None = None,
               width_scale: float = 1.0) -> LaneDetection:
        """Find the lane centre. width_scale is the learned lane width / 65 cm; it is only
        used to guess the centre when a single line is visible."""
        h, w = bgr.shape[:2]
        y0 = max(0, min(h - 1, self.roi_y_start))
        y1 = max(y0 + 1, min(h, self.roi_y_end + 1))

        # Only the rows that are used below are converted: same answer, much less work.
        ys = range(y0, y1, self.roi_y_step)
        roi_bgr = np.ascontiguousarray(bgr[y0:y1:self.roi_y_step])
        roi_hsv = cv.cvtColor(roi_bgr, cv.COLOR_BGR2HSV)
        v_channel = roi_hsv[:, :, 2].astype(np.int16)
        yellow, bright_neutral = self.line_masks(roi_bgr, roi_hsv)
        is_road = ~bright_neutral & ~yellow

        samples = []
        weighted_sum = 0.0
        total_weight = 0.0
        both_edges_rows = 0
        ref_x = (0.5 * w + self.target_offset_px) if prev_center_x is None else float(prev_center_x)

        for ry, y in enumerate(ys):
            exp_w = self.expected_width_px(y, h)
            road_row = is_road[ry]
            bn_row = bright_neutral[ry]

            # Left yellow tape: compact run (2..45 px) in left 72% with road pixels immediately to its right
            # (keeps tracking sharp right turns while rejecting wide horizontal yellow braking bars).
            y_xs = np.flatnonzero(yellow[ry, :int(w * 0.72)])
            left_x = None
            if len(y_xs) >= 2:
                splits = np.where(np.diff(y_xs) > 4)[0] + 1
                for run in reversed(np.split(y_xs, splits)):
                    if 2 <= len(run) <= 45:
                        rx_end = int(run[-1])
                        if np.count_nonzero(road_row[rx_end + 1:min(w, rx_end + 16)]) >= 4:
                            left_x = rx_end
                            break

            # Right white tape: FIRST (innermost) crisp road -> white jump inside the expected window.
            # Using near[0] instead of argmin stops the edge from jumping past the thin black border
            # onto the gray outside floor or barrier base; min_dv rejects soft lamp glare inside the lane.
            if left_x is not None:
                frac = MIN_WIDTH_FRAC if self.use_width_prior else 0.75
                r_start = max(int(left_x + frac * exp_w), int(w * 0.48))
            else:
                r_start = int(w * 0.35)
            r_start = min(r_start, max(6, w - 8))
            xs = np.arange(max(6, r_start), w - 5)
            right_x = None
            if len(xs):
                csum = np.concatenate(([0], np.cumsum(bn_row, dtype=np.int32)))
                v_row = v_channel[ry]
                jump = (v_row[xs + 1] - v_row[xs - 6]) >= self.white_min_dv
                cand = xs[road_row[xs - 1] & ((csum[xs + 5] - csum[xs]) >= 3) & jump]
                if len(cand):
                    if self.use_width_prior and left_x is not None:
                        near = cand[(cand >= left_x + MIN_WIDTH_FRAC * exp_w) & (cand <= left_x + 1.85 * exp_w)]
                        if len(near):
                            right_x = int(near[0])
                    else:
                        right_x = int(cand[0])

            half_w = 0.5 * exp_w * width_scale
            has_yellow = left_x is not None
            has_white = right_x is not None
            if has_yellow and has_white:
                width = right_x - left_x
                if MIN_WIDTH_FRAC * exp_w <= width <= 1.85 * exp_w:
                    mid = 0.5 * (left_x + right_x)
                    weight = 2.0
                    both_edges_rows += 1
                else:
                    mid_y = left_x + half_w
                    mid_w = right_x - half_w
                    mid = mid_y if abs(mid_y - ref_x) <= abs(mid_w - ref_x) else mid_w
                    weight = 1.0
            elif has_yellow:
                mid = left_x + half_w
                weight = 1.0
            elif has_white:
                mid = right_x - half_w
                weight = 1.0
            else:
                continue

            # Reject physically impossible off-screen centers (e.g. glare/adjacent-lane jumps)
            if not (0.05 * w <= mid <= 0.95 * w):
                continue

            # Emphasize farther (lookahead) rows gently so 90° turns are detected earlier without oscillation
            lookahead_bonus = 1.75 - 0.75 * ((y - y0) / max(1, y1 - y0))
            w_row = weight * lookahead_bonus
            weighted_sum += mid * w_row
            total_weight += w_row
            samples.append((y, left_x, right_x, mid, has_yellow, has_white))

        if total_weight <= 0.0:
            return LaneDetection(False, 0.0, None, 0, 0, samples)

        center_x = weighted_sum / total_weight
        target_x = 0.5 * w + self.target_offset_px
        # Positive error => lane center is to the LEFT of target => steer LEFT (+angular.z)
        error = float(clamp((target_x - center_x) / (0.5 * w), -1.0, 1.0))
        return LaneDetection(True, error, float(center_x), len(samples), both_edges_rows, samples)

    def annotate(self, bgr: np.ndarray, det: LaneDetection) -> np.ndarray:
        vis = bgr.copy()
        h, w = vis.shape[:2]
        cx = int(round(0.5 * w + self.target_offset_px))
        cv.rectangle(vis, (0, self.roi_y_start), (w - 1, self.roi_y_end), (255, 180, 0), 1)
        cv.line(vis, (cx, self.roi_y_start - 10), (cx, self.roi_y_end + 10), (0, 0, 255), 1)
        for y, lx, rx, mid, has_y, has_w in det.samples:
            if lx is not None:
                cv.circle(vis, (lx, y), 3, (0, 255, 255) if has_y else (0, 165, 255), -1)
            if rx is not None:
                cv.circle(vis, (rx, y), 3, (255, 255, 255) if has_w else (180, 180, 180), -1)
            cv.circle(vis, (int(round(mid)), y), 4, (0, 255, 0), -1)
        text = f'valid={det.valid} err={det.error:+.3f} rows={det.rows_used} both={det.both_edges_rows}'
        cv.putText(vis, text, (10, 24), cv.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if det.valid else (0, 0, 255), 2)
        return vis


# --- Looking further and nearer than the lane-centre rows ------------------------------------

# LANE_WIDTH_M (0.65) is the lane width that LaneDetector.expected_width_px was fitted on.
MIN_WIDTH_FRAC = 0.55        # narrowest believable lane: 40 cm of 65 cm is 0.62


@dataclass(frozen=True)
class LaneConfig:
    """Details of lane keeping that can be tuned. The values used on the robot are in
    config/settings.yaml, where each one is explained."""
    guard_ahead_m: float = 0.42
    line_memory_s: float = 3.0
    line_memory_m: float = 0.60
    line_flicker_s: float = 0.30
    false_lane_jump_px: float = 155.0
    false_lane_stop_s: float = 0.5
    false_lane_accept_s: float = 1.5
    bend_near_m: float = 0.55
    speed_up_per_s: float = 0.20
    horizon_max_shift: float = 15.0


GUARD_AHEAD_M = LaneConfig.guard_ahead_m
GUARD_BEHIND_M = -0.12       # the guard watches lines until they are safely behind the wheels
LINES_AHEAD_M = 0.95         # BlockPilot looks for the lines up to here


@dataclass
class RoadView:
    """What one camera frame says about the ground, in metres in base_link (x ahead, y left)."""
    yellow: np.ndarray    # points (x, y) on the inner edge of the yellow (left) line
    white: np.ndarray     # points (x, y) on the inner edge of the white (right) line
    clear_m: float        # how far the road goes on straight ahead of the camera
    # The same lines up to LINES_AHEAD_M, and (row, left px, right px) where both are visible.
    yellow_far: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    white_far: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    pairs: np.ndarray = field(default_factory=lambda: np.empty((0, 3)))


class RoadScanner:
    """Measure the lines on the ground from 13 cm to 1.2 m ahead of the camera."""

    def __init__(self, detector: LaneDetector, near_m=0.13, far_m=1.20, step_m=0.03,
                 guard_ahead_m=GUARD_AHEAD_M) -> None:
        self.detector, self.guard_ahead_m = detector, guard_ahead_m
        # Rows evenly spaced on the ground. Far away several steps fall on one row, hence unique().
        depth = np.arange(near_m, far_m + 1e-6, step_m)
        rows = np.rint(detector.lane_width_y0 + CAMERA_DEPTH_K / depth).astype(int)
        self.rows = np.unique(rows)[::-1]  # nearest first
        below_horizon = self.rows - detector.lane_width_y0
        self.depth_m = CAMERA_DEPTH_K / below_horizon
        self.limit_m = float(self.depth_m[-1])
        self.px_per_m = detector.lane_width_k / LANE_WIDTH_M * below_horizon

    def scan(self, bgr: np.ndarray) -> RoadView:
        h, w = bgr.shape[:2]
        if (h, w) != (480, 640):  # the ground model is only valid for this picture size
            return RoadView(np.empty((0, 2)), np.empty((0, 2)), self.limit_m)
        strip = np.ascontiguousarray(bgr[self.rows])
        hsv = cv.cvtColor(strip, cv.COLOR_BGR2HSV)
        value = hsv[:, :, 2].astype(np.int16)
        yellow, bright = self.detector.line_masks(strip, hsv)
        road = ~(yellow | bright)
        yellow_pts, white_pts, pairs, corner_pts = [], [], [], []
        corner = None     # tape we are following although it does not pass the edge test, see below
        for i in range(len(self.rows)):
            if CAMERA_X_M + self.depth_m[i] > LINES_AHEAD_M:
                break
            left = self._yellow_edge(i, yellow[i], road[i])
            right = self._white_edge(i, left, bright[i], road[i], value[i])
            left_ok = left is not None and self._is_edge(i, left, -1, yellow[i], bright[i], road)
            right_ok = right is not None and self._is_edge(i, right, 1, bright[i], bright[i], road)
            if left_ok:
                yellow_pts.append(self._to_ground(i, left, w))
                corner = yellow_pts[-1]
            elif corner is not None:
                # The inside of a left bend: behind it the road goes on, like behind a bar. It is
                # still our line if it continues the piece of line in the rows before.
                run = self._joined_run(i, yellow[i], corner, w)
                corner = run[-1] if len(run) else None
                corner_pts.extend(run)
            if right_ok:
                white_pts.append(self._to_ground(i, right, w))
            if left_ok and right_ok:
                pairs.append((self.rows[i], left, right))
        yellow_far, white_far = (drop_lonely(np.array(p).reshape(-1, 2)) for p in (yellow_pts, white_pts))
        near = yellow_far[yellow_far[:, 0] <= self.guard_ahead_m]
        inside = np.array([p for p in corner_pts if p[0] <= self.guard_ahead_m]).reshape(-1, 2)
        return RoadView(
            np.vstack((near, inside)), white_far[white_far[:, 0] <= self.guard_ahead_m],
            self._clear_ahead(road), yellow_far, white_far, np.array(pairs, float).reshape(-1, 3),
        )

    def _joined_run(self, i, yellow, last, w) -> list:
        """Points every 3 cm on the yellow run of this row that starts where the line was one row before."""
        xs = np.flatnonzero(yellow)
        if len(xs) < 2:
            return []
        for run in np.split(xs, np.where(np.diff(xs) > 4)[0] + 1):
            left, right = self._to_ground(i, run[0], w), self._to_ground(i, run[-1], w)
            if right[1] - 0.05 <= last[1] <= left[1] + 0.05 and left[1] - right[1] <= 0.25 \
                    and last[0] + 0.10 >= right[0]:
                return [(right[0], y) for y in np.arange(left[1], right[1], -0.03)] + [right]
        return []

    def _to_ground(self, i: int, u: float, w: int) -> tuple[float, float]:
        return CAMERA_X_M + self.depth_m[i], (0.5 * w - u) / self.px_per_m[i]

    def _yellow_edge(self, i, yellow, road):
        """Right end of the rightmost yellow run that is as wide as a tape and has road beside it."""
        xs = np.flatnonzero(yellow)
        if len(xs) < 2:
            return None
        for run in reversed(np.split(xs, np.where(np.diff(xs) > 4)[0] + 1)):
            # The tape is 3 cm wide, crossed at an angle it looks wider. Brake bars are far wider.
            if 2 <= len(run) <= 0.15 * self.px_per_m[i]:
                end = int(run[-1])
                if np.count_nonzero(road[end + 1:end + 16]) >= 4:
                    return end
        return None

    def _white_edge(self, i, left, bright, road, value):
        """First sharp road -> white step, going right from the yellow line or from 20 cm left of us."""
        w = len(bright)
        start = 0.5 * w - 0.20 * self.px_per_m[i] if left is None else left + 0.2 * self.px_per_m[i]
        xs = np.arange(max(6, int(start)), w - 5)
        if not len(xs):
            return None
        csum = np.concatenate(([0], np.cumsum(bright, dtype=np.int32)))
        step = (value[xs + 1] - value[xs - 6]) >= self.detector.white_min_dv
        found = xs[road[xs - 1] & ((csum[xs + 5] - csum[xs]) >= 3) & step]
        return int(found[0]) if len(found) else None

    def _is_edge(self, i, u, outward, tape, bright, road) -> bool:
        """Tell the edge of the lane from a stop line, a brake bar, the bump or the finish squares.
        outward is -1 for the yellow line (the floor is on its left) and +1 for the white one."""
        if outward < 0 and bright[u + 1:u + int(0.20 * self.px_per_m[i])].sum() >= 5:
            return False  # white right next to it: this is the far end of a bar or of the bump
        if self._floor_beside(i, u, outward, tape, bright):
            return True
        on_its_own_side = (u - 0.5 * len(tape)) * outward > 0
        return on_its_own_side and not self._road_behind(road, i, u)

    def _floor_beside(self, i, u, outward, tape, bright) -> bool:
        """True if behind the tape there is a dark strip under 10 cm and then plain light floor."""
        reach = int(0.35 * self.px_per_m[i])
        tape, bright = (tape[u + 1:u + reach], bright[u + 1:u + reach]) if outward > 0 else (
            tape[max(0, u - reach):u][::-1], bright[max(0, u - reach):u][::-1])
        if not len(tape) or tape.all():
            return False
        strip = int(np.argmin(tape))  # the first pixel behind the tape
        floor = np.flatnonzero(bright[strip:])
        if not len(floor) or floor[0] >= 0.10 * self.px_per_m[i]:
            return False
        patch = bright[strip + floor[0]:][:int(0.10 * self.px_per_m[i])]
        return len(patch) >= 10 and patch.mean() >= 0.8

    def _road_behind(self, road, i, u) -> bool:
        """True if there is at least 12 cm of road farther away in the same picture column."""
        behind = (self.depth_m > self.depth_m[i]) & (self.depth_m <= self.depth_m[i] + 0.25)
        longest, start = 0.0, None
        for depth, is_road in zip(self.depth_m[behind], road[behind, u]):
            start = (depth if start is None else start) if is_road else None
            if start is not None:
                longest = max(longest, depth - start)
        return longest >= 0.12

    def _clear_ahead(self, road) -> float:
        """Distance to the end of the road straight ahead; the lane's outer line in a bend.

        Gaps shorter than 10 cm (tape across the road, brake bars, the bump) do not count.
        """
        w = road.shape[1]
        ahead = road[:, w // 2 - 12:w // 2 + 12].mean(axis=1) >= 0.5
        last_road = self.depth_m[0]
        for depth, is_road in zip(self.depth_m, ahead):
            if is_road:
                last_road = depth
            elif depth - last_road >= 0.10:
                return float(last_road)
        return float(last_road)


class HorizonFinder:
    """Measure the camera tilt while the robot waits at the start line.

    The horizon was at picture row 245 on 2026-12-21, but at 253 in run_20261225_152319: the camera
    gets tilted a little when the robot is handled. That makes a line 0.5 m ahead look 15% closer.
    On the start straight the lane is known to be 65 cm wide, so the horizon follows from its
    width in the picture: width = k * (row - horizon).
    """

    def __init__(self, detector: LaneDetector, max_shift: float = LaneConfig.horizon_max_shift) -> None:
        self.max_shift = max_shift   # rows; a bigger change is a mistake and is not used
        self.k, self.normal = detector.lane_width_k, detector.lane_width_y0
        self.values: deque = deque(maxlen=30)

    def add(self, pairs: np.ndarray) -> float | None:
        """Give the rows of one picture where both lines are visible; returns the horizon once it is sure."""
        if len(pairs) < 6:
            return None
        rows = pairs[:, 0] - (pairs[:, 2] - pairs[:, 1]) / self.k
        if np.ptp(rows) > 5.0 or abs(np.median(rows) - self.normal) > self.max_shift:
            return None
        self.values.append(float(np.median(rows)))
        if len(self.values) < 10 or np.ptp(self.values) > 3.0:
            return None
        return float(np.median(self.values))


def drop_lonely(points: np.ndarray, reach_m: float = 0.10) -> np.ndarray:
    """Keep only points with a neighbour in the next row: a line is continuous, glare is not."""
    if len(points) < 2:
        return np.empty((0, 2))
    close = np.hypot(*np.diff(points, axis=0).T) <= reach_m
    return points[np.concatenate(([False], close)) | np.concatenate((close, [False]))]


def hide_blocks(points: np.ndarray, scan: np.ndarray) -> np.ndarray:
    """Drop line points where the lidar sees an object in front of them: a white or orange
    block has the colour of a line, but steering around blocks is the avoidance's job."""
    if not len(points) or not len(scan):
        return points
    near = scan[(scan[:, 0] > CAMERA_X_M) & (np.hypot(scan[:, 0], scan[:, 1]) < 0.80)]
    if not len(near):
        return points
    cam = np.array([CAMERA_X_M, 0.0])
    line, things = points - cam, near - cam
    d_angle = np.arctan2(line[:, 1], line[:, 0])[:, None] - np.arctan2(things[:, 1], things[:, 0])[None]
    farther = np.hypot(*line.T)[:, None] > np.hypot(*things.T)[None] - 0.08
    return points[~np.any((np.abs(d_angle) < 0.12) & farther, axis=1)]


class LineMemory:
    """Remember where a line was after it left the picture, until the wheels have passed it.

    Points are kept in the frame of ShortRangePose. Odometry drifts, so nothing is trusted for long, and a
    spot the camera can see right now is always taken from the camera instead.
    """

    def __init__(self, config: LaneConfig = LaneConfig()) -> None:
        self.max_age_s, self.max_travel_m = config.line_memory_s, config.line_memory_m
        self.flicker_s = config.line_flicker_s
        self.clear()

    def clear(self) -> None:
        self.points = np.empty((0, 4))  # odom x, odom y, time, travelled distance when seen
        self.travelled = 0.0
        self.pose = None

    def update(self, seen: np.ndarray, pose, now: float) -> np.ndarray:
        """Add the points seen now; return the seen and the still remembered ones in base_link."""
        if pose is None:  # no odometry: use only what the camera sees
            self.clear()
            return seen
        if self.pose is not None:
            step = float(np.hypot(pose[0] - self.pose[0], pose[1] - self.pose[1]))
            if step > 0.40:  # the position estimate jumped, old points are now meaningless
                self.clear()
            else:
                self.travelled += step
        self.pose = pose
        kept = self.points[(now - self.points[:, 2] <= self.max_age_s)
                           & (self.travelled - self.points[:, 3] <= self.max_travel_m)]
        local = local_points(kept[:, :2], pose)
        # A spot in the picture is taken from the camera, but one bad frame must not erase the line.
        fresh = now - kept[:, 2] <= self.flicker_s
        hidden = (local[:, 0] > GUARD_BEHIND_M) & (fresh | ~in_picture(local))
        kept, local = kept[hidden], local[hidden]
        stamps = np.tile([now, self.travelled], (len(seen), 1))
        self.points = np.vstack((kept, np.hstack((world_points(seen, pose), stamps))))
        return np.vstack((local, seen))


class ShortRangePose:
    """Position and heading added up from wheel speed and gyro turn rate.

    The heading in /odom sometimes moves while the robot stands still (32 degrees in 30 s in
    run_20261225_152319, while the gyro said it was not turning). Adding up the gyro is better
    for the few seconds LineMemory needs, but it drifts too: do not use it for longer.

    The gyro reads about 0.014 rad/s at rest (8 degrees in 10 s), so that is learned and subtracted
    while the wheels stand still."""

    def __init__(self) -> None:
        self.pose = (0.0, 0.0, 0.0)
        self.time: float | None = None
        self.gyro_rest = 0.0

    def update(self, v: float, w: float, now: float) -> None:
        dt = 0.0 if self.time is None else min(max(now - self.time, 0.0), 0.3)
        self.time = now
        if abs(v) < 0.005 and abs(w) < 0.06:
            self.gyro_rest += min(1.0, dt / 2.0) * (w - self.gyro_rest)
        w -= self.gyro_rest
        x, y, yaw = self.pose
        middle = yaw + 0.5 * w * dt
        self.pose = (x + v * dt * float(np.cos(middle)), y + v * dt * float(np.sin(middle)), yaw + w * dt)


def in_picture(points: np.ndarray) -> np.ndarray:
    """Which ground points RoadScanner can see now: at least 13 cm ahead and inside the frame.

    The half-width of the picture on the ground is 320 px / px_per_m, which works out as
    a fixed fraction of the distance. At the border of the picture the floor behind the tape is cut off
    and the tape cannot be recognised, so the last 6 cm do not count as visible."""
    ahead = points[:, 0] - CAMERA_X_M
    half_width = 320.0 * LANE_WIDTH_M / (7.131 * CAMERA_DEPTH_K) * ahead
    return (ahead > 0.13) & (np.abs(points[:, 1]) < half_width - 0.06)


def line_crossed(yellow: np.ndarray, white: np.ndarray) -> bool:
    """True if a line runs under the robot on the wrong side of its centre: we left the lane.
    The yellow line must always be on our left and the white one on our right."""
    def wrong(points, side):
        under = (points[:, 0] > GUARD_BEHIND_M) & (points[:, 0] < 0.10)
        return np.count_nonzero(under & (side * points[:, 1] < -0.03)) >= 3
    return bool(wrong(yellow, 1.0) or wrong(white, -1.0))


def bend_speed(clear_m: float, limit_m: float, bend_linear: float, max_linear: float,
               near_m: float = LaneConfig.bend_near_m) -> float:
    """Speed for the bend ahead. The outer line crosses our way closer in a sharper bend:
    about 0.55 m for the 36 cm zigzag arcs, and it is out of sight on a straight."""
    share = (clear_m - near_m) / max(0.05, 0.85 * limit_m - near_m)
    return float(max_linear - (max_linear - min(bend_linear, max_linear)) * (1.0 - clamp(share, 0.0, 1.0)))


def ease_speed(target: float, current: float, dt: float, gain_per_s: float = LaneConfig.speed_up_per_s) -> float:
    """Slow down at once, speed up gradually: one frame looking past a bend must not cause a dash."""
    return min(target, current + gain_per_s * dt)


class OffLaneCheck:
    """Decide that we have really left the lane, and when we are back in it."""

    def __init__(self) -> None:
        self.off_lane = False
        self.crossed_frames = 0
        self.back_since: float | None = None

    def update(self, crossed: bool, both_rows: int, now: float) -> bool:
        self.crossed_frames = self.crossed_frames + 1 if crossed else 0
        if self.crossed_frames >= 3:
            self.off_lane = True
        # Both lines on their proper sides for a second: we are in a lane again.
        if crossed or both_rows < 3:
            self.back_since = None
        elif self.back_since is None:
            self.back_since = now
        elif now - self.back_since >= 1.0:
            self.off_lane = False
        return self.off_lane


class LaneTracker:
    """Smooth the lane centre, learn the lane width, and refuse a lane that jumps sideways."""

    def __init__(self, config: LaneConfig = LaneConfig()) -> None:
        self.config = config
        self.center_x: float | None = None
        self.valid_mono: float | None = None  # last accepted lane
        self.seen_mono: float | None = None   # last lane of any kind
        self.measured_width = 1.0             # lane width / 65 cm, averaged over frames
        self.width_mono: float | None = None
        self.jump_mono: float | None = None   # since when we see only jumped lanes
        self.steady_mono = 0.0                # since when the jumped lane stays in one place
        self.jump_x = 0.0

    @property
    def width_scale(self) -> float:
        """Width to assume when one line is visible. Changed only for a clearly narrow lane
        (zigzag 0.77, gate 0.62): on the wide lane a smaller guess would weaken the turn in bends."""
        return self.measured_width if self.measured_width < 0.80 else 1.0

    @property
    def suspicious(self) -> bool:
        return self.jump_mono is not None

    def must_stop(self, now: float) -> bool:
        return self.jump_mono is not None and now - self.jump_mono >= self.config.false_lane_stop_s

    def update(self, det: LaneDetection, now: float, detector: LaneDetector, image_w: int = 640) -> LaneDetection:
        self._learn_width(det, now, detector)
        if not det.valid or det.center_x is None:
            return det
        half = 0.5 * image_w
        target = half + detector.target_offset_px
        if self._is_false_lane(det, now):
            # Keep steering to where the lane was, not to where it seems to have jumped.
            old_error = float(clamp((target - self.center_x) / half, -1.0, 1.0))
            return LaneDetection(False, old_error, self.center_x, det.rows_used, 0, det.samples)
        fresh = self.valid_mono is not None and now - self.valid_mono <= 0.20
        if fresh and self.center_x is not None:
            self.center_x = 0.65 * det.center_x + 0.35 * self.center_x
        else:
            self.center_x = det.center_x
        self.valid_mono = now
        error = float(clamp((target - self.center_x) / half, -1.0, 1.0))
        return LaneDetection(True, error, float(self.center_x), det.rows_used, det.both_edges_rows, det.samples)

    def _is_false_lane(self, det: LaneDetection, now: float) -> bool:
        """A lane cannot jump sideways between two frames. Two visible lines prove the new place."""
        no_history = self.center_x is None or self.seen_mono is None or now - self.seen_mono > 0.5
        self.seen_mono = now
        if no_history or det.both_edges_rows >= 2 or abs(det.center_x - self.center_x) <= self.config.false_lane_jump_px:
            self.jump_mono = None
            return False
        if self.jump_mono is None:
            self.jump_mono = self.steady_mono = now
            self.jump_x = det.center_x
        elif abs(det.center_x - self.jump_x) > 60.0:
            self.steady_mono = now  # the picture still changes: start counting again
            self.jump_x = det.center_x
        if now - self.steady_mono >= self.config.false_lane_accept_s:
            self.jump_mono = None
            return False
        return True

    def _learn_width(self, det: LaneDetection, now: float, detector: LaneDetector) -> None:
        ratios = [(right - left) / detector.expected_width_px(y, 480)
                  for y, left, right, _mid, _y, _w in det.samples if left is not None and right is not None]
        # In a bend the rows disagree, because the lines are not parallel in the picture: skip those.
        if len(ratios) >= 3 and max(ratios) - min(ratios) <= 0.12:
            self.measured_width += 0.3 * (float(clamp(np.median(ratios), 0.60, 1.0)) - self.measured_width)
            self.width_mono = now
        elif self.width_mono is not None and now - self.width_mono > 2.0:
            self.measured_width += 0.05 * (1.0 - self.measured_width)  # forget slowly


def detect_brake_zone(detector: LaneDetector, bgr: np.ndarray, min_frac: float = 0.20) -> tuple[bool, float]:
    """Return (is_brake_zone, yellow_fraction) for the lower-center band ahead of the bumper."""
    h, w = bgr.shape[:2]
    y0 = int(round(h * (320.0 / 480.0)))
    y1 = int(round(h * (420.0 / 480.0)))
    x0 = int(round(w * (140.0 / 640.0)))
    x1 = int(round(w * (500.0 / 640.0)))
    band = bgr[y0:y1, x0:x1]
    if band.size == 0:
        return False, 0.0
    _, ymask, _ = detector.masks(band)
    frac = float(np.count_nonzero(ymask)) / float(ymask.size)
    return frac >= min_frac, frac


def is_stop_blocked(
    scan: np.ndarray,
    stop_dist_m: float = 0.24,
    min_x: float = 0.05,
    half_width: float = 0.125,
    min_hits: int = 2,
) -> bool:
    """Real-robot forward stop check in base_link frame (LiDAR is at x=-0.130 m).

    Gives generous braking margin compared to simulator perception.blocked() (~0.13 m).
    """
    if scan.size == 0:
        return False
    x, y = scan[:, 0], scan[:, 1]
    swept = (x > min_x) & (x < stop_dist_m) & (np.abs(y) <= half_width)
    return int(np.count_nonzero(swept)) >= min_hits


def target_linear_speed(
    eff_error: float,
    min_linear: float,
    max_linear: float,
    slow_factor: float,
) -> float:
    """Nonlinear (quadratic) speed profile: stays near max_linear on straights/gentle curves,
    slows sharply on tight 90-degree turns."""
    return float(max(min_linear, max_linear * (1.0 - slow_factor * (eff_error * eff_error))))


class PidController:
    """Bounded PID controller with filtered derivative, slew-rate limit, and anti-windup."""

    def __init__(
        self,
        kp: float = 1.25,
        ki: float = 0.0,
        kd: float = 0.14,
        limit: float = 0.45,
        d_alpha: float = 0.25,
        max_dw_per_s: float = 2.5,
    ) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.limit = abs(float(limit))
        self.d_alpha = float(clamp(d_alpha, 0.05, 1.0))
        self.max_dw_per_s = abs(float(max_dw_per_s))
        self._integral = 0.0
        self._prev_error: float | None = None
        self._d_filt = 0.0
        self._prev_out = 0.0

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None
        self._d_filt = 0.0
        self._prev_out = 0.0

    def step(self, error: float, dt: float) -> float:
        dt = float(clamp(dt, 1e-3, 0.5))
        if self._prev_error is None:
            raw_d = 0.0
            self._d_filt = 0.0
        else:
            raw_d = clamp((error - self._prev_error) / dt, -1.5, 1.5)
            self._d_filt = self.d_alpha * raw_d + (1.0 - self.d_alpha) * self._d_filt
        self._prev_error = error

        candidate_i = self._integral + error * dt
        p_term = self.kp * error
        d_term = self.kd * self._d_filt
        unsat = p_term + self.ki * candidate_i + d_term
        out = clamp(unsat, -self.limit, self.limit)

        # Slew-rate limit so a single noisy frame cannot whip the rover off the lane
        if self.max_dw_per_s > 0.0:
            max_step = self.max_dw_per_s * dt
            out = clamp(out, self._prev_out - max_step, self._prev_out + max_step)
        self._prev_out = float(out)

        # Conditional integration (anti-windup)
        if abs(unsat - out) < 1e-9 or (error * unsat < 0.0):
            self._integral = clamp(candidate_i, -1.0, 1.0)
        return float(out)


def main(args=None) -> None:
    import rclpy
    from cv_bridge import CvBridge, CvBridgeError
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    class LaneFollowerNode(Node):
        def __init__(self) -> None:
            super().__init__('lane_follower')

            # The values come from config/settings.yaml. Those here are used only without that file.
            def setting(name, default):
                # Without dynamic typing ROS refuses to start for a 2 where the default is 2.0.
                value = self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value
                return type(default)(value)

            def config(kind):
                return kind(**{name: setting(name, default) for name, default in vars(kind()).items()})

            self.cmd_frame_id = setting('cmd_frame_id', 'base_link')
            self.max_linear = setting('max_linear', 0.26)
            self.start_linear = setting('start_linear', 0.0)
            # max_linear is for straights, bend_linear for the tightest bends.
            self.bend_linear = setting('bend_linear', 0.20)
            self.guard_config = config(GuardConfig)
            # Off by default: a false alarm would end an attempt, a touched line costs one point.
            self.stop_off_lane = setting('stop_off_lane', False)
            self.min_linear = setting('min_linear', 0.04)
            self.max_angular = setting('max_angular', 0.85)
            self.slow_factor = setting('slow_factor', 1.85)
            self.max_sensor_age_s = setting('max_sensor_age_s', 1.5)
            self.lane_lost_timeout_s = setting('lane_lost_timeout_s', 1.0)
            self.avoid_obstacles = setting('avoid_obstacles', True)
            self.avoid_speed_cap = setting('avoid_speed_cap', 0.15)
            self.stop_dist_m = setting('stop_dist_m', 0.20)
            self.stop_half_width_m = setting('stop_half_width_m', 0.115)
            self.obstacle_see_m = setting('obstacle_see_m', 0.60)
            self.obstacle_gap_m = setting('obstacle_gap_m', 0.08)
            self.obstacle_clear_s = setting('obstacle_clear_s', 1.0)
            self.obstacle_time = None
            self.enable_brake_stop = setting('enable_brake_stop', True)
            self.stop_config = config(StopConfig)
            self.brake = BrakeStop(config(BrakeConfig), self.stop_config, self.min_linear, self.max_linear)
            checkpoints = setting('checkpoints', False)
            self.course = None
            if checkpoints:
                self.enable_brake_stop = True
                self.course = CheckpointCourse(config(CheckpointConfig), wait_for_green=setting('wait_for_green', True))
                self.light_config = config(LightConfig)
                self.mark_config = config(MarkConfig)
                self.gate = GateStop(config(GateConfig), self.stop_config, self.min_linear, self.max_linear)
                self.finish = FinishLine(config(FinishConfig))
                self.bay_config = config(BayConfig)
                self.parking = Parking(config(ParkConfig), self.stop_config, self.min_linear, self.max_angular)
            self.light = LightDetection()
            self.sensors_ok = False
            self.control_ok = False
            self.course_pose = (0.0, 0.0, 0.0)
            self.course_velocity = (0.0, 0.0)
            self.odom_mono = None
            self.short_pose = ShortRangePose()
            self.mavlink_mono = None

            self.detector = config(LaneDetector)
            self.lane_config = config(LaneConfig)
            self.block_config = config(BlockConfig)
            self.pid = PidController(
                kp=setting('kp', 1.40),
                ki=setting('ki', 0.0),
                kd=setting('kd', 0.18),
                limit=self.max_angular,
            )

            self.bridge = CvBridge()
            self.scan = np.empty((0, 2))
            self.scan_mono: float | None = None
            self.cam_mono: float | None = None
            self.last_valid_mono: float | None = None
            self.last_ctrl_mono: float | None = None
            self.scanner = RoadScanner(self.detector, guard_ahead_m=self.lane_config.guard_ahead_m)
            self.horizon = HorizonFinder(self.detector, self.lane_config.horizon_max_shift)
            self.pilot = BlockPilot(self.avoid_speed_cap, self.max_angular, self.block_config)
            self.pilot_scan_mono = self.park_scan_mono = None
            self.reset_lane()
            self.last_det = LaneDetection(False, 0.0, None, 0, 0, [])
            self.reset_brake()
            self.last_brake_frac = 0.0
            self.control_enabled = False
            self.last_report = 0.0
            self.last_debug_pub = 0.0

            self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
            self.status_pub = self.create_publisher(String, '/lane/status', 10)
            self.debug_pub = self.create_publisher(Image, '/lane_follower/debug_image', qos_profile_sensor_data)

            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(String, '/mavlink/status', self.on_mavlink_status, 10)
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
            if self.course is not None:
                self.create_service(Trigger, '/checkpoints/go', self.on_go)
            self.create_timer(0.05, self.tick)
            self.get_logger().info(
                f'Lane follower started (ROI={self.detector.roi_y_start}..{self.detector.roi_y_end}, '
                f'v={self.min_linear:.2f}..{self.max_linear:.2f}, max_w={self.max_angular:.2f})'
            )

        def reset_lane(self) -> None:
            """Forget the old lane, for example when the robot was carried to a new place."""
            self.tracker = LaneTracker(self.lane_config)
            self.yellow_memory, self.white_memory = LineMemory(self.lane_config), LineMemory(self.lane_config)
            self.yellow_points = self.white_points = np.empty((0, 2))
            self.off_lane = OffLaneCheck()
            self.clear_m = 0.0
            self.guard_push = 0.0
            self.bend_v = self.bend_linear
            self.pilot.reset()

        def watch_lines(self, bgr: np.ndarray, now: float) -> None:
            """Update what we know about both lines: seen now plus remembered under the robot."""
            view = self.scanner.scan(bgr)
            self.clear_m = view.clear_m
            if not self.control_enabled or (
                    self.course is not None and self.course.state in ('wait_green', 'start_and_brake')):
                self.level_camera(view.pairs)
            odom_fresh = self.odom_mono is not None and now - self.odom_mono < 0.3
            pose = self.short_pose.pose if odom_fresh else None
            scan_fresh = self.scan_mono is not None and now - self.scan_mono < 0.5
            scan = self.scan if scan_fresh else np.empty((0, 2))
            in_brake_zone = self.control_enabled and (
                self.brake.state in ('approach', 'holding')
                or (self.brake.state == 'armed' and self.last_brake_frac >= 0.10)
            )
            if in_brake_zone:
                self.yellow_memory = LineMemory(self.lane_config)
                self.yellow_points = np.empty((0, 2))
            else:
                self.yellow_points = self.yellow_memory.update(hide_blocks(view.yellow, scan), pose, now)
            self.white_points = self.white_memory.update(hide_blocks(view.white, scan), pose, now)
            if pose is not None:
                self.pilot.move(pose)
                self.pilot.see_lines(hide_blocks(view.yellow_far, scan), hide_blocks(view.white_far, scan), now)

        def watch_marks(self, bgr: np.ndarray, now: float) -> None:
            """Look for the bays, the gate and the finish, but only on the part of the lap where they can be."""
            if self.course.watch_bays:
                view = self.scanner.scan(bgr)
                lane = fit_lane(view.yellow_far, view.white_far)
                end, divider = find_bay_marks(
                    bgr, lane, self.detector.lane_width_y0, px_per_m(self.detector), self.bay_config)
                self.parking.see(lane, end, divider, self.short_pose.pose)
            elif self.parking.state == 'enter':
                self.parking.see_bay(find_bay_centre(
                    bgr, self.detector.lane_width_y0, px_per_m(self.detector), self.bay_config), self.short_pose.pose)
            watch_gate, watch_finish = self.course.watch_gate, self.course.watch_finish
            if not (watch_gate or watch_finish):
                return
            above = view_from_above(bgr, self.detector)
            if watch_gate:
                self.gate.look()
                flag = find_flag(bgr, self.detector.lane_width_y0, self.mark_config)
                self.gate.see(now, find_stop_line(above, self.mark_config), flag, self.scan, px_per_m(self.detector))
            if watch_finish:
                self.finish.see(now, find_finish(above, self.mark_config))

        def level_camera(self, pairs: np.ndarray) -> None:
            horizon = self.horizon.add(pairs)
            if horizon is not None and abs(horizon - self.detector.lane_width_y0) > 0.5:
                self.detector.lane_width_y0 = horizon
                self.scanner = RoadScanner(self.detector, guard_ahead_m=self.lane_config.guard_ahead_m)
                self.get_logger().info(f'Camera horizon measured at row {horizon:.1f}')

        def steer_off_lines(self, w: float, avoiding: bool) -> float:
            """The line guard has the last word on steering, also while going round a block:
            touching a line is a sure loss, and a block still ahead stops the robot anyway."""
            v, w_now = self.course_velocity if self.odom_mono is not None else (self.min_linear, w)
            safe = safe_turn(w, self.yellow_points, self.white_points, max(v, self.min_linear), w_now,
                             self.max_angular, self.guard_config, avoiding)
            self.guard_push = (safe - w) / self.max_angular
            return safe

        def reset_brake(self) -> None:
            """Arm the braking-zone stop, or keep it off until the rover really starts."""
            if not self.enable_brake_stop or (
                    self.course is not None and self.course.state not in ('wait_green', 'start_and_brake')):
                self.brake.reset('done')
            elif self.course is not None and self.course.state == 'wait_green':
                self.brake.reset('waiting')
            else:
                self.brake.reset('armed')

        def on_go(self, _req, resp):
            resp.success = False
            if self.course.state != 'wait_green':
                resp.message = f'Not waiting for green, stage is {self.course.state}'
            elif not self.control_ok:
                resp.message = 'Control is not enabled, call /robocar/enable_control first'
            elif not self.sensors_ok:
                resp.message = 'Camera, LiDAR or /odom is stale, see ages_s in /lane/status'
            else:
                self.course.go()
                resp.success = True
                resp.message = 'Manual go: starting without waiting for green'
            self.get_logger().info(resp.message)
            return resp

        def on_mavlink_status(self, msg: String) -> None:
            try:
                enabled = bool(json.loads(msg.data).get('enabled', False))
            except Exception:
                return
            self.mavlink_mono = monotonic()
            if enabled and not self.control_enabled:
                self.reset_lane()
            # Arm braking-zone stop fresh on every start; never consume it while disarmed/disabled!
            if enabled and not self.control_enabled and self.enable_brake_stop:
                if self.course is not None:
                    self.course.reset()
                    self.gate.reset()
                    self.finish.reset()
                    self.parking.reset()
                self.reset_brake()
                self.get_logger().info(f'Control enabled: braking-zone stop {self.brake.state}')
            elif not enabled and self.control_enabled and self.enable_brake_stop:
                self.reset_brake()
            self.control_enabled = enabled

        def on_scan(self, msg: LaserScan) -> None:
            if msg.ranges and msg.angle_increment > 0 and not all(np.isnan(msg.ranges)):
                self.scan = scan_points(msg)
                self.scan_mono = monotonic()

        def on_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
            if not all(isfinite(value) for value in (p.x, p.y, q.x, q.y, q.z, q.w, v, w)):
                return
            norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
            if not 0.99 <= norm <= 1.01:
                return
            yaw = atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            self.course_pose = (p.x, p.y, yaw)
            self.course_velocity = (v, w)
            self.odom_mono = monotonic()
            self.short_pose.update(v, w, self.odom_mono)

        def on_image(self, msg: Image) -> None:
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            except CvBridgeError as exc:
                self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
                return
            now = monotonic()
            self.cam_mono = now
            if self.course is not None:
                watching = self.course.state == 'wait_green'
                self.light = find_green_light(bgr, self.light_config) if watching else LightDetection()
            if self.control_enabled and self.brake.state in ('armed', 'approach'):
                _, self.last_brake_frac = detect_brake_zone(self.detector, bgr)
                bar = None
                if bgr.shape[:2] == (480, 640):
                    hsv = cv.cvtColor(bgr, cv.COLOR_BGR2HSV)
                    bar = last_bar(self.detector.line_masks(bgr, hsv)[0], hsv[:, :, 2], self.detector.lane_width_y0)
                if self.brake.see(self.last_brake_frac, bar):
                    self.get_logger().info(f'Braking zone confirmed (yellow_frac={self.last_brake_frac:.2f}), '
                                           f'stop in {self.brake.remaining_m:.2f} m')
            if self.course is not None and self.control_enabled:
                self.watch_marks(bgr, now)
            det = self.detector.detect(bgr, self.tracker.center_x, self.tracker.width_scale)
            det = self.tracker.update(det, now, self.detector, bgr.shape[1])
            if det.valid:
                self.last_valid_mono = now
            self.watch_lines(bgr, now)
            if self.control_enabled:
                crossed = line_crossed(self.yellow_points, self.white_points)
                self.off_lane.update(crossed, det.both_edges_rows, now)
            self.last_det = det
            if self.debug_pub.get_subscription_count() > 0 and now - self.last_debug_pub >= 0.20:
                vis = self.detector.annotate(bgr, det)
                out = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
                out.header = msg.header
                self.debug_pub.publish(out)
                self.last_debug_pub = now

        def publish_cmd(self, v: float, w: float) -> None:
            out = TwistStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.cmd_frame_id
            backwards_ok = self.course is not None or self.pilot.back_from is not None
            top_linear = max(self.max_linear, self.start_linear)
            minimum = -self.max_linear if backwards_ok else 0.0
            out.twist.linear.x = float(clamp(v, minimum, top_linear))
            out.twist.angular.z = float(clamp(w, -self.max_angular, self.max_angular))
            self.cmd_pub.publish(out)

        def tick(self) -> None:
            now = monotonic()
            cam_age = None if self.cam_mono is None else round(now - self.cam_mono, 3)
            scan_age = None if self.scan_mono is None else round(now - self.scan_mono, 3)
            sensors_ok = (
                cam_age is not None and cam_age < self.max_sensor_age_s
                and scan_age is not None and scan_age < self.max_sensor_age_s
            )
            odom_age = None if self.odom_mono is None else now - self.odom_mono
            control_ok = (
                self.control_enabled and self.mavlink_mono is not None
                and now - self.mavlink_mono < self.max_sensor_age_s
            )

            reason = ''
            v = 0.0
            w = 0.0
            self.guard_push = 0.0
            odom_fresh = odom_age is not None and odom_age < 0.5
            brake_limit = gate_limit = None
            if control_ok:
                was_holding = self.brake.state == 'holding'
                brake_limit = self.brake.step(now, self.course_velocity[0] if odom_fresh else None)
                if was_holding and self.brake.state == 'done':
                    self.get_logger().info('Braking hold complete; resuming lane keeping')

            station_cmd = park_cmd = None
            avoidance = self.avoid_obstacles
            checkpoint_wait = ''
            if self.course is not None:
                checkpoint_scan_ok = len(self.scan) >= 3
                if self.course.requires_odom_to_drive:
                    if not odom_fresh:
                        checkpoint_wait = 'waiting_for_checkpoint_odom'
                    elif not checkpoint_scan_ok:
                        checkpoint_wait = 'waiting_for_checkpoint_scan'
                self.sensors_ok = sensors_ok and odom_fresh and checkpoint_scan_ok
                self.control_ok = control_ok
                if not (self.sensors_ok and control_ok):
                    self.course.invalidate_observations()
                else:
                    stage, missed = self.course.state, len(self.course.missed)
                    if self.course.watch_gate:
                        gate_limit = self.gate.step(now, self.course_velocity[0])
                    if self.course.watch_bays or self.parking.busy:
                        park_cmd = self.parking.step(now, self.short_pose.pose, self.course_velocity[0],
                                                     self.scan, self.scan_mono != self.park_scan_mono)
                        self.park_scan_mono = self.scan_mono
                    finished = self.course.watch_finish and self.finish.step(now, self.course_velocity[0])
                    station_cmd = self.course.step(
                        now, self.course_pose, self.cam_mono, self.brake.state == 'done',
                        light_green=self.light.green, blocks_passed=self.pilot.passed,
                        parking=self.parking.state, gate=self.gate.state, finished=finished,
                    )
                    if self.course.state != stage:
                        change = f'Checkpoint: {stage} -> {self.course.state}'
                        if len(self.course.missed) > missed:
                            self.get_logger().warning(f'{change} ({self.course.fault}), driving on')
                        else:
                            self.get_logger().info(change)
                        if stage == 'start_and_brake' and self.brake.state != 'done':
                            self.brake.reset('done')     # too late: do not stop at something else yellow
                        if stage == 'wait_green':
                            self.reset_brake()
                            self.light = LightDetection()
                avoidance = self.avoid_obstacles and self.course.allow_avoidance

            gap_cmd = None
            if avoidance and control_ok and sensors_ok and station_cmd is None and odom_age is not None and odom_age < 0.3:
                self.pilot.move(self.short_pose.pose)
                gap_cmd = self.pilot.step(
                    now, self.scan, self.scan_mono != self.pilot_scan_mono, self.course_velocity[0])
                self.pilot_scan_mono = self.scan_mono

            if self.course is not None and not control_ok:
                reason = 'waiting_for_control'
                self.pid.reset()
            elif not sensors_ok:
                reason = 'waiting_for_fresh_sensors'
                self.pid.reset()
            elif brake_limit == 0.0 or gate_limit == 0.0 or park_cmd == (0.0, None):
                reason = 'brake_hold' if brake_limit == 0.0 else 'gate_wait' if gate_limit == 0.0 else 'bay_unclear'
                self.pid.reset()
            elif checkpoint_wait:
                reason = checkpoint_wait
                self.pid.reset()
            elif station_cmd is not None or self.course is not None and self.parking.busy and park_cmd is not None:
                v, w = station_cmd or park_cmd
                self.pid.reset()
                self.reset_lane()  # parking crosses lines on purpose: do not count it as leaving the lane
                self.last_valid_mono = now   # give lane keeping a moment to find the lines afterwards
                reason = f'parking_{self.parking.state}' if self.course.state == 'parking' else self.course.state
            elif self.stop_off_lane and self.off_lane.off_lane:
                reason = 'line_crossed'
                self.pid.reset()
            elif gap_cmd is not None:
                # Passing a block: the pilot knows the lane from memory while the block hides the lines.
                v, w, reason = gap_cmd
                if v > 0.0:
                    w = self.steer_off_lines(w, avoiding=True)
                self.pid.reset()
                self.last_valid_mono = now   # give lane keeping a moment to find the lines afterwards
            elif self.tracker.must_stop(now):
                reason = 'false_lane'
                self.pid.reset()
            elif self.last_valid_mono is None or (now - self.last_valid_mono) > self.lane_lost_timeout_s:
                reason = 'lane_lost'
                self.pid.reset()
            else:
                dt = 0.05 if self.last_ctrl_mono is None else (now - self.last_ctrl_mono)
                eff_error = self.last_det.error
                ahead_blocked = False
                w = self.pid.step(eff_error, dt)
                in_start_stage = (
                    self.course is not None
                    and self.course.state == 'start_and_brake'
                    and self.brake.state == 'armed'
                )
                if (
                    in_start_stage
                    and self.last_brake_frac < 0.05
                    and self.course.distance_m < 1.85
                    and self.start_linear > self.max_linear
                ):
                    cruise_linear = self.start_linear
                elif in_start_stage and self.course.distance_m >= 1.85:
                    cruise_linear = min(self.max_linear, 0.28)
                else:
                    cruise_linear = self.max_linear
                v = target_linear_speed(eff_error, self.min_linear, cruise_linear, self.slow_factor)
                target = bend_speed(self.clear_m, self.scanner.limit_m, self.bend_linear, cruise_linear,
                                    self.lane_config.bend_near_m)
                self.bend_v = ease_speed(target, self.bend_v, dt, self.lane_config.speed_up_per_s)
                v = min(v, self.bend_v)
                for limit in (brake_limit, gate_limit, park_cmd and park_cmd[0]):
                    if limit is not None:
                        v = min(v, limit)
                if avoidance and something_ahead(self.scan, self.block_config.block_see_m):
                    v = min(v, self.avoid_speed_cap)
                w = self.steer_off_lines(w, avoiding=False)
                if self.course is not None and self.pilot.back_from is None:
                    # Nothing may be on our way here: a closed arm, a person, or a block while we do not
                    # know the lane. With a known lane BlockPilot drives round the blocks, see above.
                    way = free_way(self.scan, max(v, self.min_linear), w, self.obstacle_see_m)
                    if way is not None:
                        v = min(v, speed_to_stop(way - self.obstacle_gap_m, max(self.course_velocity[0], self.min_linear),
                                                 self.min_linear, self.max_linear, self.stop_config))
                        if v == 0.0:
                            self.obstacle_time = now
                    # Do not creep on because the way looks free for a moment.
                    ahead_blocked = self.obstacle_time is not None and now - self.obstacle_time < self.obstacle_clear_s
                guard_works = abs(self.guard_push) > 0.10  # less than that is normal lane keeping
                if guard_works or self.tracker.suspicious:
                    v = min(v, self.bend_linear)  # slower means a tighter turn for the same w
                    reason = 'line_guard' if guard_works else 'false_lane'
                backing = avoidance and self.pilot.back_from is not None
                if backing or ahead_blocked or blocked(self.scan, v) or is_stop_blocked(
                    self.scan,
                    stop_dist_m=self.stop_dist_m,
                    half_width=self.stop_half_width_m,
                ):
                    # Never turn on the spot here: that is how the robot left the lane on 2026-12-25.
                    v = 0.0
                    w = 0.0
                    reason = 'obstacle'
                    if avoidance and self.pilot.pose is not None:
                        # Too close to see the lane beside the block: back up a little and look again.
                        v, w, reason = self.pilot.back_off(now, self.scan, self.course_velocity[0])
                    self.pid.reset()
            self.last_ctrl_mono = now
            self.publish_cmd(v, w)

            if now - self.last_report >= 0.4:
                gap_target = float(self.pilot.blocks[0].target) if gap_cmd is not None and self.pilot.blocks else 0.0
                report = {
                    'valid': self.last_det.valid,
                    'error': round(self.last_det.error, 3),
                    'gap_target': round(gap_target, 2),  # m left of the lane centre, 0 = no block near
                    'center_x': None if self.last_det.center_x is None else round(self.last_det.center_x, 1),
                    'rows': self.last_det.rows_used,
                    'both': self.last_det.both_edges_rows,
                    'v': round(v, 3),
                    'w': round(w, 3),
                    'brake_state': self.brake.state,
                    'brake_m': None if self.brake.remaining_m is None else round(self.brake.remaining_m, 2),
                    'brake_frac': round(self.last_brake_frac, 3),
                    'ages_s': {'camera': cam_age, 'scan': scan_age},
                    'reason': reason,
                    'guard': round(self.guard_push, 2),  # >0: steering left, away from the white line
                    'clear_m': round(self.clear_m, 2),
                    'width_scale': round(self.tracker.width_scale, 2),
                    'horizon': round(self.detector.lane_width_y0, 1),
                }
                if self.course is not None:
                    report.update(
                        checkpoint=self.course.state,
                        checkpoint_fault=self.course.fault,
                        gate=self.gate.state,
                        gate_closed=self.gate.closed_frames >= 2,
                        gate_line_m=None if self.gate.line_m is None else round(self.gate.line_m, 2),
                        finish_m=None if self.finish.finish_m is None else round(self.finish.finish_m, 2),
                        light=self.light.state,
                        light_blob=self.light.blob,
                        green_frames=self.course.green_frames,
                        blocks_passed=self.course.blocks_passed,
                        odom_distance_m=round(self.course.distance_m, 2),
                        parking=self.parking.state,
                        bays_found=self.parking.found,
                        bay_points=self.parking.points,   # lidar points in the near and the far bay
                        parking_bay=self.parking.bay,
                    )
                    report['ages_s']['odom'] = None if odom_age is None else round(odom_age, 3)
                self.status_pub.publish(String(data=json.dumps(report)))
                self.last_report = now

    rclpy.init(args=args)
    node = None
    try:
        node = LaneFollowerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_cmd(0.0, 0.0)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
