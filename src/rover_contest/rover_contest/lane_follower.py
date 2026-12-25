"""Camera-based lane follower (OpenCV HSV + blue road boundary) with LiDAR stop.

Publishes geometry_msgs/TwistStamped to /cmd_vel without depending on Pixhawk
LOCAL_POSITION_NED odometry. Intended for real-robot lane keeping via mavlink_bridge.
"""
import json
from dataclasses import dataclass
from math import atan2, isfinite
from time import monotonic

import cv2 as cv
import numpy as np

from .checkpoint_course import CheckpointConfig, CheckpointCourse
from .perception import blocked, scan_points
from .track import clamp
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
        white_s_max: int = 38,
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
        yellow = (
            (ch_h >= self.yellow_h_min) & (ch_h <= self.yellow_h_max)
            & (ch_s >= self.yellow_s_min) & (ch_v >= self.yellow_v_min)
            & (rb >= self.yellow_r_minus_b)
        ).astype(np.uint8) * 255
        white = (
            (ch_s <= self.white_s_max) & (ch_v >= self.white_v_min)
            & (rb <= 25) & (rb >= -25)
        ).astype(np.uint8) * 255
        return road, yellow, white

    def detect(self, bgr: np.ndarray, prev_center_x: float | None = None) -> LaneDetection:
        h, w = bgr.shape[:2]
        y0 = max(0, min(h - 1, self.roi_y_start))
        y1 = max(y0 + 1, min(h, self.roi_y_end + 1))

        roi_bgr = bgr[y0:y1, :]
        _road_mask, yellow_u8, white_u8 = self.masks(roi_bgr)
        v_channel = cv.cvtColor(roi_bgr, cv.COLOR_BGR2HSV)[:, :, 2].astype(np.int16)
        yellow = yellow_u8 > 0
        bright_neutral = white_u8 > 0
        is_road = ~bright_neutral & ~yellow

        samples = []
        weighted_sum = 0.0
        total_weight = 0.0
        both_edges_rows = 0
        ref_x = (0.5 * w + self.target_offset_px) if prev_center_x is None else float(prev_center_x)

        for y in range(y0, y1, self.roi_y_step):
            ry = y - y0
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
                frac = 0.55 if self.use_width_prior else 0.75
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
                        near = cand[(cand >= left_x + 0.55 * exp_w) & (cand <= left_x + 1.35 * exp_w)]
                        if len(near):
                            right_x = int(near[0])
                    else:
                        right_x = int(cand[0])

            has_yellow = left_x is not None
            has_white = right_x is not None
            if has_yellow and has_white:
                width = right_x - left_x
                if 0.60 * exp_w <= width <= 1.35 * exp_w:
                    mid = 0.5 * (left_x + right_x)
                    weight = 2.0
                    both_edges_rows += 1
                else:
                    mid_y = left_x + 0.5 * exp_w
                    mid_w = right_x - 0.5 * exp_w
                    mid = mid_y if abs(mid_y - ref_x) <= abs(mid_w - ref_x) else mid_w
                    weight = 1.0
            elif has_yellow:
                mid = left_x + 0.5 * exp_w
                weight = 1.0
            elif has_white:
                mid = right_x - 0.5 * exp_w
                weight = 1.0
            else:
                continue

            # Reject physically impossible off-screen centers (e.g. glare/adjacent-lane jumps)
            if not (0.05 * w <= mid <= 0.95 * w):
                continue

            # Emphasize farther (lookahead) rows gently so 90° turns are detected earlier without oscillation
            lookahead_bonus = 1.75 - 0.75 * (ry / max(1, y1 - y0))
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


def obstacle_avoid_bias(
    scan: np.ndarray,
    lookahead_x: float = 0.75,
    min_x: float = 0.05,
    half_width: float = 0.22,
    prev_bias: float = 0.0,
    lane_error: float = 0.0,
) -> float:
    """Return lateral steering bias in [-1, 1] (+left, -right) to steer around a block ahead.

    Returns 0.0 if no obstacle sits in the forward corridor. Uses `median_y`, open-lane
    direction (`lane_error`), and `prev_bias` hysteresis so a centered block steers back
    toward the open lane instead of drifting off the track.
    """
    if scan.size == 0:
        return 0.0
    x, y = scan[:, 0], scan[:, 1]
    ahead = (x >= min_x) & (x <= lookahead_x) & (np.abs(y) <= half_width)
    if not np.any(ahead):
        return 0.0
    pts_x = x[ahead]
    pts_y = y[ahead]
    if len(pts_x) < 2:
        return 0.0
    nearest_x = float(np.min(pts_x))
    # Focus on the nearest obstacle cluster so a second block further ahead cannot skew median_y.
    cluster = pts_x <= (nearest_x + 0.18)
    pts_y = pts_y[cluster]
    left_pts = int(np.count_nonzero(pts_y > 0.01))
    right_pts = int(np.count_nonzero(pts_y < -0.01))
    if max(left_pts, right_pts) < 2 and len(pts_y) < 2:
        return 0.0
    urgency = float(clamp((lookahead_x - nearest_x) / max(0.05, lookahead_x - min_x), 0.40, 1.0))
    # Taper avoidance by lateral clearance: blocks >= 0.20 m to the side are already clear
    # of the 0.107 m half-width rover, so do not flinch off the lane boundaries.
    min_abs_y = float(np.min(np.abs(pts_y)))
    lat_factor = float(clamp((0.20 - min_abs_y) / 0.12, 0.0, 1.0))
    if lat_factor <= 0.0:
        return 0.0
    urgency *= lat_factor
    median_y = float(np.median(pts_y))
    # Project lane center into base_link (+y left, +lane_error left): ~0.42 m per unit error.
    y_lane = 0.42 * float(clamp(lane_error, -1.0, 1.0))
    obs_rel_lane = median_y - y_lane
    if abs(obs_rel_lane) < 0.025 and nearest_x < 0.55 and abs(prev_bias) > 0.0:
        return urgency if prev_bias > 0.0 else -urgency
    # Obstacle is on the LEFT side of the lane (obs_rel_lane >= 0) => steer RIGHT (-urgency),
    # Obstacle is on the RIGHT side of the lane (obs_rel_lane < 0) => steer LEFT (+urgency).
    return -urgency if obs_rel_lane >= 0.0 else urgency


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
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    class LaneFollowerNode(Node):
        def __init__(self) -> None:
            super().__init__('lane_follower')
            self.cmd_frame_id = str(self.declare_parameter('cmd_frame_id', 'base_link').value)
            self.max_linear = float(self.declare_parameter('max_linear', 0.26).value)
            self.min_linear = float(self.declare_parameter('min_linear', 0.04).value)
            self.max_angular = float(self.declare_parameter('max_angular', 0.85).value)
            self.slow_factor = float(self.declare_parameter('slow_factor', 1.85).value)
            self.max_sensor_age_s = float(self.declare_parameter('max_sensor_age_s', 1.5).value)
            self.lane_lost_timeout_s = float(self.declare_parameter('lane_lost_timeout_s', 1.0).value)
            self.avoid_obstacles = bool(self.declare_parameter('avoid_obstacles', True).value)
            self.avoid_gain = float(self.declare_parameter('avoid_gain', 0.68).value)
            self.avoid_lookahead_m = float(self.declare_parameter('avoid_lookahead_m', 0.75).value)
            self.avoid_speed_cap = float(self.declare_parameter('avoid_speed_cap', 0.15).value)
            self.stop_dist_m = float(self.declare_parameter('stop_dist_m', 0.20).value)
            self.stop_half_width_m = float(self.declare_parameter('stop_half_width_m', 0.115).value)
            self.enable_brake_stop = bool(self.declare_parameter('enable_brake_stop', True).value)
            self.brake_delay_s = float(self.declare_parameter('brake_delay_s', 0.35).value)
            self.brake_hold_s = float(self.declare_parameter('brake_hold_s', 1.5).value)
            self.brake_yellow_frac = float(self.declare_parameter('brake_yellow_frac', 0.20).value)
            self.brake_confirm_frames = int(self.declare_parameter('brake_confirm_frames', 3).value)
            checkpoints = self.declare_parameter('checkpoints', False).value
            self.course = None
            if checkpoints:
                self.enable_brake_stop = True
                self.course = CheckpointCourse(CheckpointConfig(**{
                    name: self.declare_parameter(name, value).value
                    for name, value in vars(CheckpointConfig()).items()
                }), wait_for_green=bool(self.declare_parameter('wait_for_green', True).value))
                self.light_config = LightConfig(**{
                    name: self.declare_parameter(name, value).value
                    for name, value in vars(LightConfig()).items()
                })
            self.light = LightDetection()
            self.sensors_ok = False
            self.control_ok = False
            self.course_pose = (0.0, 0.0, 0.0)
            self.course_velocity = (0.0, 0.0)
            self.odom_mono = None
            self.mavlink_mono = None
            self.blue_fraction = 0.0
            self.gate_scan_usable = False

            defaults = vars(LaneDetector())
            self.detector = LaneDetector(**{
                name: self.declare_parameter(name, value).value
                for name, value in defaults.items()
            })
            self.pid = PidController(
                kp=float(self.declare_parameter('kp', 1.40).value),
                ki=float(self.declare_parameter('ki', 0.0).value),
                kd=float(self.declare_parameter('kd', 0.18).value),
                limit=self.max_angular,
            )

            self.bridge = CvBridge()
            self.scan = np.empty((0, 2))
            self.scan_mono: float | None = None
            self.cam_mono: float | None = None
            self.last_valid_mono: float | None = None
            self.last_ctrl_mono: float | None = None
            self.prev_center_x: float | None = None
            self.last_det = LaneDetection(False, 0.0, None, 0, 0, [])
            self.reset_brake()
            self.last_brake_frac = 0.0
            self.prev_avoid_bias = 0.0
            self.control_enabled = False
            self.last_report = 0.0

            self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
            self.status_pub = self.create_publisher(String, '/lane/status', 10)
            self.debug_pub = self.create_publisher(Image, '/lane_follower/debug_image', 1)

            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(String, '/mavlink/status', self.on_mavlink_status, 10)
            if self.course is not None:
                self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
                self.create_service(Trigger, '/checkpoints/go', self.on_go)
            self.create_timer(0.05, self.tick)
            self.get_logger().info(
                f'Lane follower started (ROI={self.detector.roi_y_start}..{self.detector.roi_y_end}, '
                f'v={self.min_linear:.2f}..{self.max_linear:.2f}, max_w={self.max_angular:.2f})'
            )

        def reset_brake(self) -> None:
            """Arm the braking-zone stop, or keep it off until the rover really starts."""
            if not self.enable_brake_stop:
                self.brake_state = 'done'
            elif self.course is not None and self.course.state == 'wait_green':
                self.brake_state = 'waiting'
            else:
                self.brake_state = 'armed'
            self.brake_frames = 0
            self.brake_since: float | None = None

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
            # Arm braking-zone stop fresh on every start; never consume it while disarmed/disabled!
            if enabled and not self.control_enabled and self.enable_brake_stop:
                if self.course is not None:
                    self.course.reset()
                    self.blue_fraction = 0.0
                self.reset_brake()
                self.get_logger().info(f'Control enabled: braking-zone stop {self.brake_state}')
            elif not enabled and self.control_enabled and self.enable_brake_stop:
                self.reset_brake()
            self.control_enabled = enabled

        def on_scan(self, msg: LaserScan) -> None:
            if msg.ranges and msg.angle_increment > 0 and not all(np.isnan(msg.ranges)):
                self.scan = scan_points(msg)
                self.scan_mono = monotonic()
                if self.course is not None:
                    if len(self.scan) > 0:
                        x, y = self.scan.T
                        cfg = self.course.config
                        # Require actual returns down the centre beyond the arm before
                        # accepting that it lifted. An empty scan cannot open the gate.
                        beyond_gate = (x >= cfg.gate_stop_m) & (abs(y) <= cfg.gate_half_width_m)
                        self.gate_scan_usable = np.count_nonzero(beyond_gate) >= 3
                    else:
                        self.gate_scan_usable = False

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
            if self.course is not None and self.course.state == 'seek_parking':
                h, w = bgr.shape[:2]
                band = bgr[h * 2 // 3:h * 7 // 8, w // 4:w * 3 // 4]
                if band.size:
                    road_mask, _, _ = self.detector.masks(band)
                    self.blue_fraction = float(np.count_nonzero(road_mask)) / road_mask.size
                else:
                    self.blue_fraction = 0.0
            if self.control_enabled and self.brake_state == 'armed':
                is_brake, frac = detect_brake_zone(self.detector, bgr, min_frac=self.brake_yellow_frac)
                self.last_brake_frac = frac
                self.brake_frames = self.brake_frames + 1 if is_brake else 0
                if self.brake_frames >= self.brake_confirm_frames:
                    self.brake_state = 'delay' if self.brake_delay_s > 0.0 else 'holding'
                    self.brake_since = now
                    if self.brake_state == 'holding':
                        self.pid.reset()
                    self.get_logger().info(
                        f'Braking zone confirmed (yellow_frac={frac:.2f}); '
                        f'delay={self.brake_delay_s:.2f}s, hold={self.brake_hold_s:.1f}s'
                    )
            det = self.detector.detect(bgr, prev_center_x=self.prev_center_x)
            if det.valid and det.center_x is not None:
                # Reject single-edge outlier jumps (> 155 px) unless lane has been stale > 0.20s
                stale = self.last_valid_mono is None or (now - self.last_valid_mono) > 0.20
                if self.prev_center_x is not None and not stale and det.both_edges_rows == 0 and abs(det.center_x - self.prev_center_x) > 155.0:
                    det = LaneDetection(False, self.last_det.error, self.prev_center_x, det.rows_used, 0, det.samples)
                else:
                    smooth_cx = det.center_x if stale or self.prev_center_x is None else (0.65 * det.center_x + 0.35 * self.prev_center_x)
                    self.prev_center_x = smooth_cx
                    w = bgr.shape[1]
                    target_x = 0.5 * w + self.detector.target_offset_px
                    smooth_err = float(clamp((target_x - smooth_cx) / (0.5 * w), -1.0, 1.0))
                    det = LaneDetection(True, smooth_err, float(smooth_cx), det.rows_used, det.both_edges_rows, det.samples)
                    self.last_valid_mono = now
            self.last_det = det
            if self.debug_pub.get_subscription_count() > 0:
                vis = self.detector.annotate(bgr, det)
                out = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
                out.header = msg.header
                self.debug_pub.publish(out)

        def publish_cmd(self, v: float, w: float) -> None:
            out = TwistStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.cmd_frame_id
            minimum = -self.max_linear if self.course is not None else 0.0
            out.twist.linear.x = float(clamp(v, minimum, self.max_linear))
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
            avoid_bias = 0.0
            if self.brake_state == 'delay' and self.brake_since is not None and (now - self.brake_since) >= self.brake_delay_s:
                self.brake_state = 'holding'
                self.brake_since = now
                self.pid.reset()

            station_cmd = None
            avoidance = self.avoid_obstacles
            checkpoint_wait = ''
            if self.course is not None:
                odom_ok = odom_age is not None and odom_age < 0.5
                checkpoint_scan_ok = len(self.scan) >= 3
                if self.course.requires_odom_to_drive:
                    if not odom_ok:
                        checkpoint_wait = 'waiting_for_checkpoint_odom'
                    elif not checkpoint_scan_ok:
                        checkpoint_wait = 'waiting_for_checkpoint_scan'
                self.sensors_ok = sensors_ok and odom_ok and checkpoint_scan_ok
                self.control_ok = control_ok
                if not (self.sensors_ok and control_ok):
                    self.course.invalidate_observations()
                else:
                    stage = self.course.state
                    station_cmd = self.course.step(
                        now, self.course_pose, *self.course_velocity, self.scan,
                        self.scan_mono, self.cam_mono, self.blue_fraction,
                        self.brake_state == 'done', self.gate_scan_usable, self.light.green,
                    )
                    if self.course.state != stage:
                        change = f'Checkpoint: {stage} -> {self.course.state}'
                        if self.course.fault:
                            self.get_logger().warning(f'{change} ({self.course.fault})')
                        else:
                            self.get_logger().info(change)
                        if stage == 'wait_green':
                            self.reset_brake()
                            self.light = LightDetection()
                avoidance = self.avoid_obstacles and self.course.allow_avoidance

            if self.course is not None and not control_ok:
                reason = 'waiting_for_control'
                self.pid.reset()
            elif not sensors_ok:
                reason = 'waiting_for_fresh_sensors'
                self.pid.reset()
            elif self.brake_state == 'holding':
                v = 0.0
                w = 0.0
                reason = 'brake_hold'
                self.pid.reset()
                if self.brake_since is not None and (now - self.brake_since) >= self.brake_hold_s:
                    self.brake_state = 'done'
                    self.get_logger().info('Braking hold complete; resuming lane keeping')
            elif checkpoint_wait:
                reason = checkpoint_wait
                self.pid.reset()
            elif station_cmd is not None:
                v, w = station_cmd
                self.pid.reset()
                self.prev_avoid_bias = 0.0
                reason = self.course.fault or self.course.state
                if blocked(self.scan, v) or (
                    v > 0 and is_stop_blocked(self.scan, self.stop_dist_m, half_width=self.stop_half_width_m)
                ) or (
                    v < 0 and is_stop_blocked(-self.scan, self.stop_dist_m, half_width=self.stop_half_width_m)
                ):
                    v, w = 0.0, 0.0
                    reason = 'parking_path_blocked'
            elif self.last_valid_mono is None or (now - self.last_valid_mono) > self.lane_lost_timeout_s:
                reason = 'lane_lost'
                self.pid.reset()
            else:
                dt = 0.05 if self.last_ctrl_mono is None else (now - self.last_ctrl_mono)
                if avoidance:
                    avoid_bias = obstacle_avoid_bias(
                        self.scan,
                        lookahead_x=self.avoid_lookahead_m,
                        prev_bias=self.prev_avoid_bias,
                        lane_error=(self.last_det.error if self.last_det.valid else 0.0),
                    )
                    self.prev_avoid_bias = avoid_bias
                lane_weight = max(0.45, 1.0 - 0.55 * abs(avoid_bias)) if abs(avoid_bias) > 0.0 else 1.0
                eff_error = float(clamp(lane_weight * self.last_det.error + self.avoid_gain * avoid_bias, -1.0, 1.0))
                w = self.pid.step(eff_error, dt)
                v = target_linear_speed(eff_error, self.min_linear, self.max_linear, self.slow_factor)
                if abs(avoid_bias) > 0.0:
                    v = min(v, self.avoid_speed_cap)
                    reason = 'avoiding_obstacle'
                if blocked(self.scan, v) or is_stop_blocked(
                    self.scan,
                    stop_dist_m=self.stop_dist_m,
                    half_width=self.stop_half_width_m,
                ):
                    if avoidance and abs(avoid_bias) > 0.0:
                        # Narrow roadwork block near bumper: pivot smoothly toward the free side
                        # instead of freezing forever; a symmetric wide barrier still triggers stop.
                        v = 0.0
                        w = 0.58 if avoid_bias > 0.0 else -0.58
                        reason = 'avoiding_pivot'
                    else:
                        v = 0.0
                        w = 0.0
                        reason = 'obstacle'
                    self.pid.reset()
            self.last_ctrl_mono = now
            self.publish_cmd(v, w)

            if now - self.last_report >= 0.4:
                report = {
                    'valid': self.last_det.valid,
                    'error': round(self.last_det.error, 3),
                    'avoid_bias': round(avoid_bias, 3),
                    'center_x': None if self.last_det.center_x is None else round(self.last_det.center_x, 1),
                    'rows': self.last_det.rows_used,
                    'both': self.last_det.both_edges_rows,
                    'v': round(v, 3),
                    'w': round(w, 3),
                    'brake_state': self.brake_state,
                    'brake_frac': round(self.last_brake_frac, 3),
                    'ages_s': {'camera': cam_age, 'scan': scan_age},
                    'reason': reason,
                }
                if self.course is not None:
                    report.update(
                        checkpoint=self.course.state,
                        checkpoint_fault=self.course.fault,
                        light=self.light.state,
                        light_blob=self.light.blob,
                        green_frames=self.course.green_frames,
                        blocks_passed=self.course.blocks_passed,
                        odom_distance_m=round(self.course.distance_m, 2),
                        parking_blue_fraction=round(self.blue_fraction, 3),
                        parking_bay=self.course.bay,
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
