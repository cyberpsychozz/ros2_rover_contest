"""Camera-based lane follower (OpenCV HSV + blue road boundary) with LiDAR stop.

Publishes geometry_msgs/TwistStamped to /cmd_vel without depending on Pixhawk
LOCAL_POSITION_NED odometry. Intended for real-robot lane keeping via mavlink_bridge.
"""
import json
from dataclasses import dataclass
from time import monotonic

import cv2 as cv
import numpy as np

from .perception import blocked, scan_points
from .track import clamp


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
        yellow_h_max: int = 44,
        yellow_s_min: int = 30,
        yellow_v_min: int = 110,
        white_s_max: int = 75,
        white_v_min: int = 145,
        min_road_run_px: int = 60,
        edge_search_px: int = 30,
        max_gap_px: int = 220,
        target_offset_px: float = 0.0,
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
        self.min_road_run_px = int(min_road_run_px)
        self.edge_search_px = int(edge_search_px)
        self.max_gap_px = int(max_gap_px)
        self.target_offset_px = float(target_offset_px)

    @staticmethod
    def expected_width_px(y: int, image_h: int) -> float:
        """Expected lane width in pixels for a 640x480 camera tilted onto the track."""
        y_norm = y * (480.0 / max(1, image_h))
        return float(clamp(6.2 * (y_norm - 226.0), 140.0, 620.0))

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
            & (rb >= 12)
        ).astype(np.uint8) * 255
        white = (
            (ch_s <= self.white_s_max) & (ch_v >= self.white_v_min)
            & (rb <= 22) & (rb >= -25)
        ).astype(np.uint8) * 255
        return road, yellow, white

    def detect(self, bgr: np.ndarray, prev_center_x: float | None = None) -> LaneDetection:
        h, w = bgr.shape[:2]
        y0 = max(0, min(h - 1, self.roi_y_start))
        y1 = max(y0 + 1, min(h, self.roi_y_end + 1))

        roi_bgr = bgr[y0:y1, :]
        _road_mask, yellow_u8, white_u8 = self.masks(roi_bgr)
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

            # Left yellow tape: compact run (2..45 px) in left 60% with road pixels immediately to its right
            # (rejects wide horizontal yellow braking bars and background walls/chairs).
            y_xs = np.flatnonzero(yellow[ry, :int(w * 0.60)])
            left_x = None
            if len(y_xs) >= 2:
                splits = np.where(np.diff(y_xs) > 4)[0] + 1
                for run in reversed(np.split(y_xs, splits)):
                    if 2 <= len(run) <= 45:
                        rx_end = int(run[-1])
                        if np.count_nonzero(road_row[rx_end + 1:min(w, rx_end + 16)]) >= 4:
                            left_x = rx_end
                            break

            # Right white tape: transition from road-like pixel to sustained bright neutral
            if left_x is not None:
                r_start = max(int(left_x + 0.55 * exp_w), int(w * 0.45))
            else:
                r_start = int(w * 0.45)
            r_start = min(r_start, max(1, w - 10))
            right_x = None
            for x in range(r_start, w - 6):
                if road_row[x - 1] and np.count_nonzero(bn_row[x:x + 8]) >= 6:
                    right_x = x
                    break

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

            # Slightly emphasize farther (lookahead) rows for smoother cornering
            lookahead_bonus = 1.35 - 0.35 * (ry / max(1, y1 - y0))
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


def obstacle_avoid_bias(
    scan: np.ndarray,
    lookahead_x: float = 0.65,
    min_x: float = 0.12,
    half_width: float = 0.18,
) -> float:
    """Return lateral steering bias in [-1, 1] (+left, -right) to steer around a block ahead.

    Returns 0.0 if no obstacle sits in the forward corridor.
    """
    if scan.size == 0:
        return 0.0
    x, y = scan[:, 0], scan[:, 1]
    ahead = (x >= min_x) & (x <= lookahead_x) & (np.abs(y) <= half_width)
    if not np.any(ahead):
        return 0.0
    pts_x = x[ahead]
    pts_y = y[ahead]
    left_pts = np.count_nonzero(pts_y > 0.01)
    right_pts = np.count_nonzero(pts_y < -0.01)
    if max(left_pts, right_pts) < 2:
        return 0.0
    nearest_x = float(np.min(pts_x))
    urgency = float(clamp((lookahead_x - nearest_x) / max(0.05, lookahead_x - min_x), 0.25, 1.0))
    # More obstacle points on the left => steer RIGHT (negative bias), and vice versa.
    return -urgency if left_pts >= right_pts else urgency


class PidController:
    """Bounded PID controller with filtered derivative, slew-rate limit, and anti-windup."""

    def __init__(
        self,
        kp: float = 1.25,
        ki: float = 0.0,
        kd: float = 0.14,
        limit: float = 0.45,
        d_alpha: float = 0.25,
        max_dw_per_s: float = 1.8,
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
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import String

    class LaneFollowerNode(Node):
        def __init__(self) -> None:
            super().__init__('lane_follower')
            self.cmd_frame_id = str(self.declare_parameter('cmd_frame_id', 'base_link').value)
            self.max_linear = float(self.declare_parameter('max_linear', 0.12).value)
            self.min_linear = float(self.declare_parameter('min_linear', 0.05).value)
            self.max_angular = float(self.declare_parameter('max_angular', 0.45).value)
            self.slow_factor = float(self.declare_parameter('slow_factor', 0.55).value)
            self.max_sensor_age_s = float(self.declare_parameter('max_sensor_age_s', 1.5).value)
            self.lane_lost_timeout_s = float(self.declare_parameter('lane_lost_timeout_s', 0.6).value)
            self.avoid_obstacles = bool(self.declare_parameter('avoid_obstacles', False).value)
            self.avoid_gain = float(self.declare_parameter('avoid_gain', 0.22).value)
            self.avoid_lookahead_m = float(self.declare_parameter('avoid_lookahead_m', 0.65).value)

            defaults = vars(LaneDetector())
            self.detector = LaneDetector(**{
                name: self.declare_parameter(name, value).value
                for name, value in defaults.items()
            })
            self.pid = PidController(
                kp=float(self.declare_parameter('kp', 1.1).value),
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
            self.last_report = 0.0

            self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
            self.status_pub = self.create_publisher(String, '/lane/status', 10)
            self.debug_pub = self.create_publisher(Image, '/lane_follower/debug_image', 1)

            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_timer(0.05, self.tick)
            self.get_logger().info(
                f'Lane follower started (ROI={self.detector.roi_y_start}..{self.detector.roi_y_end}, '
                f'v={self.min_linear:.2f}..{self.max_linear:.2f}, max_w={self.max_angular:.2f})'
            )

        def on_scan(self, msg: LaserScan) -> None:
            if msg.ranges and msg.angle_increment > 0 and not all(np.isnan(msg.ranges)):
                self.scan = scan_points(msg)
                self.scan_mono = monotonic()

        def on_image(self, msg: Image) -> None:
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            except CvBridgeError as exc:
                self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
                return
            now = monotonic()
            self.cam_mono = now
            det = self.detector.detect(bgr, prev_center_x=self.prev_center_x)
            if det.valid and det.center_x is not None:
                # Reject single-edge outlier jumps (> 115 px) unless lane has been stale > 0.4s
                stale = self.last_valid_mono is None or (now - self.last_valid_mono) > 0.4
                if self.prev_center_x is not None and not stale and det.both_edges_rows == 0 and abs(det.center_x - self.prev_center_x) > 115.0:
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
            out.twist.linear.x = float(clamp(v, 0.0, self.max_linear))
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

            reason = ''
            v = 0.0
            w = 0.0
            avoid_bias = 0.0
            if not sensors_ok:
                reason = 'waiting_for_fresh_sensors'
                self.pid.reset()
            elif self.last_valid_mono is None or (now - self.last_valid_mono) > self.lane_lost_timeout_s:
                reason = 'lane_lost'
                self.pid.reset()
            else:
                dt = 0.05 if self.last_ctrl_mono is None else (now - self.last_ctrl_mono)
                if self.avoid_obstacles:
                    avoid_bias = obstacle_avoid_bias(self.scan, lookahead_x=self.avoid_lookahead_m)
                eff_error = float(clamp(self.last_det.error + self.avoid_gain * avoid_bias, -1.0, 1.0))
                w = self.pid.step(eff_error, dt)
                v = max(self.min_linear, self.max_linear * (1.0 - self.slow_factor * abs(eff_error)))
                if abs(avoid_bias) > 0.0:
                    reason = 'avoiding_obstacle'
                if blocked(self.scan, v):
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
                    'ages_s': {'camera': cam_age, 'scan': scan_age},
                    'reason': reason,
                }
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
