import math

import numpy as np

from rover_contest.lane_follower import (
    LaneDetector,
    PidController,
    detect_brake_zone,
    is_stop_blocked,
    obstacle_avoid_bias,
    target_linear_speed,
)


def _make_synthetic_road(left_x: int = 150, right_x: int = 490) -> np.ndarray:
    """Create a 640x480 BGR image with bright floor, yellow left tape, white right tape, dark-blue road."""
    img = np.full((480, 640, 3), (205, 205, 205), dtype=np.uint8)
    # Dark blue road surface
    img[250:360, left_x:right_x] = (125, 80, 35)
    # Yellow tape on the left (soft warm yellow)
    if 6 <= left_x < 634:
        img[250:360, left_x - 6:left_x] = (160, 185, 210)
    # White tape on the right
    if 0 <= right_x < 634:
        img[250:360, right_x:right_x + 6] = (230, 230, 230)
    return img


def test_detector_centered_and_steering_signs():
    det = LaneDetector()
    center = det.detect(_make_synthetic_road(150, 490))
    assert center.valid
    assert center.both_edges_rows > 0
    assert abs(center.error) < 0.05

    # Lane shifted LEFT -> error > 0 (steer left, +angular.z)
    left = det.detect(_make_synthetic_road(80, 420))
    assert left.valid
    assert left.error > 0.15

    # Lane shifted RIGHT -> error < 0 (steer right, -angular.z)
    right = det.detect(_make_synthetic_road(220, 560))
    assert right.valid
    assert right.error < -0.15


def test_detector_single_edge_and_no_road():
    det = LaneDetector()
    # Only left edge inside frame (right edge clipped at border)
    only_left = det.detect(_make_synthetic_road(180, 639))
    assert only_left.valid
    assert only_left.rows_used > 0

    # Blank gray image -> invalid
    blank = np.full((480, 640, 3), 200, dtype=np.uint8)
    assert not det.detect(blank).valid


def test_pid_sign_clamp_and_anti_windup():
    pid = PidController(kp=1.0, ki=0.5, kd=0.1, limit=0.4)
    u1 = pid.step(0.2, 0.05)
    assert 0 < u1 <= 0.4
    # First jump is slew-rate limited smoothly rather than snapping straight to 0.4
    u_ramp = pid.step(1.0, 0.1)
    assert u1 < u_ramp < 0.4
    # Once ramped, saturation must be clamped to limit
    for _ in range(20):
        u = pid.step(1.0, 0.1)
        assert abs(u) <= 0.4 + 1e-9
    assert math.isclose(u, 0.4, abs_tol=1e-9)
    # Reversing sign should respond cleanly without huge windup lag
    u_rev = pid.step(-0.5, 0.1)
    assert u_rev < 0.4


def test_obstacle_avoid_bias():
    # Empty scan -> no bias
    assert obstacle_avoid_bias(np.empty((0, 2))) == 0.0
    # Obstacle on LEFT (y > 0) -> steer RIGHT (negative bias)
    left_block = np.array([[0.40, 0.10], [0.41, 0.12], [0.42, 0.14]])
    assert obstacle_avoid_bias(left_block) < 0.0
    # Obstacle on RIGHT (y < 0) -> steer LEFT (positive bias)
    right_block = np.array([[0.40, -0.10], [0.41, -0.12], [0.42, -0.14]])
    assert obstacle_avoid_bias(right_block) > 0.0
    # Far obstacle outside lookahead -> no bias
    far_block = np.array([[1.20, 0.10], [1.22, 0.12]])
    assert obstacle_avoid_bias(far_block) == 0.0


def test_obstacle_avoid_centered_block_and_close_range():
    # Right->Left order (t=46.51s geometry): robot angled left (lane_error=-0.34),
    # Wall #2 appears at x=0.62, med_y=-0.127 (left of lane center) with prev_bias=+0.79
    # -> MUST steer RIGHT (negative bias) back into the open lane.
    wall2_rl = np.array([[0.61, -0.14], [0.62, -0.127], [0.63, -0.11]])
    assert obstacle_avoid_bias(wall2_rl, prev_bias=0.79, lane_error=-0.34) < 0.0
    # Left->Right reversed order (mirror symmetry): robot angled right (lane_error=+0.34),
    # Wall #2 appears at x=0.62, med_y=+0.127 (right of lane center) with prev_bias=-0.79
    # -> MUST steer LEFT (positive bias) back into the open lane.
    wall2_lr = np.array([[0.61, 0.14], [0.62, 0.127], [0.63, 0.11]])
    assert obstacle_avoid_bias(wall2_lr, prev_bias=-0.79, lane_error=0.34) > 0.0
    # Still passing Wall #1 (t=46.06s): lane_error=-0.26, x=0.20, med_y=-0.205
    # (obs_rel_lane=-0.096 < 0) -> MUST keep steering LEFT (positive bias).
    wall1 = np.array([[0.19, -0.21], [0.20, -0.205], [0.21, -0.19]])
    assert obstacle_avoid_bias(wall1, prev_bias=0.62, lane_error=-0.26) > 0.0
    # Very close block at x=0.08 m (inside 0.05..0.10 m) must still produce non-zero bias.
    close_block = np.array([[0.08, -0.10], [0.09, -0.12], [0.09, -0.14]])
    assert obstacle_avoid_bias(close_block) > 0.0


def test_obstacle_avoid_uses_nearest_cluster_only():
    # Block #1 close on the right (x=0.20..0.22, y=-0.16); Block #2 farther on the left with more points.
    scan = np.array([
        [0.20, -0.16], [0.21, -0.15], [0.22, -0.17],
        [0.58, 0.14], [0.59, 0.15], [0.59, 0.16], [0.60, 0.17], [0.60, 0.18],
    ])
    assert obstacle_avoid_bias(scan) > 0.0


def test_obstacle_avoid_ignores_side_clear_block():
    # Block sitting safely >= 0.20 m to the side (t=136.9s geometry): must not flinch off lane.
    side_block = np.array([[0.13, -0.205], [0.14, -0.210], [0.15, -0.215]])
    assert obstacle_avoid_bias(side_block) == 0.0


def test_detect_brake_zone():
    det = LaneDetector()
    # Blue road with no yellow bars -> False
    normal = _make_synthetic_road(150, 490)
    is_brake, frac = detect_brake_zone(det, normal)
    assert not is_brake
    assert frac < 0.05
    # Horizontal yellow braking bars across lower-center band -> True
    bars = normal.copy()
    for y in range(330, 415, 22):
        bars[y:y + 10, 150:490] = (90, 200, 235)
    is_brake, frac = detect_brake_zone(det, bars)
    assert is_brake
    assert frac >= 0.12


def test_detector_rejects_teal_start_zone_as_yellow():
    det = LaneDetector()
    teal = np.full((100, 200, 3), (140, 175, 110), dtype=np.uint8)
    _, ymask, _ = det.masks(teal)
    assert np.count_nonzero(ymask) == 0


def test_nonlinear_speed_profile():
    # Gentle curve stays above 90% of max_linear; sharp turn slows below 50%; extreme clamps to min_linear.
    assert target_linear_speed(0.20, 0.04, 0.26, 1.85) > 0.90 * 0.26
    assert target_linear_speed(0.55, 0.04, 0.26, 1.85) < 0.50 * 0.26
    assert math.isclose(target_linear_speed(0.90, 0.04, 0.26, 1.85), 0.04, abs_tol=1e-9)


def test_is_stop_blocked():
    assert not is_stop_blocked(np.empty((0, 2)))
    # Barrier 0.28 m ahead of base_link (was missed by simulator's 0.13 m check!)
    barrier = np.array([[0.28, -0.02], [0.29, 0.03]])
    assert is_stop_blocked(barrier, stop_dist_m=0.35)
    # Far obstacle should not trigger emergency stop
    far = np.array([[0.60, 0.0], [0.62, 0.02]])
    assert not is_stop_blocked(far, stop_dist_m=0.35)
