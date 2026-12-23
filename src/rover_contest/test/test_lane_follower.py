import math

import numpy as np

from rover_contest.lane_follower import (
    LaneDetector,
    PidController,
    detect_brake_zone,
    is_stop_blocked,
    obstacle_avoid_bias,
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


def test_is_stop_blocked():
    assert not is_stop_blocked(np.empty((0, 2)))
    # Barrier 0.28 m ahead of base_link (was missed by simulator's 0.13 m check!)
    barrier = np.array([[0.28, -0.02], [0.29, 0.03]])
    assert is_stop_blocked(barrier, stop_dist_m=0.35)
    # Far obstacle should not trigger emergency stop
    far = np.array([[0.60, 0.0], [0.62, 0.02]])
    assert not is_stop_blocked(far, stop_dist_m=0.35)
