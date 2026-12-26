"""Line guard, line memory, bend speed and false-lane checks on drawn roads."""
from types import SimpleNamespace

import numpy as np
import pytest

from rover_contest.lane_follower import (
    HorizonFinder,
    ShortRangePose,
    CAMERA_DEPTH_K,
    CAMERA_X_M,
    LANE_WIDTH_M,
    LaneDetection,
    LaneDetector,
    LaneTracker,
    LineMemory,
    OffLaneCheck,
    RoadScanner,
    bend_speed,
    ease_speed,
    hide_blocks,
    line_crossed,
)
from rover_contest.line_guard import GuardConfig, safe_turn, wheel_clearance

from test_wait_green_node import drive  # noqa: F401 (a pytest fixture)

ROAD, FLOOR = (125, 80, 35), (215, 215, 205)
YELLOW, WHITE = (60, 175, 230), (235, 235, 235)
EMPTY = np.empty((0, 2))


def draw_road(left=0.325, right=-0.325, bend=0.0, stop_line_m=None, road_end_m=None):
    """Camera picture of a lane. left/right: line positions in metres beside the camera (y, +left).
    bend: how much both lines shift per metre ahead. stop_line_m: white line across the lane."""
    image = np.full((480, 640, 3), FLOOR, np.uint8)
    y_of_u = (320 - np.arange(640))
    for row in range(250, 480):
        below = row - 245.4
        depth = CAMERA_DEPTH_K / below
        y = y_of_u / (7.131 / LANE_WIDTH_M * below) - bend * depth
        if road_end_m is not None and depth > road_end_m:
            continue
        image[row, (y < left + 0.07) & (y > right - 0.07)] = ROAD   # road and the dark strips
        image[row, (y > left) & (y < left + 0.03)] = YELLOW
        image[row, (y < right) & (y > right - 0.03)] = WHITE
        if stop_line_m is not None and stop_line_m < depth < stop_line_m + 0.03:
            image[row, (y < left) & (y > right)] = WHITE
    return image


def straight_line(y, start=-0.10, end=0.42):
    return np.column_stack((np.arange(start, end, 0.03), np.full(len(np.arange(start, end, 0.03)), y)))


def steer(yellow, white, wanted=0.0, w_now=0.0):
    return safe_turn(wanted, yellow, white, 0.20, w_now, 0.85, GuardConfig())


def push_from(image):
    view = RoadScanner(LaneDetector()).scan(image)
    return steer(view.yellow, view.white)


@pytest.mark.parametrize('half_width', [0.325, 0.25, 0.20])
def test_guard_is_quiet_in_the_middle_of_every_lane_width(half_width):
    assert push_from(draw_road(half_width, -half_width)) == 0.0


def test_guard_reports_the_right_line_on_the_right_side():
    view = RoadScanner(LaneDetector()).scan(draw_road(0.55, -0.10))
    assert len(view.white) >= 5
    assert np.allclose(view.white[:, 1], -0.10, atol=0.02)
    assert push_from(draw_road(0.55, -0.10)) > 0.2   # white is close on the right: go left
    assert push_from(draw_road(0.10, -0.55)) < -0.2  # yellow is close on the left: go right


def test_stop_line_and_brake_bars_are_not_lane_edges():
    assert push_from(draw_road(stop_line_m=0.20)) == 0.0
    image = draw_road()
    for row in range(330, 415, 22):
        image[row:row + 10, 150:490] = YELLOW
    assert push_from(image) == 0.0


def test_block_with_the_colour_of_a_line_is_left_to_the_avoidance():
    line = np.array([[0.30, -0.05], [0.33, -0.05]])
    block = np.array([[0.28, -0.06], [0.28, 0.0]])
    assert len(hide_blocks(line, block)) == 0
    assert len(hide_blocks(line, block + [0.40, 0.0])) == 2  # the block is behind the line


@pytest.mark.parametrize('odom_error', [1.0, 1.35])
def test_line_is_remembered_until_the_wheels_have_passed(odom_error):
    memory = LineMemory()
    seen = straight_line(-0.05, start=0.20, end=0.40)
    points = memory.update(seen, (0.0, 0.0, 0.0), 0.0)
    # Drive 2 cm at a time at 0.2 m/s; the line has left the picture. Nearer to its end no turn helps any more.
    for step in range(1, 6):
        real = 0.02 * step
        points = memory.update(EMPTY, (real * odom_error, 0.0, 0.0), 0.1 * step)
        assert steer(EMPTY, points) > 0.2, f'forgotten after {real:.2f} m'


def test_memory_expires_by_age_distance_and_position_jump():
    seen = np.array([[0.15, -0.05], [0.18, -0.05]])
    for pose, now in (((0.0, 0.0, 0.0), 3.5), ((0.45, 0.0, 0.0), 0.1)):
        memory = LineMemory()
        memory.update(seen, (0.0, 0.0, 0.0), 0.0)
        assert len(memory.update(EMPTY, pose, now)) == 0
    memory = LineMemory()
    memory.update(seen, (0.0, 0.0, 0.0), 0.0)
    assert len(memory.update(EMPTY, None, 0.1)) == 0  # no odometry: no memory


def test_memory_follows_a_turn():
    memory = LineMemory()
    memory.update(np.array([[0.10, -0.10], [0.12, -0.10]]), (0.0, 0.0, 0.0), 0.0)
    points = memory.update(EMPTY, (0.0, 0.0, np.pi / 2), 0.1)  # turned left: the line is now behind
    assert np.allclose(points, [[-0.10, -0.10], [-0.10, -0.12]])


def test_one_bad_picture_does_not_erase_a_line_that_should_be_visible():
    memory, seen = LineMemory(), np.array([[0.30, -0.12], [0.33, -0.12]])
    memory.update(seen, (0.0, 0.0, 0.0), 0.0)
    assert len(memory.update(EMPTY, (0.0, 0.0, 0.0), 0.1)) == 2
    assert len(memory.update(EMPTY, (0.0, 0.0, 0.0), 0.5)) == 0    # it is really gone


def test_guard_leaves_a_safe_turn_alone():
    for wanted in (-0.3, 0.0, 0.3):
        assert steer(straight_line(0.32), straight_line(-0.32), wanted) == wanted


def test_guard_never_weakens_a_turn_away_from_the_line():
    white = straight_line(-0.14)                       # 3 cm from the right wheel
    assert steer(EMPTY, white, -0.5) > 0.0
    assert steer(EMPTY, white, 0.6) == 0.6
    assert steer(straight_line(0.14), EMPTY, 0.5) < 0.0


def test_guard_looks_along_the_curve_and_not_straight_ahead():
    # The inside of a left bend: the line is far from the way straight ahead, but the turn cuts the corner.
    corner = np.array([[0.20, 0.17], [0.22, 0.17], [0.24, 0.17], [0.26, 0.17]])
    assert wheel_clearance(corner, EMPTY, 0.25, 0.8, [0.8]).min() < 0.03
    assert steer(corner, EMPTY, 0.8, w_now=0.8) < 0.7
    assert steer(corner, EMPTY, 0.0) == 0.0


def test_beside_a_block_the_robot_may_come_nearer_to_the_line():
    white = straight_line(-0.14)
    assert steer(EMPTY, white) > 0.0
    assert safe_turn(0.0, EMPTY, white, 0.15, 0.0, 0.85, avoiding=True) == 0.0


def test_line_under_the_robot_on_the_wrong_side_means_crossed():
    under = np.array([[-0.05, 0.0], [0.0, 0.0], [0.05, 0.0]])
    assert line_crossed(under + [0.0, -0.06], EMPTY)      # yellow on our right
    assert line_crossed(EMPTY, under + [0.0, 0.06])       # white on our left
    assert not line_crossed(under + [0.0, 0.06], under + [0.0, -0.06])


def test_off_lane_needs_three_frames_and_clears_with_both_lines():
    check = OffLaneCheck()
    assert not check.update(True, 0, 0.0)
    assert not check.update(True, 0, 0.1)
    assert check.update(True, 0, 0.2)
    assert check.update(False, 0, 5.0)       # one line only: still not trusted
    assert check.update(False, 5, 5.1)
    assert not check.update(False, 5, 6.2)


def test_road_ahead_is_shorter_before_a_bend_but_not_before_a_stop_line():
    scanner = RoadScanner(LaneDetector())
    assert scanner.scan(draw_road()).clear_m == pytest.approx(scanner.limit_m)
    assert scanner.scan(draw_road(stop_line_m=0.5)).clear_m == pytest.approx(scanner.limit_m)
    assert scanner.scan(draw_road(road_end_m=0.55)).clear_m == pytest.approx(0.55, abs=0.05)


def test_bend_speed_and_gentle_acceleration():
    assert bend_speed(1.2, 1.2, 0.20, 0.30) == pytest.approx(0.30)
    assert bend_speed(0.5, 1.2, 0.20, 0.30) == pytest.approx(0.20)
    assert 0.20 < bend_speed(0.8, 1.2, 0.20, 0.30) < 0.30
    assert bend_speed(0.5, 1.2, 0.20, 0.15) == pytest.approx(0.15)  # never above max_linear
    assert ease_speed(0.20, 0.30, 0.05) == 0.20
    assert ease_speed(0.30, 0.20, 0.05) == pytest.approx(0.21)


def lane_at(x, both=0):
    return LaneDetection(True, 0.0, float(x), 5, both, [])


def test_jumped_lane_is_not_followed():
    tracker, detector = LaneTracker(), LaneDetector()
    tracker.update(lane_at(320), 0.0, detector)
    det = tracker.update(lane_at(520), 0.1, detector)
    assert not det.valid and abs(det.error) < 0.01    # keeps steering to the old place
    assert tracker.suspicious and not tracker.must_stop(0.1)
    tracker.update(lane_at(520), 0.7, detector)       # no lane for 0.6 s: a fresh start
    assert not tracker.suspicious
    for step in range(1, 7):
        tracker.update(lane_at(250), 0.7 + 0.1 * step, detector)
    assert tracker.must_stop(1.3)
    for step in range(7, 18):
        det = tracker.update(lane_at(250), 0.7 + 0.1 * step, detector)
    assert det.valid and not tracker.suspicious       # stayed in one place: believed again


def test_two_visible_lines_prove_a_jump():
    tracker, detector = LaneTracker(), LaneDetector()
    tracker.update(lane_at(320), 0.0, detector)
    assert tracker.update(lane_at(520, both=3), 0.1, detector).valid


def test_lane_width_is_learned_in_the_gate_section():
    tracker, detector = LaneTracker(), LaneDetector()
    for step in range(20):
        det = detector.detect(draw_road(0.20, -0.20), tracker.center_x, tracker.width_scale)
        assert det.both_edges_rows >= 3
        tracker.update(det, 0.05 * step, detector)
    assert tracker.width_scale == pytest.approx(0.62, abs=0.04)
    only_white = draw_road(0.20, -0.20)
    only_white[:, :320] = ROAD
    known = detector.detect(only_white, 320.0, tracker.width_scale)
    guessed = detector.detect(only_white, 320.0)
    assert abs(known.error) < 0.06 < abs(guessed.error)


# --- the whole node ---

def scan_message(points):
    """LaserScan with returns at base_link points; the lidar sits at x = -0.13 and looks backwards."""
    ranges = [3.0] * 720
    for x, y in points:
        angle = np.arctan2(-y, -(x + 0.130))
        ranges[int(round((angle + np.pi) / (2 * np.pi) * 720)) % 720] = float(np.hypot(x + 0.130, y))
    return SimpleNamespace(ranges=ranges, angle_min=-np.pi, angle_increment=2 * np.pi / 720,
                           range_min=0.05, range_max=12.0)


def run_frames(robot, image, points=(), count=6):
    for _ in range(count):
        robot.enable()
        robot.node.on_scan(scan_message(points))
        robot.node.on_image(SimpleNamespace(image=image, header=None))
        for _ in range(2):
            robot.clock.now += 0.05
            robot.node.on_odom(robot.odom())
            robot.node.tick()


NO_COURSE = dict(checkpoints=False, enable_brake_stop=False)
BLOCK_ON_THE_RIGHT = [(0.35, y) for y in (-0.10, -0.08, -0.06, -0.04)]


def test_robot_goes_for_the_gap_when_the_line_is_far(drive):  # noqa: F811
    def scenario(robot):
        run_frames(robot, draw_road(), BLOCK_ON_THE_RIGHT)
        robot.node.course_velocity = (0.15, 0.0)
        status = robot.status
        assert status['reason'] == 'passing_block'
        assert status['gap_target'] > 0.05
        assert robot.speed[1] > 0.1  # goes left round the block
    drive(scenario, **NO_COURSE)


def test_line_guard_wins_over_the_gap_at_the_line(drive):  # noqa: F811
    def scenario(robot):
        run_frames(robot, draw_road(0.10, -0.55), BLOCK_ON_THE_RIGHT)   # the yellow line is at the left wheel
        robot.node.pilot.step = lambda *args: (0.15, 0.5, 'passing_block')  # whatever the pilot wants
        robot.node.yellow_points = straight_line(0.10)    # beside the wheel, remembered from earlier pictures
        robot.node.tick()
        assert robot.status['guard'] < 0.0
        assert robot.speed[1] < 0.0        # the robot turns away from the line
    drive(scenario, **NO_COURSE)


def test_brake_zone_bars_do_not_trigger_yellow_line_guard(drive):  # noqa: F811
    def scenario(robot):
        image = draw_road()
        for row in range(330, 415, 22):
            image[row:row + 10, 150:490] = YELLOW
        robot.enable()
        robot.node.yellow_memory.update(straight_line(0.02, start=0.20, end=0.40), (0.0, 0.0, 0.0), robot.clock.now)
        run_frames(robot, image, count=2)
        assert robot.node.last_brake_frac >= 0.15
        assert len(robot.node.yellow_points) == 0
        assert robot.status['guard'] == 0.0
    drive(scenario, checkpoints=False, enable_brake_stop=True)


def test_start_linear_boost_only_on_clear_start_straight(drive):  # noqa: F811
    def scenario(robot):
        image = draw_road()
        run_frames(robot, image, count=2)
        robot.node.bend_v = 0.42
        robot.node.tick()
        assert robot.speed[0] > 0.34
        # Approaching the yellow braking zone drops cruise back to max_linear.
        bars = image.copy()
        for row in range(330, 415, 22):
            bars[row:row + 10, 150:490] = YELLOW
        run_frames(robot, bars, count=1)
        assert robot.node.last_brake_frac >= 0.05
        assert robot.speed[0] <= 0.34 + 1e-6
        # After leaving start_and_brake, speed stays capped at max_linear.
        robot.node.last_brake_frac = 0.0
        robot.node.course.state = 'blocks'
        robot.node.brake.reset('done')
        robot.node.bend_v = 0.42
        run_frames(robot, image, count=2)
        assert robot.speed[0] <= 0.34 + 1e-6
    drive(scenario, checkpoints=True, wait_for_green=False, enable_brake_stop=True, max_linear=0.34, start_linear=0.42)


@pytest.mark.parametrize('stop_off_lane', [False, True])
def test_node_stops_after_crossing_a_line_only_if_asked_to(drive, stop_off_lane):  # noqa: F811
    def scenario(robot):
        run_frames(robot, draw_road())
        assert robot.speed[0] > 0.0
        for _ in range(3):
            robot.node.off_lane.update(True, 0, robot.clock.now)
        robot.node.tick()
        assert (robot.speed == (0.0, 0.0)) == stop_off_lane
        assert (robot.status['reason'] == 'line_crossed') == stop_off_lane
    drive(scenario, stop_off_lane=stop_off_lane, **NO_COURSE)


def test_lines_crossed_by_a_manoeuvre_do_not_stop_the_robot_later(drive):  # noqa: F811
    def scenario(robot):
        run_frames(robot, draw_road())
        robot.node.off_lane.off_lane = True              # the yellow line was crossed on the way in
        robot.node.course.step = lambda *args, **seen: (0.05, 0.0)  # a parking manoeuvre is in control
        run_frames(robot, draw_road(), count=1)
        robot.node.course.step = lambda *args, **seen: None      # back to lane following
        run_frames(robot, draw_road())
        assert robot.speed[0] > 0.0
    drive(scenario, checkpoints=True, wait_for_green=False, enable_brake_stop=False, stop_off_lane=True)


def test_short_range_pose_follows_the_gyro():
    pose = ShortRangePose()
    for i in range(41):                      # 2 s at 0.2 m/s, turning left 45 degrees per second
        pose.update(0.2, np.pi / 4, 0.05 * i)
    radius = 0.2 / (np.pi / 4)
    assert np.allclose(pose.pose, (radius, radius, np.pi / 2), atol=0.002)
    pose.update(0.0, 0.0, 60.0)              # a long gap must not be driven through
    assert np.allclose(pose.pose, (radius, radius, np.pi / 2), atol=0.002)


def tilted(rows_down):
    """The start straight seen by a camera that is tilted by this many picture rows."""
    return np.roll(draw_road(), rows_down, axis=0)


@pytest.mark.parametrize('rows', [-6, 0, 8])
def test_camera_tilt_is_measured_while_waiting(drive, rows):  # noqa: F811
    def scenario(robot):
        for _ in range(12):
            robot.node.on_image(SimpleNamespace(image=tilted(rows), header=None))
            robot.clock.now += 0.05
        assert robot.node.detector.lane_width_y0 == pytest.approx(245.4 + rows, abs=1.0)
        right = robot.node.scanner.scan(tilted(rows)).white_far
        assert np.allclose(right[:, 1], -0.325, atol=0.015)   # the line is where it really is
    drive(scenario, **NO_COURSE)


def test_camera_tilt_is_not_learned_from_a_narrow_lane():
    detector = LaneDetector()
    finder, view = HorizonFinder(detector), RoadScanner(detector).scan(draw_road(0.20, -0.20))
    assert all(finder.add(view.pairs) is None for _ in range(20))


def test_gyro_error_at_rest_is_removed():
    pose = ShortRangePose()
    for i in range(200):                     # 10 s standing: the gyro says we turn
        pose.update(0.0, 0.014, 0.05 * i)
    before = pose.pose[2]
    for i in range(200, 400):                # 10 s straight on
        pose.update(0.2, 0.014, 0.05 * i)
    assert abs(pose.pose[2] - before) < 0.01
