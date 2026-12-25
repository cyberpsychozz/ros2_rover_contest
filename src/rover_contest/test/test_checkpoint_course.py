from math import pi

import numpy as np

from rover_contest.checkpoint_course import CheckpointConfig, CheckpointCourse


EMPTY = np.empty((0, 2))


def test_three_distinct_passes_and_full_checkpoint_sequence():
    cfg = CheckpointConfig(
        block_pass_margin_m=0.12,
        parking_search_start_m=0.25, parking_search_limit_m=0.7,
        gate_search_start_m=0.25, gate_search_limit_m=0.7, finish_distance_m=0.3,
    )
    course = CheckpointCourse(cfg, wait_for_green=False)
    time = 0.0

    def tick(x, y=0.0, yaw=0.0, *, scan=EMPTY, blue=0.0, brake=True, clear=False, stamp=None):
        nonlocal time
        time += 0.1
        stamp = time if stamp is None else stamp
        return course.step(time, (x, y, yaw), 0.0, 0.0, scan, stamp, stamp, blue, brake, clear)

    tick(0.0, brake=False)
    assert course.state == 'start_and_brake'
    tick(0.0)
    assert course.state == 'blocks'
    for i, block_x in enumerate((0.3, 0.8, 1.3)):
        before = block_x - 0.3
        block = np.array([[0.29, 0.10], [0.30, 0.11], [0.31, 0.12]])
        for _ in range(3):
            tick(before, scan=block)
        assert course.blocks_passed == i
        for x in np.linspace(before, block_x + 0.13, 5)[1:]:
            tick(x)
        assert course.blocks_passed == i + 1
        # A reappearing return near the last block does not start a new count.
        if i < 2:
            for _ in range(4):
                tick(x, scan=block - [0.18, 0])
            assert course.block is None
            tick(before + 0.5)

    assert course.state == 'seek_parking'
    tick(1.58, blue=0.8)
    tick(1.70, blue=0.8)
    tick(1.70, blue=0.8)
    assert course.state == 'seek_parking'
    assert tick(1.70, blue=0.8) == (0.0, 0.0)
    assert course.state == 'parking_inspect'

    occupied_x = cfg.parking_first_bay_m + cfg.parking_bay_spacing_m
    occupied_bay = np.array([[occupied_x + d, cfg.parking_occupied_lateral_m]
                             for d in (-0.06, -0.02, 0.02, 0.06)])
    for _ in range(4):
        tick(1.70, scan=EMPTY)
    assert course.state == 'parking_inspect'
    for _ in range(3):
        tick(1.70, scan=occupied_bay)
    assert course.bay == 0
    bay_x = 1.70 + cfg.parking_first_bay_m
    for x in np.linspace(1.70, bay_x, 8)[1:]:
        tick(x)
    assert course.state == 'parking_turn_in'
    tick(bay_x, yaw=pi / 2)
    assert tick(bay_x, yaw=pi / 2)[0] > 0
    for y in np.linspace(0, cfg.parking_depth_m, 6)[1:]:
        tick(bay_x, y, pi / 2)
    assert course.state == 'parking_hold'
    time += 2.2
    tick(bay_x, cfg.parking_depth_m, pi / 2)
    assert tick(bay_x, cfg.parking_depth_m, pi / 2)[0] < 0
    for y in np.linspace(cfg.parking_depth_m, 0, 6)[1:]:
        tick(bay_x, y, pi / 2)
    tick(bay_x)
    assert course.state == 'gate_approach'

    tick(bay_x + 0.15)
    gate_x = bay_x + 0.30
    gate = np.array([[0.25, -0.10], [0.25, 0.0], [0.25, 0.1]])
    for _ in range(3):
        assert tick(gate_x, scan=gate) == (0.0, 0.0)
    assert course.state == 'gate_wait'
    for _ in range(6):
        assert tick(gate_x) == (0.0, 0.0)
    assert course.state == 'gate_wait'
    for _ in range(6):
        tick(gate_x, clear=True, stamp=0.0)
    assert course.state == 'gate_wait'
    for _ in range(5):
        tick(gate_x, clear=True)
    assert course.state == 'finish'
    for x in (gate_x + 0.15, gate_x + 0.31):
        terminal_cmd = tick(x)
    assert terminal_cmd == (0.0, 0.0)
    assert course.state == 'done'
    assert tick(gate_x + 0.31) == (0.0, 0.0)


def test_closed_gate_timeout_latches_stop():
    course = CheckpointCourse(CheckpointConfig(gate_wait_timeout_s=1.0))
    course.change('gate_wait', 0.0)
    scan = np.array([[0.25, -0.02], [0.25, 0.02]])
    assert course.step(1.1, (0, 0, 0), 0, 0, scan, 1, 1, 0, True, True) == (0.0, 0.0)
    assert course.fault == 'gate_open_unconfirmed'
    assert course.step(2.0, (0, 0, 0), 0, 0, EMPTY, 2, 2, 0, True, True) == (0.0, 0.0)


def test_distance_is_measured_from_start_not_boot():
    course = CheckpointCourse(CheckpointConfig(), wait_for_green=False)

    def tick(now, x, y=0.0):
        course.step(now, (x, y, 0.0), 0.0, 0.0, EMPTY, now, now, 0.0, False, False)

    # Odometry may read anything by the time the rover is placed on the line.
    tick(1.0, 5.0, -3.0)
    assert course.distance_m == 0.0
    tick(1.1, 5.1, -3.0)
    assert np.isclose(course.distance_m, 0.1)

    # Carried back to the line and started again: distance begins at zero.
    course.reset()
    tick(20.0, 9.0, 2.0)
    assert course.distance_m == 0.0
    assert course.state == 'start_and_brake'
    tick(20.1, 9.1, 2.0)
    assert np.isclose(course.distance_m, 0.1)


class Waiting:
    """A course standing at the start line, fed with one camera frame per look()."""

    def __init__(self, **kwargs):
        self.course = CheckpointCourse(CheckpointConfig(), **kwargs)
        self.time = 0.0
        self.frame = 0

    def tick(self, green=False, x=0.0, y=0.0, yaw=0.0, brake=False):
        self.time += 0.05
        return self.course.step(self.time, (x, y, yaw), 0.0, 0.0, EMPTY, self.time, self.frame,
                                0.0, brake, False, green)

    def look(self, green=False, **kwargs):
        self.frame += 1
        return self.tick(green, **kwargs)


def test_stands_still_without_green_and_never_times_out():
    start = Waiting()
    for _ in range(50):
        assert start.look(green=False) == (0.0, 0.0)
    start.time += 3600.0
    assert start.look(green=False) == (0.0, 0.0)
    assert start.course.state == 'wait_green'
    assert start.course.fault == ''


def test_starts_after_three_new_green_frames():
    start = Waiting()
    assert start.look(green=True) == (0.0, 0.0)
    # The control loop is faster than the camera: the same frame counts once.
    for _ in range(10):
        assert start.tick(green=True) == (0.0, 0.0)
    assert start.course.green_frames == 1
    assert start.look(green=True) == (0.0, 0.0)
    assert start.look(green=True) is None  # None means "follow the lane"
    assert start.course.state == 'start_and_brake'


def test_other_frame_or_stale_sensors_reset_green_count():
    start = Waiting()
    start.look(green=True)
    start.look(green=True)
    start.look(green=False)
    assert start.course.green_frames == 0
    start.look(green=True)
    start.look(green=True)
    start.course.invalidate_observations()
    # The frame counted before the gap must not be counted again after it.
    assert start.tick(green=True) == (0.0, 0.0)
    assert start.course.green_frames == 0
    start.look(green=True)
    assert start.look(green=True) == (0.0, 0.0)
    assert start.look(green=True) is None


def test_moving_while_waiting_is_ignored_and_distance_starts_at_zero():
    start = Waiting()
    # Drift, a jump, and being carried around and turned.
    for x, y, yaw in ((0, 0, 0), (0.02, 0.01, 0.1), (40.0, -7.0, 3.0), (-5.0, 2.0, -1.5)):
        assert start.look(x=x, y=y, yaw=yaw) == (0.0, 0.0)
    assert start.course.fault == ''
    assert start.course.distance_m == 0.0
    for _ in range(3):
        start.look(green=True, x=9.0, y=2.0)
    assert start.course.state == 'start_and_brake'
    assert start.course.distance_m == 0.0
    start.look(x=9.1, y=2.0)
    assert np.isclose(start.course.distance_m, 0.1)


def test_wait_for_green_false_drives_at_once():
    start = Waiting(wait_for_green=False)
    assert start.look(green=False) is None
    assert start.course.state == 'start_and_brake'


def test_manual_go_starts_without_green_and_from_zero():
    start = Waiting()
    start.look(x=3.0)
    start.course.go()
    assert start.tick(x=5.0) is None
    assert start.course.state == 'start_and_brake'
    assert start.course.distance_m == 0.0


def test_manual_go_is_not_kept_for_later():
    start = Waiting()
    start.course.go()
    start.course.invalidate_observations()  # sensors dropped out before the next step
    assert start.look() == (0.0, 0.0)
    start.course.go()
    start.course.reset()  # control was switched off and on again
    assert start.look() == (0.0, 0.0)
    assert start.course.state == 'wait_green'


def test_odometry_jump_cannot_count_a_block_as_passed():
    course = CheckpointCourse(CheckpointConfig(block_pass_margin_m=0.12), wait_for_green=False)
    block = np.array([[0.29, 0.10], [0.30, 0.11], [0.31, 0.12]])

    def tick(stamp, x, scan=EMPTY):
        return course.step(stamp * 0.1, (x, 0.0, 0.0), 0.0, 0.0,
                           scan, stamp, stamp, 0.0, True, False)

    tick(0, 0.0)
    for stamp in range(1, 4):
        tick(stamp, 0.0, block)
    assert course.block is not None
    assert tick(4, 2.0) is None
    assert course.distance_m == 0.0
    assert course.blocks_passed == 0
    assert course.state == 'blocks'

    for stamp, x in enumerate((2.15, 2.30, 2.45), start=5):
        tick(stamp, x)
    assert np.isclose(course.distance_m, 0.45)
    assert course.blocks_passed == 1
