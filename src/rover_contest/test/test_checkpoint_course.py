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
    course = CheckpointCourse(cfg)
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
    course = CheckpointCourse(CheckpointConfig())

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


def test_odometry_jump_cannot_count_a_block_as_passed():
    course = CheckpointCourse(CheckpointConfig(block_pass_margin_m=0.12))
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
