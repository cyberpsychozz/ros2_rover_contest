import numpy as np
import pytest

from rover_contest.checkpoint_course import PRACTICE_STAGES, CheckpointConfig, CheckpointCourse



class Lap:
    """Feeds a course with one step every 0.1 s."""

    def __init__(self, **config):
        self.course = CheckpointCourse(CheckpointConfig(**config), wait_for_green=False)
        self.time = self.x = 0.0

    def drive(self, metres=0.0, seconds=0.1, **seen):
        steps = max(1, int(round(max(metres / 0.05, seconds / 0.1))))
        for _ in range(steps):
            self.time += 0.1
            self.x += metres / steps
            command = self.course.step(self.time, (self.x, 0.0, 0.0), self.time, **{'brake_done': True, **seen})
        return command

    @property
    def state(self):
        return self.course.state


def test_every_station_in_order():
    lap = Lap()
    lap.drive(brake_done=False)
    assert lap.state == 'start_and_brake'
    lap.drive()
    assert lap.state == 'blocks'
    for passed in (1, 2):
        lap.drive(0.5, blocks_passed=passed)
        assert lap.state == 'blocks' and lap.course.blocks_passed == passed
    lap.drive(blocks_passed=3)
    assert lap.state == 'seek_parking'
    lap.course.change('gate_approach', lap.time)       # parked; tested on its own
    lap.drive(5.0, gate='looking')
    lap.drive(gate='approach')
    assert lap.state == 'gate_approach'
    lap.drive(gate='holding')
    assert lap.state == 'gate_wait'
    lap.drive(seconds=200, gate='holding')             # a closed arm: wait for as long as it takes
    assert lap.state == 'gate_wait'
    assert lap.drive(gate='done') is None
    assert lap.state == 'finish'
    assert lap.drive(2.0) is None
    assert lap.drive(finished=True) == (0.0, 0.0)
    assert lap.state == 'done' and lap.course.missed == []
    assert lap.drive(1.0) == (0.0, 0.0)


def test_nothing_seen_at_all_still_reaches_the_end():
    """Every station is missed. The robot must keep following the lane until the finish is behind it."""
    lap = Lap()
    stages = []
    while lap.state != 'done':
        command = lap.drive(0.05, brake_done=False)
        stages += [lap.state] if lap.state not in stages[-1:] else []
        assert command is None or lap.state == 'done'
        assert lap.x < 40
    assert stages == ['start_and_brake', 'blocks', 'seek_parking', 'gate_approach', 'finish', 'done']
    assert lap.course.missed == ['brake_zone', 'blocks', 'parking', 'gate', 'finish_squares']


def test_gate_is_handled_although_the_parking_failed():
    lap = Lap(parking_limit_m=8.0)              # the bays were never recognised
    lap.drive(blocks_passed=3)
    lap.drive(0.1, blocks_passed=3)
    assert lap.state == 'seek_parking' and not lap.course.watch_gate
    lap.drive(4.5)
    assert lap.course.watch_gate                       # far enough from the blocks: the gate may come
    lap.drive(gate='approach')
    assert lap.state == 'gate_approach' and lap.course.missed == ['parking']
    lap.drive(gate='holding')
    lap.drive(gate='done')
    assert lap.state == 'finish'


def test_parking_can_be_switched_off():
    lap = Lap(enable_parking=False)
    lap.drive(blocks_passed=3)
    lap.drive(blocks_passed=3)
    for _ in range(40):
        lap.drive(0.1)
        assert not lap.course.watch_bays
    lap.drive(0.4)
    assert lap.state == 'gate_approach'


def test_bays_are_looked_for_in_their_window_only():
    lap = Lap()
    lap.drive(blocks_passed=3)
    lap.drive(blocks_passed=3)
    assert not lap.course.watch_bays
    lap.drive(1.8)
    assert lap.course.watch_bays
    lap.drive(2.6)
    assert lap.state == 'gate_approach' and lap.course.missed == ['parking'] and not lap.course.watch_bays


@pytest.mark.parametrize('states, missed', [
    (('enter', 'hold', 'exit', 'done'), []), (('enter', 'exit', 'search', 'enter', 'hold', 'exit', 'done'), []),
    (('failed',), ['parking']), (('enter', 'exit', 'failed'), ['parking'])])
def test_the_lap_goes_on_whatever_the_parking_did(states, missed):
    lap = Lap(start_stage='seek_parking')
    for state in states:
        assert lap.drive(parking=state) is None
        assert (lap.state == 'parking') == (state in ('enter', 'hold', 'exit'))
    assert lap.state == 'gate_approach' and lap.course.missed == missed


def test_gate_is_not_skipped_while_the_robot_is_stopping_there():
    lap = Lap()
    lap.drive(blocks_passed=3)
    lap.drive(blocks_passed=3)
    lap.course.change('gate_approach', lap.time)
    lap.drive(9.5, gate='approach')
    assert lap.state == 'gate_approach'
    lap.drive()
    assert lap.state == 'finish' and lap.course.missed == ['gate']


def test_obstacles_are_only_driven_round_near_the_blocks():
    lap = Lap()
    assert lap.course.allow_avoidance
    lap.drive(blocks_passed=3)
    lap.drive(0.5, blocks_passed=3)
    assert lap.state == 'seek_parking' and lap.course.allow_avoidance   # still beside the last block
    lap.drive(1.0)
    assert not lap.course.allow_avoidance
    for state in ('gate_approach', 'gate_wait', 'finish'):
        lap.course.change(state, lap.time)
        assert not lap.course.allow_avoidance


@pytest.mark.parametrize('stage', PRACTICE_STAGES)
def test_practice_can_begin_at_any_station(stage):
    course = CheckpointCourse(CheckpointConfig(start_stage=stage))
    assert course.state == 'wait_green'
    course.go()
    course.step(0.0, (0, 0, 0), 0, True)
    assert course.state == stage
    assert course.watch_gate == (stage in ('seek_parking', 'gate_approach'))
    with pytest.raises(ValueError):
        CheckpointConfig(start_stage='gate')


def test_distance_is_measured_from_start_not_boot():
    course = CheckpointCourse(CheckpointConfig(), wait_for_green=False)

    def tick(now, x, y=0.0):
        course.step(now, (x, y, 0.0), now, False)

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
        return self.course.step(self.time, (x, y, yaw), self.frame, brake, green)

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


def test_odometry_jump_does_not_count_as_distance():
    course = CheckpointCourse(CheckpointConfig(), wait_for_green=False)

    def tick(stamp, x):
        return course.step(stamp * 0.1, (x, 0.0, 0.0), stamp, True)

    tick(0, 0.0)
    assert tick(1, 2.0) is None
    assert course.distance_m == 0.0
    for stamp, x in enumerate((2.15, 2.30, 2.45), start=2):
        tick(stamp, x)
    assert np.isclose(course.distance_m, 0.45)
