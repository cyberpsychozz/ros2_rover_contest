"""Gate and finish: the marks on real pictures, then the waiting logic."""
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest

from rover_contest.gate import FinishLine, GateStop
from rover_contest.lane_follower import LaneDetector
from rover_contest.marks import Flag, find_finish, find_flag, find_stop_line, px_per_m, view_from_above

DATA = Path(__file__).parent / 'data'
HAND, RUN = 244.5, 253.0        # camera horizon in hand_walk and in run_20261225_152319
EMPTY = np.empty((0, 2))
PX = px_per_m(LaneDetector())


def look(name, horizon=HAND):
    image = cv.imread(str(DATA / f'{name}.jpg'))
    above = view_from_above(image, LaneDetector(lane_width_y0=horizon))
    return find_stop_line(above), find_finish(above), find_flag(image, horizon)


@pytest.mark.parametrize('name, line_m', [('gate_far', 0.60), ('gate_near', 0.30)])
def test_stop_line_and_flag_on_real_pictures(name, line_m):
    line, finish, flag = look(name)
    assert line == pytest.approx(line_m, abs=0.03)
    assert finish is None
    assert flag.size_px >= 10 and flag.below_px > -5 and abs(flag.across_px) < 60


@pytest.mark.parametrize('name, horizon, finish_m', [('finish_a', HAND, 0.36), ('finish_b', RUN, 0.52)])
def test_finish_squares_on_real_pictures(name, horizon, finish_m):
    line, finish, flag = look(name, horizon)
    assert finish == pytest.approx(finish_m, abs=0.03)
    assert line is None and flag is None


def test_blocks_are_no_marks():
    assert look('no_mark') == (None, None, None)


def test_arm_down_and_arm_up_on_real_pictures():
    closed, lifting = look('gate_wait')[2], look('gate_lifting')[2]
    assert closed.height(0.195) < 0.12                    # the lidar measured 0.195 m to the arm here
    assert lifting is None or lifting.height(0.195) > 0.20


def flag_at(height, arm_m=0.62):
    """The flag as the camera sees it when the arm is arm_m ahead of the axle."""
    depth = arm_m - 0.065
    return Flag(0.05 * PX / depth, (0.103 - height) * 24.8 / 0.103 / depth, 20)


CLOSED, OPEN = flag_at(0.08), flag_at(0.35)


class Approach:
    """A robot that does what GateStop says, with 15 pictures and 20 steps per second."""

    def __init__(self, line_m=0.75):
        self.gate = GateStop()
        self.gate.look()
        self.line_m, self.speed, self.time = line_m, 0.20, 0.0

    def run(self, seconds, flag=CLOSED, scan=EMPTY, line=True):
        for _ in range(int(round(seconds / 0.05))):
            self.time += 0.05
            seen = self.line_m if line and 0.19 < self.line_m < 0.62 else None
            self.gate.see(self.time, seen, flag, scan, PX)
            limit = self.gate.step(self.time, self.speed)
            wanted = 0.20 if limit is None else min(limit, 0.20)
            self.speed = max(wanted, self.speed - 0.05 / 0.9 * 0.20) if wanted < self.speed else wanted
            self.line_m -= self.speed * 0.05
        return self.gate.state


def test_stops_before_the_line_waits_and_goes_when_the_arm_is_up():
    robot = Approach()
    assert robot.run(5.0) == 'holding'
    assert robot.speed == 0.0 and 0.03 < robot.line_m - 0.10 < 0.25
    assert robot.run(60.0) == 'holding'                    # closed: never go
    assert robot.run(0.6, OPEN) == 'holding'               # one second must pass
    assert robot.run(0.1, CLOSED) == 'holding'             # it came down again: start over
    assert robot.run(0.9, None) == 'holding'
    assert robot.run(0.3, None) == 'done'


def test_does_not_wait_forever_when_the_arm_is_open_on_arrival():
    robot = Approach()
    assert robot.run(5.0, None) == 'holding'
    assert robot.run(6.0, None) == 'done'


def test_lidar_alone_keeps_the_gate_closed():
    robot = Approach()
    robot.run(5.0, None)
    flag = np.array([[robot.line_m + 0.40, y] for y in (0.05, 0.06, 0.07)])
    assert robot.run(20.0, None, scan=flag) == 'holding'
    assert robot.run(1.5, None) == 'done'


def test_open_vertical_arm_at_the_post_does_not_keep_gate_closed():
    robot = Approach()
    assert robot.run(5.0, CLOSED) == 'holding'
    depth = robot.line_m + 0.40 - 0.065
    # Lifted arm standing vertically on the right gate post: low height, outside gate_half_width_m.
    post_flag = Flag(-0.20 * PX / depth, (0.103 - 0.05) * 24.8 / 0.103 / depth, 18)
    assert post_flag.height(depth) < 0.10
    assert abs(post_flag.left(depth, PX)) == pytest.approx(0.20, abs=0.01)
    assert robot.run(1.5, post_flag) == 'done'


def test_line_not_seen_is_worked_out_from_the_arm():
    robot = Approach(line_m=0.70)
    arm = np.array([[1.05, y] for y in (0.05, 0.06, 0.07)])
    robot.run(0.1, flag_at(0.08, 1.1), scan=arm, line=False)
    assert robot.gate.state == 'approach'
    assert robot.gate.line_m == pytest.approx(0.65, abs=0.03)


def test_flag_far_ahead_only_slows_down():
    robot = Approach(line_m=2.0)
    robot.run(0.1, flag_at(0.08, 1.5))
    assert robot.gate.state == 'looking' and robot.gate.step(robot.time, 0.3) == 0.20
    assert robot.gate.step(robot.time + 1.5, 0.3) is None


def test_finish_is_reached_when_the_axle_is_behind_the_squares():
    finish = FinishLine()
    finish.see(0.0, 0.50)
    assert not finish.step(9.0, 0.3)                       # one picture is not enough
    finish.see(10.0, 0.40)
    finish.see(10.1, 0.37)                                 # then the squares are under the robot
    crossed = [finish.step(10.1 + 0.1 * i, 0.3) for i in range(1, 30)]
    assert crossed.index(True) == pytest.approx((0.37 + 0.15) / 0.03, abs=1.5)
