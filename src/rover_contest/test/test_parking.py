"""Parking: the bays on real pictures, the choice of the bay, and whole manoeuvres in the simulator."""
from math import cos, pi, sin
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest

from rover_contest.bays import BAY_M, find_bay_centre, find_bay_marks
from rover_contest.block_gap import Lane, fit_lane
from rover_contest.lane_follower import LaneDetector, RoadScanner
from rover_contest.marks import px_per_m
from rover_contest.parking import Parking
from rover_contest.track import local_points, world_points

from track_sim import World, picture

DATA = Path(__file__).parent / 'data'
HORIZON = 244.5       # of the hand_walk recording
EMPTY = np.empty((0, 2))


def marks(name):
    image = cv.imread(str(DATA / f'{name}.jpg'))
    detector = LaneDetector(lane_width_y0=HORIZON)
    view = RoadScanner(detector).scan(image)
    lane = fit_lane(view.yellow_far, view.white_far)
    return find_bay_marks(image, lane, HORIZON, px_per_m(detector))


def test_bays_on_real_pictures():
    end, divider = marks('bays_divider')
    assert end - divider == pytest.approx(BAY_M, abs=0.06)       # 53 cm on the track map
    assert marks('bays_far')[0] == pytest.approx(1.23, abs=0.05)
    assert marks('bays_near')[0] == pytest.approx(0.92, abs=0.05)
    assert marks('bays_none') == (None, None)


def test_middle_of_the_bay_in_front_of_the_robot():
    for x, y, yaw in ((-0.72, 0.25, pi / 2), (-0.65, 0.20, 1.40), (-1.20, 0.30, 1.75)):
        image = picture(World(occupied='right' if x < -1 else 'left'), (x, y, yaw), np.random.default_rng(0))
        ahead, left = find_bay_centre(image, 245.4, px_per_m(LaneDetector()))
        found = x + ahead * cos(yaw) - left * sin(yaw)
        assert found == pytest.approx(-1.215 if x < -1 else -0.685, abs=0.03)


FRAME = np.array([2.0, 1.0, 0.4])       # far end of the bays somewhere in the frame of the wheels
FULL = {bay: [(-BAY_M * (1.5 - bay) + dx, 0.75 + dy) for dx in (-0.06, 0.0, 0.06) for dy in (-0.05, 0.05)]
        for bay in (0, 1)}


class Robot:
    """Drives exactly as Parking says, 20 steps per second, along the lane or on its own way."""

    def __init__(self, *occupied, along=-1.5):
        self.parking = Parking()
        self.occupied = [point for bay in occupied for point in FULL[bay]]
        self.pose = np.array([*world_points([[along, 0.0]], FRAME)[0], FRAME[2]])
        self.v = self.w = self.time = 0.0
        self.deepest = 0.0
        self.seen_states = []

    @property
    def place(self):
        return local_points([self.pose[:2]], FRAME)[0]

    def look(self):
        along, side = self.place
        turned = self.pose[2] - FRAME[2]
        if abs(turned) < 0.3 and 0.2 < -along < 1.3:
            self.parking.see(Lane(-turned, side), -along, None, self.pose)

    def run(self, seconds):
        for _ in range(int(seconds / 0.05)):
            self.time += 0.05
            self.look()
            scan = local_points(world_points(self.occupied, FRAME), self.pose) if self.occupied else EMPTY
            command = self.parking.step(self.time, self.pose, self.v, scan, True) or (0.30, None)
            v, w = command[0], 0.0 if command[1] is None else command[1]
            self.v += np.clip(v - self.v, -0.011, 0.011)        # rolls on for speed x 0.7 s or so
            self.w += 0.4 * (w - self.w)
            self.pose += 0.05 * np.array([self.v * cos(self.pose[2]), self.v * sin(self.pose[2]), self.w])
            if self.parking.state not in self.seen_states[-1:]:
                self.seen_states.append(self.parking.state)
            if self.parking.state == 'hold':
                self.held = self.place
            if self.parking.state in ('done', 'failed'):
                break
        return self.parking.state


@pytest.mark.parametrize('occupied', [0, 1])
def test_drives_into_the_free_bay_and_out_again(occupied):
    robot = Robot(occupied)
    assert robot.run(60) == 'done'
    assert robot.seen_states == ['search', 'enter', 'hold', 'exit', 'done']
    assert robot.parking.bay == 1 - occupied
    assert robot.held == pytest.approx([-BAY_M * (0.5 if occupied == 0 else 1.5), 0.82], abs=0.09)
    assert abs(robot.place[1]) < 0.10 and abs(robot.pose[2] - FRAME[2]) < 0.2      # in the lane, along it


def test_both_bays_occupied_is_given_up():
    robot = Robot(0, 1)
    assert robot.run(60) == 'failed'
    assert robot.seen_states == ['search', 'failed']


def test_marker_seen_late_sends_the_robot_to_the_other_bay():
    robot = Robot()                                    # the lidar sees nothing at first
    while robot.parking.state != 'enter':
        robot.run(0.05)
    assert robot.parking.bay == 0                      # unclear: the near bay is tried
    robot.occupied = [(x, y + 0.1) for x, y in FULL[0]]
    assert robot.run(90) == 'done'
    assert robot.seen_states == ['search', 'enter', 'exit', 'search', 'enter', 'hold', 'exit', 'done']
    assert robot.parking.bay == 1


def test_seen_too_late_for_the_near_bay_backs_up_first():
    robot = Robot(1, along=-0.75)
    assert robot.run(60) == 'done'
    assert robot.held[0] == pytest.approx(-BAY_M * 1.5, abs=0.09)


def test_first_choice_can_be_corrected_from_closer_by():
    robot = Robot(0, along=-1.35)
    while robot.parking.bay is None:
        robot.run(0.05)
    assert robot.parking.bay == 1
    robot.occupied = FULL[1]                            # the first scans were wrong
    robot.run(0.5)
    assert robot.parking.state == 'search' and robot.parking.bay == 0


def test_time_is_kept_for_the_gate():
    robot = Robot(0)
    while robot.parking.state != 'enter':
        robot.run(0.05)
    robot.parking.begun -= 60.0
    robot.run(0.05)
    assert robot.parking.state == 'exit'
    assert robot.run(30) == 'done'


def test_no_bays_no_manoeuvre():
    parking = Parking()
    for i in range(100):
        assert parking.step(0.1 * i, (0.0, 0.0, 0.0), 0.15, EMPTY, True) == (0.15, None)
    parking.see(Lane(0.0, 0.0), 1.0, None, (0.0, 0.0, 0.0))
    parking.see(Lane(0.0, 0.0), 0.4, None, (0.0, 0.0, 0.0))     # pictures that do not agree
    parking.see(Lane(0.0, 0.0), 0.7, None, (0.0, 0.0, 0.0))
    assert not parking.found and not parking.busy
