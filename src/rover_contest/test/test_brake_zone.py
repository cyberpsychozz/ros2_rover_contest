"""Stopping inside the braking zone."""
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest

from rover_contest.brake_zone import BrakeConfig, BrakeStop, last_bar
from rover_contest.lane_follower import LaneDetector
from rover_contest.stopping import StandTimer, speed_to_stop


def measure(image, horizon):
    hsv = cv.cvtColor(image, cv.COLOR_BGR2HSV)
    return last_bar(LaneDetector().line_masks(image, hsv)[0], hsv[:, :, 2], horizon)


# Strips cut out of recorded pictures. The bars are 6.3 cm apart on the track, and by that count
# the last bar is 0.49 m and 0.37 m away.
@pytest.mark.parametrize('name, horizon, distance', [('bars_1523_66', 253, 0.49), ('bars_hand_77', 244.5, 0.37)])
def test_last_bar_on_real_pictures(name, horizon, distance):
    image = np.full((480, 640, 3), 90, np.uint8)
    image[240:, 285:355] = cv.imread(str(Path(__file__).parent / 'data' / f'{name}.png'))
    assert measure(image, horizon) == pytest.approx(distance, abs=0.02)


def test_no_bar_on_plain_road():
    assert measure(np.full((480, 640, 3), (125, 80, 35), np.uint8), 245.4) is None


def test_robot_slows_down_before_it_stops():
    assert speed_to_stop(1.0, 0.30, 0.10, 0.30) == 0.30
    assert 0.10 < speed_to_stop(0.30, 0.15, 0.10, 0.30) < 0.30
    assert speed_to_stop(0.12, 0.10, 0.10, 0.30) == 0.10
    assert speed_to_stop(0.08, 0.10, 0.10, 0.30) == 0.0
    assert speed_to_stop(0.25, 0.30, 0.10, 0.30) == 0.0     # faster needs more room


def brake_in(bars, speed_of=lambda limit: limit, frames=3, seconds=30.0):
    """Drive on a perfect robot. bars(travelled) is what the camera measures. Returns (stopped at, stood, brake)."""
    brake, now, travelled, stood = BrakeStop(BrakeConfig()), 0.0, 0.0, 0.0
    for _ in range(frames):
        brake.see(0.3, bars(0.0))
    assert brake.state == 'approach'
    while brake.state != 'done' and now < seconds:
        limit = brake.step(now, speed_of(brake.limit))
        brake.see(0.3, bars(travelled))
        travelled += 0.05 * (limit or 0.0)
        stood += 0.05 * (limit == 0.0)
        now += 0.05
    return travelled, stood, brake


def test_stop_place_follows_the_last_bar():
    near, _, _ = brake_in(lambda x: 0.40 - x if x < 0.2 else None)
    far, stood, _ = brake_in(lambda x: 0.50 - x if x < 0.3 else None)
    assert far - near == pytest.approx(0.10, abs=0.02)
    assert stood == pytest.approx(BrakeConfig().brake_hold_s, abs=0.15)


def test_a_picture_without_the_last_bar_changes_nothing():
    good, _, _ = brake_in(lambda x: 0.50 - x if x < 0.3 else None)
    pictures = iter(range(10 ** 6))
    flicker, _, _ = brake_in(lambda x: (0.50 if next(pictures) % 3 else 0.375) - x if x < 0.3 else None)
    assert flicker == pytest.approx(good, abs=0.02)
    # the very first measurement is one bar short: corrected by the next one
    pictures = iter(range(10 ** 6))
    late, _, _ = brake_in(lambda x: (0.50 if next(pictures) > 4 else 0.4375) - x if x < 0.3 else None)
    assert late == pytest.approx(good, abs=0.02)


def test_stops_even_if_no_bar_was_measured_and_the_wheels_are_silent():
    travelled, stood, brake = brake_in(lambda x: None, speed_of=lambda limit: None)
    assert brake.state == 'done' and 0.2 < travelled < BrakeConfig().brake_blind_m
    assert stood >= BrakeConfig().brake_hold_s


def test_goes_on_if_the_wheels_always_report_movement():
    brake = BrakeStop(BrakeConfig())
    brake.state, brake.hold_since = 'holding', 0.0
    assert brake.step(4.0, 0.05) is not None and brake.state == 'holding'
    brake.step(4.6, 0.05)
    assert brake.state == 'done'


def test_one_yellow_picture_is_not_a_zone():
    brake = BrakeStop(BrakeConfig())
    for share in (0.3, 0.3, 0.1, 0.3, 0.3):
        assert not brake.see(share, 0.4)
    assert brake.state == 'armed' and brake.step(1.0, 0.3) is None


def test_stand_timer():
    timer = StandTimer()
    assert timer.update(1.0, 0.1) == 0.0 and timer.update(2.0, 0.01) == 0.0
    assert timer.update(3.5, -0.01) == 1.5 and timer.update(4.0, 0.1) == 0.0
