from pathlib import Path

import numpy as np
import pytest
import yaml

from rover_contest.mission import Mission
from rover_contest.perception import blocked
from rover_contest.track import Track


class Observations:
    signal = 'red'
    open = False

    def traffic_light(self, _pose):
        return self.signal

    def gate_open(self, _pose):
        return self.open


@pytest.fixture
def mission():
    config = Path(__file__).parents[1] / 'config' / 'track.yaml'
    return Mission(Track(yaml.safe_load(config.read_text(encoding='utf-8'))))


def test_green_confirmation_counts_unique_frames(mission):
    camera = Observations()
    empty_scan = np.empty((0, 2))
    pose = mission.track.spawn
    for frame in range(3):
        assert mission.step(frame, pose, 0, 0, empty_scan, camera, frame) == (0, 0)
    assert mission.state == 'wait_start'
    camera.signal = 'green'
    for _ in range(5):
        mission.step(3, pose, 0, 0, empty_scan, camera, 3)
    assert mission.state == 'wait_start'
    mission.step(4, pose, 0, 0, empty_scan, camera, 4)
    mission.step(5, pose, 0, 0, empty_scan, camera, 5)
    assert mission.state == 'to_brake'


def test_parking_derives_free_bay_from_observations(mission):
    occupied = np.array([[-1.22, 0.87 + step*0.01] for step in range(8)])
    mission.detect_bay(occupied)
    assert mission.bay == 1
    mission.detect_bay(occupied + [0.54, 0])
    assert mission.bay == 0


def test_gate_requires_visual_confirmation_and_clear_scan(mission):
    mission.change('wait_gate')
    mission.first_gate = 1.0
    mission.started_at = 0.0
    pose = np.array([-0.43, -0.88, np.pi])
    mission.progress = mission.track.gate
    camera = Observations()
    camera.open = True
    in_the_way = np.array([[0.59, 0.103], [0.59, 0.10], [0.59, 0.11]])
    for frame in (1, 2, 3):
        assert mission.step(frame, pose, 0, 0, in_the_way, camera, frame) == (0, 0)
    assert mission.state == 'wait_gate'
    mission.step(4, pose, 0, 0, np.empty((0, 2)), camera, 4)
    assert mission.state == 'to_finish'


def test_obstacle_is_checked_in_direction_of_motion():
    forward = np.array([[0.18, 0.09], [0.17, 0.08]])
    behind = np.array([[-0.252, -0.03], [-0.253, 0.02]])
    assert blocked(forward, 0.34)
    assert not blocked(forward, -0.20)
    assert blocked(behind, -0.20)
    assert not blocked(behind, 0.34)


def test_race_starts_without_green_when_disabled_or_manual_start():
    config = Path(__file__).parents[1] / 'config' / 'track.yaml'
    track = Track(yaml.safe_load(config.read_text(encoding='utf-8')))
    camera = Observations()
    camera.signal = 'red'
    empty_scan = np.empty((0, 2))
    pose = track.spawn

    auto_mission = Mission(track, mode='race', wait_for_green=False)
    auto_mission.step(0, pose, 0, 0, empty_scan, camera, 0)
    assert auto_mission.state == 'to_brake'

    manual_mission = Mission(track, mode='race', wait_for_green=True)
    manual_mission.step(0, pose, 0, 0, empty_scan, camera, 0)
    assert manual_mission.state == 'wait_start'
    manual_mission.start_now()
    manual_mission.step(1, pose, 0, 0, empty_scan, camera, 1)
    assert manual_mission.state == 'to_brake'
