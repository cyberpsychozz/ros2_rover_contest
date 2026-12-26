"""Parts of a lap in the track simulator: the real node, drawn pictures, a model of the motors."""
import numpy as np
import pytest

from rover_contest import lane_follower
from rover_contest.lane_follower import LaneDetector, RoadScanner

from track_sim import YELLOW, World, drive_lap, motors, picture, place, points


@pytest.mark.parametrize('rover', ['as measured', 'weak battery', 'slow reports'])
def test_stops_inside_the_braking_zone(rover):
    notes, _ = drive_lap(World(), seconds=22, seed=1, rover=motors.ROVERS[rover], until=lambda lap: lap.pose[0] > 1.6)
    seconds, inside = notes['brake_at']
    assert 0.05 < inside < 0.31          # the axle, in the 36 cm long zone
    assert notes['brake_stop_s'] >= 1.0 and seconds < 12.0 and notes['line'] == []


def test_inside_of_the_zigzag_bend_is_recognised():
    """Where the yellow line turns away, picture rows cross it lengthwise. It must still be found."""
    world, pose = World(), (1.86, 1.48, 2.48)
    view = RoadScanner(LaneDetector()).scan(picture(world, pose, np.random.default_rng(0)))
    found = place(view.yellow, pose)
    assert found[:, 0].min() < 1.50                      # the top of the bend, not only the part before it
    kinds = [world.ground(found + shift)[0] == YELLOW for shift in np.array([(0, 0), (0, -.02), (-.02, 0), (0, .02)])]
    assert np.any(kinds, axis=0).mean() > 0.9            # and these points really are on the line


@pytest.mark.parametrize('seed, rover', [(0, 'as measured'), (1, 'slow reports'), (4, 'weak battery')])
def test_zigzag_without_touching_a_line(seed, rover):
    notes, lap = drive_lap(World(), seconds=40, seed=seed, start=(1.30, -1.74, 0.0), stage='blocks',
                           rover=motors.ROVERS[rover], until=lambda lap: lap.pose[1] > 1.2 and lap.pose[0] < 0.55)
    assert notes['line'] == [] and lap.pose[0] < 0.6


def drive_gate(monkeypatch, blind=(), **world):
    """From the parking straight through the gate to the finish. blind: what the camera does not find."""
    for name in blind:
        monkeypatch.setattr(lane_follower, name, lambda *args: None)
    return drive_lap(World(**world), {'checkpoints': True, 'start_stage': 'gate_approach'}, seconds=60,
                     start=(-0.5, 0.04, 0.0))[0]


@pytest.mark.parametrize('blind, world', [
    ((), {}), ((), {'gate': 'open'}), (('find_stop_line',), {}), (('find_flag',), {'flag': False}),
    (('find_finish',), {}), (('find_stop_line', 'find_flag'), {})])
def test_gate_and_finish(monkeypatch, blind, world):
    notes = drive_gate(monkeypatch, blind, **world)
    assert notes['hit'] == [] and notes['line'] == []
    assert notes['passed_gate'] and notes['stopped_after_finish'] and 0.1 < notes['stop_after_m'] < 1.6
    if world.get('gate') != 'open' and len(blind) < 2:
        assert 0.05 < notes['gate_stop_m'] <= 0.40


@pytest.mark.parametrize('occupied, rover', [('left', 'as measured'), ('right', 'as measured'), ('right', 'slow reports')])
def test_parking_in_both_bays(occupied, rover):
    notes, lap = drive_lap(World(occupied=occupied), {'checkpoints': True, 'start_stage': 'seek_parking'}, seconds=60,
                           start=(-2.05, 0.45, -1.15), rover=motors.ROVERS[rover],
                           until=lambda lap: lap.pose[0] > 0.3 and lap.pose[1] < 0.4)
    assert notes['bay'] == ('right' if occupied == 'left' else 'left') and notes['park_s'] >= 2.0
    assert notes['hit'] == [] and notes['line'] == []
    assert lap.pose[0] > 0.3 and notes['stages'][-1][1] == 'gate_approach'


def test_whole_lap_collects_every_point():
    notes, _ = drive_lap(World('right', 'left'), seconds=200)
    assert points(notes, 'left') == 41 and notes['line'] == [] and notes['hit'] == []


def test_lap_goes_on_after_a_missed_parking():
    notes, _ = drive_lap(World(), {'parking_limit_m': 1.71}, seconds=120)
    assert notes['line'] == [] and notes['hit'] == [] and notes['blocks'] == 3
    assert [stage for _, stage in notes['stages']] == [
        'start_and_brake', 'blocks', 'seek_parking', 'gate_approach', 'gate_wait', 'finish', 'done']
    assert notes['passed_gate'] and notes['stopped_after_finish']
