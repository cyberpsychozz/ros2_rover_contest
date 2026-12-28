"""Driving through the gap beside a block: drawn cases, the recording of 2026-12-25 and whole passes."""
import json
from pathlib import Path

import numpy as np
import pytest

from rover_contest.block_gap import (
    HALF_LANE,
    HALF_WIDTH_M,
    Block,
    BlockPilot,
    Lane,
    StraightLane,
    drives_into,
    find_blocks,
    find_gap,
    fit_lane,
)
from rover_contest.lane_follower import ShortRangePose

from track_sim import World, drive_lap

EMPTY = np.empty((0, 2))


def line(lane, side, start=0.2, end=0.9, count=20):
    """Points on the left (+1) or right (-1) line of a lane, in base_link."""
    return np.array([lane.to_robot(s, side * HALF_LANE) for s in np.linspace(start, end, count)])


def box(lane, along, left, width=0.18):
    """The near face of a block as the lidar sees it; left is the middle of the block across the lane."""
    return np.array([lane.to_robot(along, left + d) for d in np.linspace(-width / 2, width / 2, 14)])


def test_lane_coordinates_go_there_and_back():
    lane = Lane(heading=0.3, offset=-0.1)
    points = np.array([(0.5, 0.2), (-0.1, -0.3)])
    back = np.array([lane.to_robot(*p) for p in lane.to_lane(points)])
    assert np.allclose(back, points)
    # We stand 10 cm right of the centre line, so a point beside us is measured from the centre.
    assert np.allclose(Lane(0.0, -0.1).to_lane((0.0, 0.3)), (0.0, 0.2))


def test_lane_is_found_from_both_lines_or_one_long_one():
    true = Lane(0.2, 0.08)
    for lines in ((line(true, 1), line(true, -1)), (line(true, 1), EMPTY), (EMPTY, line(true, -1))):
        found = fit_lane(*lines)
        assert (found.heading, found.offset) == pytest.approx((0.2, 0.08), abs=0.005)


def test_short_piece_of_one_line_only_helps_if_the_lane_is_known():
    true = Lane(0.2, 0.08)
    piece = line(true, -1, 0.3, 0.5, 8)
    assert fit_lane(EMPTY, piece) is None
    found = fit_lane(EMPTY, piece, near=Lane(0.15, 0.05))
    assert (found.heading, found.offset) == pytest.approx((0.2, 0.08), abs=0.01)


def test_false_points_do_not_move_the_lane():
    true = Lane(-0.1, 0.0)
    parking_lines = np.array([(0.6 + 0.03 * i, 0.55 + 0.02 * i) for i in range(8)])
    found = fit_lane(line(true, 1), np.vstack((line(true, -1), parking_lines)))
    assert (found.heading, found.offset) == pytest.approx((-0.1, 0.0), abs=0.005)


def test_lane_is_remembered_while_hidden_and_forgotten_after_70_cm():
    memory, true = StraightLane(), Lane(0.0, 0.05)
    memory.update(line(true, 1), line(true, -1), (0.0, 0.0, 0.0), 0.0, 0.0)
    kept = memory.update(EMPTY, EMPTY, (0.3, 0.02, 0.1), 0.3, 1.0)     # drove on and turned left
    assert (kept.heading, kept.offset) == pytest.approx((-0.1, 0.07), abs=0.005)
    assert memory.update(EMPTY, EMPTY, (0.8, 0.0, 0.0), 0.8, 2.0) is None


@pytest.mark.parametrize('mirror', [1, -1])
def test_gap_is_the_free_side_of_the_lane(mirror):
    lane = Lane(0.0, 0.0)
    [block] = find_blocks(box(lane, 0.5, -0.19 * mirror), lane)
    side, target = find_gap(block)
    assert side == mirror
    # Room on both sides of the robot when it drives there.
    assert 0.05 < mirror * target - HALF_WIDTH_M - (-0.10) < 0.12
    assert HALF_LANE - mirror * target - HALF_WIDTH_M > 0.05


@pytest.mark.parametrize('robot_offset', [-0.15, 0.0, 0.15])
def test_side_depends_on_the_lane_not_on_the_nose_of_the_robot(robot_offset):
    lane = Lane(0.0, robot_offset)
    [block] = find_blocks(box(lane, 0.5, 0.19), lane)
    assert find_gap(block)[0] == -1


def test_no_gap_when_the_robot_does_not_fit():
    assert find_gap(Block(0.5, 0.6, right=-0.12, left=0.12)) is None
    # A wrong expectation is corrected as soon as the robot does not fit on that side.
    assert find_gap(Block(0.5, 0.6, right=-0.28, left=-0.10), side=-1)[0] == 1


def test_things_outside_the_lines_are_not_blocks():
    lane = Lane(0.0, 0.0)
    assert find_blocks(box(lane, 0.5, 0.50), lane) == []
    assert find_blocks(EMPTY, lane) == []


def test_drives_into_follows_the_turn():
    ahead = np.array([(0.22, 0.0), (0.22, 0.02)])
    assert drives_into(ahead, 0.15, 0.0, 0.15)
    assert not drives_into(ahead, 0.15, 0.0, 0.05)
    beside = np.array([(0.18, -0.13), (0.18, -0.14)])
    assert not drives_into(beside, 0.15, 0.0, 0.13)
    assert drives_into(beside, 0.15, -0.8, 0.13)      # turning right would hit it
    assert drives_into(-ahead - (0.05, 0), -0.10, 0.0, 0.15)  # backwards


def test_does_not_turn_before_the_wheels_roll():
    pilot, scan = pilot_before([(0.35, -0.19)])
    for i in range(4):
        v, w, reason = pilot.step(0.1 * i, scan, True, speed_now=0.0) or (0.0, 0.0, '')
    assert (v, w, reason) == (0.15, 0.0, 'passing_block')
    assert pilot.step(0.5, scan, True, speed_now=0.15)[1] > 0.1


def pilot_before(blocks, lane=Lane(0.0, 0.0)):
    pilot = BlockPilot()
    pilot.move((0.0, 0.0, 0.0))
    pilot.see_lines(line(lane, 1), line(lane, -1), 0.0)
    scan = np.vstack([box(lane, along, left, *width) for along, left, *width in blocks])
    return pilot, scan


def test_stops_backs_up_and_never_turns_on_the_spot():
    pilot, scan = pilot_before([(0.22, 0.0, 0.40)])    # a wide barrier, no gap at all
    now, reasons = 0.0, []
    for _ in range(60):
        now += 0.05
        command = pilot.step(now, scan, True, 0.0)
        if command is not None:
            v, w, reason = command
            reasons.append(reason)
            assert v != 0.0 or w == 0.0
    assert 'no_gap' in reasons and 'backing_off' in reasons
    assert reasons.index('no_gap') < reasons.index('backing_off')


def test_block_is_counted_once_and_only_after_the_rear_has_passed():
    pilot, lane = BlockPilot(), Lane(0.0, 0.10)        # we already drive in the left half
    counted = {}
    for i, x in enumerate(np.arange(0.0, 1.2, 0.02)):
        now = 0.1 * i
        pilot.move((x, 0.0, 0.0))
        pilot.see_lines(line(lane, 1), line(lane, -1), now)
        pilot.step(now, box(lane, 0.6 - x, -0.19), True, 0.2)
        counted[round(float(x), 2)] = pilot.passed
    assert counted[0.76] == 0                          # the rear is still beside the block
    assert counted[0.90] == 1 and counted[1.18] == 1


@pytest.mark.parametrize('mirror', [False, True])
def test_recorded_run_always_uses_the_free_side(mirror):
    """run_20261225_152319, 42-48.4 s: the old code turned left at block 2 and left the lane."""
    events = json.loads((Path(__file__).parent / 'data' / 'blocks_20261225.json').read_text())
    flip = np.array([1.0, -1.0]) if mirror else np.array([1.0, 1.0])
    pilot, pose, first, second = BlockPilot(), ShortRangePose(), [], []
    for now, kind, data in events:
        if kind == 'odom':
            speed, turn = data
            pose.update(speed, -turn if mirror else turn, now)
            pilot.move(pose.pose)
        elif kind == 'lines':
            yellow, white = (np.array(p, float).reshape(-1, 2) * flip for p in data)
            pilot.see_lines(*((white, yellow) if mirror else (yellow, white)), now)
        elif pilot.pose is not None:
            pilot.step(now, np.array(data, float).reshape(-1, 2) * flip, True, 0.3)
            tracked = [b.side for b in pilot.blocks]
            if now < 47.8 and tracked:                 # block 1 is still beside us until 47.9
                first.append(tracked[0])
                second.extend(tracked[1:2])
            elif tracked:
                second.append(tracked[0])
    left, right = (-1, 1) if mirror else (1, -1)
    assert len(first) >= 15 and set(first) == {left}
    assert len(second) >= 12 and set(second) == {right}
    assert pilot.passed == 1


@pytest.mark.parametrize('first', ['left', 'right'])
def test_whole_block_section_in_the_simulator(first):
    notes, _ = drive_lap(World(first), {'checkpoints': True}, seconds=30, seed=1, start=(0.75, 1.345, 2.85),
                         stage='blocks', until=lambda lap: lap.pose[0] < -1.75 or lap.pose[1] < 1.0)
    assert notes['hit'] == [] and notes['line'] == []
    assert notes['blocks'] == 3


def line_points(lane, side, start=0.15, end=0.55, inside=0.0):
    """Points of one line of a lane, side +1 = yellow. inside: this much closer to the middle."""
    return np.array([lane.to_robot(along, side * (HALF_LANE - inside)) for along in np.arange(start, end, 0.03)])


@pytest.mark.parametrize('turned, inside, kept', [(0.0, 0.0, True), (0.0, 0.10, True), (0.45, 0.0, False)])
def test_a_wrong_lane_memory_is_forgotten(turned, inside, kept):
    """In the simulator the robot learned a straight piece of the zigzag, 21 degrees off, and followed it
    over a line. But at the end of the zigzag the lines are 10 cm closer, and the memory is right."""
    memory, pose, true = StraightLane(), (0.0, 0.0, 0.0), Lane(turned, 0.0)
    learned = Lane(0.0, 0.0)
    for i in range(15):
        memory.update(line_points(learned, 1), line_points(learned, -1), pose, 0.0, 0.1 * i)
    for i in range(4):       # now only the white line is visible: too little to propose another lane
        memory.update(EMPTY, line_points(true, -1, end=0.35, inside=inside), pose, 0.0, 1.5 + 0.1 * i)
    assert (memory.local(pose, 0.0, 2.0) is not None) == kept
