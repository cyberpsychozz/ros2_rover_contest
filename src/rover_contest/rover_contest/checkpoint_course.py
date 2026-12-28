"""The stages of a lap. No ROS in this file.

A stage ends when a sensor sees its station. Odometry only counts how far we have driven since the
stage began, and that is used in two ways: not to believe a station that cannot be there yet, and
to go on when a station must be behind us already. A missed station costs its own points. It never
stops the robot: the lap goes on and the later stations still count.
"""
from dataclasses import dataclass
from math import cos, sin

import numpy as np


PRACTICE_STAGES = ('blocks', 'seek_parking', 'gate_approach', 'finish')    # allowed values of start_stage


@dataclass(frozen=True)
class CheckpointConfig:
    green_frames: int = 3
    start_stage: str = ''
    brake_limit_m: float = 3.8
    blocks_limit_m: float = 8.2
    blocks_timeout_s: float = 90.0
    avoid_after_blocks_m: float = 1.0
    enable_parking: bool = True
    parking_start_m: float = 1.7
    parking_limit_m: float = 4.2
    gate_search_start_m: float = 4.0
    gate_search_limit_m: float = 9.0
    finish_search_start_m: float = 1.5
    finish_distance_m: float = 3.6
    finish_limit_m: float = 10.8

    def __post_init__(self):
        if self.start_stage not in ('', *PRACTICE_STAGES):
            raise ValueError(f'start_stage must be empty or one of {PRACTICE_STAGES}')
        if not all(np.isfinite(v) and v > 0 for v in vars(self).values() if not isinstance(v, (str, bool))):
            raise ValueError('Checkpoint parameters must be finite and positive')
        if not (
            self.parking_start_m < self.parking_limit_m
            and self.gate_search_start_m < self.gate_search_limit_m < self.finish_limit_m
        ):
            raise ValueError('A search must begin before its limit')


class CheckpointCourse:
    """Which station comes next, and whether the robot may drive."""

    def __init__(self, config: CheckpointConfig, wait_for_green=True):
        self.config = config
        self.wait_for_green = wait_for_green
        self.reset()

    def reset(self):
        self.first_stage = self.config.start_stage or 'start_and_brake'
        self.state = 'wait_green' if self.wait_for_green else self.first_stage
        self.green_frames = 0
        self.manual_go = False
        self.fault = ''              # the station we missed last, for the log and the HUD
        self.missed = []
        self.blocks_end_m = None     # distance_m when the blocks were behind us, None if we started later
        self.blocks_passed = 0
        self.last_image_stamp = None
        self.state_since = None
        self.last_position = None
        self.distance_m = 0.0
        self.stage_start_m = 0.0

    @property
    def allow_avoidance(self):
        """Steer round obstacles only where the blocks are. The flag of the gate must stop us instead."""
        return self.state in ('start_and_brake', 'blocks') or (
            self.state == 'seek_parking' and self.distance_m - self.stage_start_m < self.config.avoid_after_blocks_m)

    @property
    def after_blocks_m(self):
        """Distance driven since the last block. Infinite if a practice run began after the blocks."""
        return np.inf if self.blocks_end_m is None else self.distance_m - self.blocks_end_m

    @property
    def watch_bays(self):
        return (self.config.enable_parking and self.state == 'seek_parking'
                and self.after_blocks_m >= self.config.parking_start_m)

    @property
    def watch_gate(self):
        """The gate is watched after the blocks, whether the parking has worked or not."""
        return (self.state in ('gate_approach', 'gate_wait')
                or self.state == 'seek_parking' and self.after_blocks_m >= self.config.gate_search_start_m)

    @property
    def watch_finish(self):
        cfg = self.config
        return (self.state == 'finish' and self.distance_m - self.stage_start_m >= cfg.finish_search_start_m
                or self.state == 'gate_approach' and self.after_blocks_m >= cfg.gate_search_limit_m - 1.0)

    @property
    def requires_odom_to_drive(self):
        return self.state not in ('start_and_brake', 'blocks')

    def change(self, state, now):
        self.state = state
        self.state_since = now
        self.stage_start_m = self.distance_m

    def skip(self, station, next_state, now):
        """Give up a station and go on with the lap."""
        self.fault = f'{station}_missed'
        self.missed.append(station)
        self.change(next_state, now)

    def go(self):
        """Start on the next step without waiting for green."""
        if self.state == 'wait_green':
            self.manual_go = True

    def invalidate_observations(self):
        self.green_frames = 0
        self.manual_go = False

    def _measure(self, pose):
        """Count the way forwards. A jump of the odometry is not a way."""
        xy = np.asarray(pose[:2], float)
        if self.last_position is not None:
            delta = xy - self.last_position
            if np.linalg.norm(delta) <= 0.18:
                self.distance_m += float(np.dot(delta, (cos(pose[2]), sin(pose[2]))))
        self.last_position = xy

    def step(self, now, pose, image_stamp, brake_done, light_green=False, blocks_passed=0,
             parking='search', gate='off', finished=False):
        """brake_done, parking, gate and finished tell the state of BrakeStop, Parking, GateStop, FinishLine.
        Returns (0.0, 0.0) when the robot has to stand, None when it may drive."""
        if self.state == 'done':
            return (0.0, 0.0)
        new_image = image_stamp != self.last_image_stamp
        self.last_image_stamp = image_stamp
        if self.state == 'wait_green':
            if new_image:
                self.green_frames = self.green_frames + 1 if light_green else 0
            if not self.manual_go and self.green_frames < self.config.green_frames:
                return (0.0, 0.0)
            # Positions seen while waiting were never stored, so distance_m starts from zero here.
            self.change(self.first_stage, now)
        if self.state_since is None:
            self.state_since = now
        self._measure(pose)
        traveled = self.distance_m - self.stage_start_m
        cfg = self.config

        if self.state == 'start_and_brake':
            if brake_done:
                self.change('blocks', now)
            elif traveled > cfg.brake_limit_m or blocks_passed > 0:
                self.skip('brake_zone', 'blocks', now)
        elif self.state == 'blocks':
            self.blocks_passed = blocks_passed   # counted by BlockPilot, only between the lines
            if self.blocks_passed >= 3:
                self.change('seek_parking', now)
            elif traveled > cfg.blocks_limit_m or now - self.state_since > cfg.blocks_timeout_s:
                self.skip('blocks', 'seek_parking', now)
            if self.state != 'blocks':
                self.blocks_end_m = self.distance_m
        elif self.state == 'seek_parking':
            if parking in ('enter', 'hold', 'exit'):
                self.change('parking', now)
            elif parking == 'failed' or gate in ('approach', 'holding') or traveled > cfg.parking_limit_m:
                self.skip('parking', 'gate_approach', now)
        elif self.state == 'parking':
            if parking == 'done':
                self.change('gate_approach', now)
            elif parking == 'failed':
                self.skip('parking', 'gate_approach', now)
            elif parking == 'search':            # that bay was occupied: on to the other one
                self.change('seek_parking', now)
        elif self.state == 'gate_approach':
            if gate in ('holding', 'done'):
                self.change('gate_wait', now)
            elif finished:
                self.skip('gate', 'done', now)
            elif self.blocks_end_m is not None and self.after_blocks_m > cfg.gate_search_limit_m and gate != 'approach':
                self.skip('gate', 'finish', now)
        elif self.state == 'gate_wait' and gate == 'done':
            self.change('finish', now)
        elif self.state == 'finish':
            # The camera sees the squares. If it does not, the distance says when they are behind us.
            limit = self.after_blocks_m > cfg.finish_limit_m if 'gate' in self.missed else traveled > cfg.finish_distance_m
            if finished:
                self.change('done', now)
            elif limit:
                self.skip('finish_squares', 'done', now)
        return (0.0, 0.0) if self.state == 'done' else None
