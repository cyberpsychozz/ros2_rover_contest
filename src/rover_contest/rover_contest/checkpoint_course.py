"""The stages of a lap. No ROS in this file.

A stage ends when a sensor sees its station. Odometry only counts how far we have driven since the
stage began, and that is used in two ways: not to believe a station that cannot be there yet, and
to go on when a station must be behind us already. A missed station costs its own points. It never
stops the robot: the lap goes on and the later stations still count.
"""
from dataclasses import dataclass
from math import cos, sin

import numpy as np

from .perception import hits
from .track import clamp, local_point, world_points, wrap


PRACTICE_STAGES = ('blocks', 'seek_parking', 'gate_approach', 'finish')    # allowed values of start_stage


@dataclass(frozen=True)
class CheckpointConfig:
    green_frames: int = 3
    start_stage: str = ''
    brake_limit_m: float = 3.8
    blocks_limit_m: float = 8.2
    blocks_timeout_s: float = 90.0
    avoid_after_blocks_m: float = 1.0
    parking_search_start_m: float = 2.0
    parking_search_limit_m: float = 3.0
    parking_blue_fraction: float = 0.45
    parking_first_bay_m: float = 0.83
    parking_bay_spacing_m: float = 0.54
    parking_occupied_lateral_m: float = 0.83
    parking_depth_m: float = 0.67
    parking_speed: float = 0.07
    parking_timeout_s: float = 60.0
    gate_search_start_m: float = 4.0
    gate_search_limit_m: float = 9.0
    finish_search_start_m: float = 1.5
    finish_distance_m: float = 3.6
    finish_limit_m: float = 10.8

    def __post_init__(self):
        if self.start_stage not in ('', *PRACTICE_STAGES):
            raise ValueError(f'start_stage must be empty or one of {PRACTICE_STAGES}')
        if not all(np.isfinite(v) and v > 0 for v in vars(self).values() if not isinstance(v, str)):
            raise ValueError('Checkpoint parameters must be finite and positive')
        if not (
            self.parking_search_start_m < self.parking_search_limit_m
            and self.gate_search_start_m < self.gate_search_limit_m < self.finish_limit_m
            and self.parking_blue_fraction <= 1.0
        ):
            raise ValueError('Invalid checkpoint search window or blue threshold')


class CheckpointCourse:
    """Return an overriding (v, w) for station manoeuvres, or None to follow the lane."""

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
        self.parking_pose = None
        self.bay = None
        self.bay_candidate = None
        self.bay_scans = 0
        self.blue_frames = 0
        self.last_scan_stamp = None
        self.last_image_stamp = None
        self.state_since = None
        self.parking_since = None
        self.last_position = None
        self.odom_offset = np.zeros(2)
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
        self.bay_scans = self.blue_frames = 0
        self.green_frames = 0
        self.manual_go = False

    def parking_step(self, now, pose, scan, new_scan, stopped):
        cfg = self.config
        if now - self.parking_since > cfg.parking_timeout_s:
            self.skip('parking', 'gate_approach', now)
            return None
        x, y = local_point(pose[:2], self.parking_pose)
        road_yaw = self.parking_pose[2]
        bay_yaw = wrap(road_yaw + np.pi / 2)
        speed = cfg.parking_speed

        if self.state == 'parking_inspect':
            if new_scan:
                points = world_points(scan, pose)
                # Compare both bay regions in the road frame fixed at the blue checkpoint.
                delta = points - self.parking_pose[:2]
                c, s = cos(road_yaw), sin(road_yaw)
                road_points = delta @ np.array([[c, -s], [s, c]])
                counts = [hits(road_points, cfg.parking_first_bay_m + i * cfg.parking_bay_spacing_m,
                               cfg.parking_occupied_lateral_m, 0.16, 0.15) for i in range(2)]
                free_bay = None
                if max(counts) >= 4 and min(counts) <= 1:
                    free_bay = int(counts[0] > counts[1])
                self.bay_scans = self.bay_scans + 1 if free_bay == self.bay_candidate else 1
                self.bay_candidate = free_bay
                if free_bay is not None and self.bay_scans >= 3:
                    self.bay = free_bay
                    self.change('parking_align_bay', now)
            return (0.0, 0.0)

        if self.state == 'parking_align_bay':
            remaining = cfg.parking_first_bay_m + self.bay * cfg.parking_bay_spacing_m - x
            if remaining <= 0.045:
                if stopped:
                    self.change('parking_turn_in', now)
                return (0.0, 0.0)
            return (min(speed, max(0.035, remaining)),
                    clamp(2.0 * wrap(road_yaw - pose[2]) - 1.5 * y, -0.35, 0.35))

        if self.state in ('parking_turn_in', 'parking_turn_out'):
            turning_in = self.state == 'parking_turn_in'
            error = wrap((bay_yaw if turning_in else road_yaw) - pose[2])
            if abs(error) <= 0.07:
                if stopped:
                    self.change('parking_enter' if turning_in else 'gate_approach', now)
                return (0.0, 0.0)
            # Guard the swept area while rotating. The rover model uses in-place turns.
            if np.count_nonzero(np.linalg.norm(scan, axis=1) < 0.23) >= 2:
                return (0.0, 0.0)
            return (0.0, clamp(2.0 * error, -0.50, 0.50))

        if self.state == 'parking_hold':
            if now - self.state_since >= 2.15:
                self.change('parking_exit', now)
            return (0.0, 0.0)

        entering = self.state == 'parking_enter'
        remaining = cfg.parking_depth_m - y if entering else y
        if remaining <= 0.035:
            if stopped:
                self.change('parking_hold' if entering else 'parking_turn_out', now)
            return (0.0, 0.0)
        return (min(speed, max(0.035, remaining)) * (1 if entering else -1),
                clamp(2.0 * wrap(bay_yaw - pose[2]), -0.35, 0.35))

    def step(self, now, pose, linear, angular, scan, scan_stamp, image_stamp, blue_fraction,
             brake_done, light_green=False, blocks_passed=0, gate='off', finished=False):
        """brake_done, gate and finished come from BrakeStop, GateStop.state and FinishLine."""
        if self.state == 'done':
            return (0.0, 0.0)
        new_scan = scan_stamp != self.last_scan_stamp
        new_image = image_stamp != self.last_image_stamp
        self.last_scan_stamp = scan_stamp
        self.last_image_stamp = image_stamp
        if self.state == 'wait_green':
            if new_image:
                self.green_frames = self.green_frames + 1 if light_green else 0
            if not self.manual_go and self.green_frames < self.config.green_frames:
                return (0.0, 0.0)
            # Positions seen while waiting were never stored, so the pose below becomes
            # the origin and distance_m starts from zero here.
            self.change(self.first_stage, now)
        if self.state_since is None:
            self.state_since = now
        xy = np.asarray(pose[:2])
        if self.last_position is not None:
            delta = xy - self.last_position
            if np.linalg.norm(delta) > 0.18:
                # Keep stored block and parking positions in the same local frame.
                self.odom_offset += delta
            else:
                forward = (cos(pose[2]), sin(pose[2]))
                self.distance_m += float(np.dot(delta, forward))
        self.last_position = xy
        x, y = xy - self.odom_offset
        pose = (x, y, pose[2])
        traveled = self.distance_m - self.stage_start_m
        stopped = abs(linear) < 0.025 and abs(angular) < 0.10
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
            if gate in ('approach', 'holding'):          # we are at the gate already
                self.skip('parking', 'gate_approach', now)
                return None
            if traveled > cfg.parking_search_limit_m:
                self.skip('parking', 'gate_approach', now)
                return None
            if new_image and traveled >= cfg.parking_search_start_m:
                self.blue_frames = self.blue_frames + 1 if blue_fraction >= cfg.parking_blue_fraction else 0
            if self.blue_frames >= 3:
                self.parking_pose = np.asarray(pose)
                self.parking_since = now
                self.change('parking_inspect', now)
                return (0.0, 0.0)
        elif self.state.startswith('parking_'):
            return self.parking_step(now, pose, scan, new_scan, stopped)
        elif self.state == 'gate_approach':
            if gate in ('holding', 'done'):
                self.change('gate_wait', now)
            elif finished:
                self.skip('gate', 'done', now)
            elif self.after_blocks_m > cfg.gate_search_limit_m and gate != 'approach' and self.blocks_end_m is not None:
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
