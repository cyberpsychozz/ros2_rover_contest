"""Sensor checkpoints for a lane-following lap, using local odometry."""
from dataclasses import dataclass
from math import cos, sin

import numpy as np

from .perception import hits
from .track import clamp, local_point, world_points, wrap


@dataclass(frozen=True)
class CheckpointConfig:
    green_frames: int = 3
    block_detect_m: float = 0.60
    block_pass_margin_m: float = 0.28
    block_min_spacing_m: float = 0.30
    blocks_timeout_s: float = 120.0
    parking_search_start_m: float = 2.0
    parking_search_limit_m: float = 3.0
    parking_blue_fraction: float = 0.45
    parking_first_bay_m: float = 0.83
    parking_bay_spacing_m: float = 0.54
    parking_occupied_lateral_m: float = 0.83
    parking_depth_m: float = 0.67
    parking_speed: float = 0.07
    parking_timeout_s: float = 60.0
    gate_search_start_m: float = 2.4
    gate_search_limit_m: float = 4.7
    gate_stop_m: float = 0.32
    gate_half_width_m: float = 0.15
    gate_wait_timeout_s: float = 30.0
    finish_distance_m: float = 3.3

    def __post_init__(self):
        if not all(np.isfinite(v) and v > 0 for v in vars(self).values()):
            raise ValueError('Checkpoint parameters must be finite and positive')
        if not (
            self.parking_search_start_m < self.parking_search_limit_m
            and self.gate_search_start_m < self.gate_search_limit_m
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
        self.state = 'wait_green' if self.wait_for_green else 'start_and_brake'
        self.green_frames = 0
        self.manual_go = False
        self.fault = ''
        self.blocks_passed = 0
        self.block = None
        self.last_block = None
        self.candidate = None
        self.candidate_scans = 0
        self.parking_pose = None
        self.bay = None
        self.bay_candidate = None
        self.bay_scans = 0
        self.blue_frames = 0
        self.gate_scans = 0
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
        return self.state not in ('gate_approach', 'gate_wait')

    @property
    def requires_odom_to_drive(self):
        return self.state not in ('start_and_brake', 'blocks')

    def change(self, state, now):
        self.state = state
        self.state_since = now
        self.stage_start_m = self.distance_m

    def fail(self, reason):
        self.fault = reason
        self.state = 'fault'
        return (0.0, 0.0)

    def go(self):
        """Start on the next step without waiting for green."""
        if self.state == 'wait_green':
            self.manual_go = True

    def invalidate_observations(self):
        self.candidate_scans = self.bay_scans = self.blue_frames = self.gate_scans = 0
        self.green_frames = 0
        self.manual_go = False

    def observe_block(self, pose, scan, new_scan):
        cfg = self.config
        if self.block is not None:
            center, heading = self.block
            advance = np.dot(np.asarray(pose[:2]) - center, heading)
            if advance >= cfg.block_pass_margin_m:
                self.blocks_passed += 1
                self.last_block = self.block
                self.block = None
                self.candidate_scans = 0
            return
        if not new_scan:
            return

        x, y = scan.T
        points = scan[(x >= 0.10) & (x <= cfg.block_detect_m) & (abs(y) <= 0.24)]
        if len(points):
            points = points[points[:, 0] <= points[:, 0].min() + 0.10]
        if len(points) < 3:
            self.candidate_scans = 0
            return

        center = world_points([np.median(points, axis=0)], pose)[0]
        if self.last_block is not None:
            previous_center, previous_heading = self.last_block
            if np.dot(center - previous_center, previous_heading) < cfg.block_min_spacing_m:
                self.candidate_scans = 0
                return
        if self.candidate_scans and np.linalg.norm(center - self.candidate) < 0.13:
            self.candidate_scans += 1
        else:
            self.candidate_scans = 1
        self.candidate = center
        if self.candidate_scans >= 3:
            self.block = center, np.array([cos(pose[2]), sin(pose[2])])

    def parking_step(self, now, pose, scan, new_scan, stopped):
        cfg = self.config
        if now - self.parking_since > cfg.parking_timeout_s:
            return self.fail('parking_timeout')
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
             brake_done, gate_scan_usable, light_green=False):
        if self.state in ('fault', 'done'):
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
            self.change('start_and_brake', now)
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

        if self.state == 'start_and_brake' and brake_done:
            self.change('blocks', now)
        elif self.state == 'blocks':
            self.observe_block(pose, scan, new_scan)
            if self.blocks_passed == 3:
                self.change('seek_parking', now)
            elif now - self.state_since > cfg.blocks_timeout_s:
                return self.fail('three_blocks_unconfirmed')
        elif self.state == 'seek_parking':
            if traveled > cfg.parking_search_limit_m:
                return self.fail('parking_checkpoint_unconfirmed')
            if new_image and traveled >= cfg.parking_search_start_m:
                self.blue_frames = self.blue_frames + 1 if blue_fraction >= cfg.parking_blue_fraction else 0
            if self.blue_frames >= 3:
                self.parking_pose = np.asarray(pose)
                self.parking_since = now
                self.change('parking_inspect', now)
                return (0.0, 0.0)
        elif self.state.startswith('parking_'):
            return self.parking_step(now, pose, scan, new_scan, stopped)
        elif self.state in ('gate_approach', 'gate_wait'):
            x, y = scan.T
            front = (x > 0.05) & (x < cfg.gate_stop_m) & (abs(y) <= cfg.gate_half_width_m)
            occupied = np.count_nonzero(front) >= 2
            if self.state == 'gate_approach':
                if traveled > cfg.gate_search_limit_m:
                    return self.fail('closed_gate_unconfirmed')
                if traveled >= cfg.gate_search_start_m:
                    if new_scan:
                        self.gate_scans = self.gate_scans + 1 if occupied and stopped else 0
                    if self.gate_scans >= 3:
                        self.change('gate_wait', now)
                        self.gate_scans = 0
                    if occupied:
                        return (0.0, 0.0)
            else:
                if now - self.state_since > cfg.gate_wait_timeout_s:
                    return self.fail('gate_open_unconfirmed')
                if new_scan:
                    self.gate_scans = self.gate_scans + 1 if not occupied and gate_scan_usable and stopped else 0
                if self.gate_scans >= 5 and now - self.state_since >= 0.4:
                    self.change('finish', now)
                return (0.0, 0.0)
        elif self.state == 'finish' and traveled >= cfg.finish_distance_m:
            self.change('done', now)
            return (0.0, 0.0)
        return None
