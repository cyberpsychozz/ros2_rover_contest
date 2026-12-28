"""Autonomous lap, with explicit station transitions and standstill timers."""
from math import cos, pi


from .perception import hits
from .track import clamp, wrap, world_points


class Mission:
    def __init__(self, track, mode='race', wait_for_green=True):
        self.track = track
        self.mode = mode
        self.wait_for_green = bool(wait_for_green)
        self.manual_start = False
        self.state = 'wait_start'
        self.progress = 0.0
        self.started_at = None
        self.still_since = None
        self.block_sides = {}
        self.bay = None
        self.signal = 'unknown'
        self.signal_frames = 0
        self.gate_frames = 0
        self.frame_id = None
        self.failure = ''
        self.first_gate = None

    def start_now(self):
        self.manual_start = True

    def change(self, state):
        self.state = state
        self.still_since = None

    def fail(self, reason):
        self.failure = reason
        self.change('fault')
        return 0.0, 0.0

    def hold(self, now, linear, angular, duration):
        if abs(linear) > 0.018 or abs(angular) > 0.10:
            self.still_since = None
            return False
        if self.still_since is None:
            self.still_since = now
        return now - self.still_since >= duration

    def observe(self, camera, pose, frame_id):
        if frame_id == self.frame_id:
            return
        self.frame_id = frame_id
        if self.state == 'wait_start':
            self.signal = camera.traffic_light(pose)
            self.signal_frames = self.signal_frames + 1 if self.signal == 'green' else 0
        if self.state == 'wait_gate':
            self.gate_frames = self.gate_frames + 1 if camera.gate_open(pose) else 0

    def offset(self, progress):
        total = 0.0
        for index, (distance, _) in enumerate(self.track.blocks):
            delta = abs(progress - distance)
            if delta < 0.29 and index in self.block_sides:
                blend = 1.0 if delta <= 0.105 else 0.5 * (1 + cos(pi*(delta - 0.105)/0.185))
                total -= self.block_sides[index] * 0.113 * blend
        return total

    def detect_blocks(self, scan):
        for index, (distance, x) in enumerate(self.track.blocks):
            if index in self.block_sides or not distance-1.10 <= self.progress <= distance:
                continue
            south = hits(scan, x, 1.532, 0.10, 0.115)
            north = hits(scan, x, 1.908, 0.10, 0.115)
            if max(south, north) >= 3 and abs(south-north) >= 3:
                self.block_sides[index] = 1 if north > south else -1

    def detect_bay(self, scan):
        left, right = [hits(scan, x, 0.87, 0.17, 0.145) for x in self.track.bays]
        if max(left, right) >= 4 and abs(left-right) >= 4:
            self.bay = 1 if left > right else 0

    def follow(self, pose, velocity, stop, camera=None):
        trim = 0.0
        if camera is not None:
            lane = camera.lane_error(pose, 0.33, 0.65)
            if lane is not None:
                trim = clamp(lane * 1.6, -0.14, 0.14)
        return self.track.drive(pose, self.progress, stop, self.offset, velocity, trim)

    def step(self, now, pose, linear, angular, scan_local, camera, frame_id):
        if self.state in ('done', 'fault'):
            return 0.0, 0.0
        self.observe(camera, pose, frame_id)
        if self.state == 'wait_start':
            if self.mode == 'lane' or not self.wait_for_green or self.manual_start or self.signal_frames >= 3:
                self.started_at = now
                self.change('to_brake' if self.mode == 'race' else 'lane_demo')
            return 0.0, 0.0
        if now - self.started_at > 240:
            return self.fail('time_limit')
        track = self.track
        x, y, yaw = pose
        scan = world_points(scan_local, pose)
        if self.state not in ('park_turn', 'park_in', 'park_hold', 'park_out', 'park_align'):
            self.progress = track.progress(pose[:2], self.progress)

        if self.state == 'lane_demo':
            target = track.blocks[0][0] - 0.70
            if self.progress >= target - 0.035:
                self.change('done')
                return 0.0, 0.0
            return self.follow(pose, linear, target)

        if self.state == 'to_brake':
            if self.progress >= track.brake - 0.035:
                self.change('brake_hold')
            else:
                return self.follow(pose, linear, track.brake, camera)
        if self.state == 'brake_hold':
            if self.hold(now, linear, angular, 1.10):
                self.change('bumps_zigzag')
            return 0.0, 0.0

        if self.state == 'bumps_zigzag':
            if self.progress >= track.blocks[0][0] - 1.02:
                self.change('roadwork')
            else:
                return self.follow(pose, linear, track.finish)
        if self.state == 'roadwork':
            self.detect_blocks(scan)
            for index, (distance, _) in enumerate(track.blocks):
                if index not in self.block_sides and self.progress > distance - 0.38:
                    return self.fail(f'block_{index+1}_unconfirmed')
            if self.progress >= track.blocks[-1][0] + 0.52:
                self.change('find_parking')
            else:
                return self.follow(pose, linear, track.finish)

        if self.state == 'find_parking':
            if self.bay is None and self.progress >= track.parking[0] - 1.05:
                self.detect_bay(scan)
            if self.bay is None and self.progress >= track.parking[0] - 0.23:
                return self.fail('occupied_bay_unconfirmed')
            target = track.parking[0] if self.bay is None else track.parking[self.bay]
            if self.bay is not None and self.progress >= target - 0.026:
                self.change('park_turn')
                return 0.0, 0.0
            return self.follow(pose, linear, target)

        if self.state == 'park_turn':
            error = wrap(pi/2 - yaw)
            if abs(error) <= 0.040 and abs(linear) < 0.018:
                self.change('park_in')
                return 0.0, 0.0
            return 0.0, clamp(2.1*error, -0.87, 0.87)

        if self.state in ('park_in', 'park_out'):
            entering = self.state == 'park_in'
            target_y = track.depth_y if entering else track.road_y
            distance = target_y - y
            if abs(distance) < 0.030 or (distance < 0 if entering else distance > 0):
                self.change('park_hold' if entering else 'park_align')
                return 0.0, 0.0
            speed = clamp(distance * 1.4, -0.16, 0.16)
            heading = pi/2 + clamp(2.0*(x-track.bays[self.bay]), -0.24, 0.24) * (1 if entering else -1)
            return speed, clamp(2.0 * wrap(heading - yaw), -0.70, 0.70)

        if self.state == 'park_hold':
            if self.hold(now, linear, angular, 2.15):
                self.change('park_out')
            return 0.0, 0.0

        if self.state == 'park_align':
            error = wrap(-yaw)
            if abs(error) <= 0.045 and abs(linear) < 0.018:
                self.change('to_gate')
                return 0.0, 0.0
            return 0.0, clamp(2.0*error, -0.90, 0.90)

        if self.state == 'to_gate':
            if self.progress >= track.gate - 0.038:
                self.first_gate = now
                self.change('wait_gate')
            else:
                return self.follow(pose, linear, track.gate)
        if self.state == 'wait_gate':
            if now - self.first_gate > 30:
                return self.fail('gate_open_unconfirmed')
            clear = hits(scan, -1.02, -0.983, 0.085, 0.08) < 2
            if self.hold(now, linear, angular, 0.30) and self.gate_frames >= 3 and clear:
                self.change('to_finish')
            return 0.0, 0.0

        if self.state == 'to_finish':
            if self.progress >= track.finish - 0.035:
                self.change('finish_hold')
            else:
                return self.follow(pose, linear, track.finish)
        if self.state == 'finish_hold':
            if self.hold(now, linear, angular, 0.70):
                self.change('done')
            return 0.0, 0.0
        return self.fail('unexpected_state')
