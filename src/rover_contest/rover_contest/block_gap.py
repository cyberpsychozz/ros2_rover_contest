"""Drive through the free space beside a roadwork block. No ROS in this file.

The camera gives the two lines, the lidar gives the block. The lane minus the block leaves one gap
on each side, and the robot aims for the gap it fits through. So "left or right" is a result, not a
decision. The lidar alone is not enough: the lines are flat, it cannot see them.

    StraightLane   where the lane is, also for the moments when a block hides the lines
    find_blocks    lidar points between the lines, grouped into blocks
    find_gap       the free side of one block and the point to aim for
    BlockPilot     remembers each block until the REAR of the robot has passed it, and steers
"""
from dataclasses import dataclass
from math import cos, sin

import numpy as np

from .geometry import FRONT_M, HALF_WIDTH_M, LANE_WIDTH_M, REAR_M
from .track import clamp, wrap

HALF_LANE = LANE_WIDTH_M / 2
BLOCK_DEPTH_M = 0.085       # size of the real block; the lidar sees only the near face


@dataclass(frozen=True)
class BlockConfig:
    """Everything that can be tuned here. The values used on the robot are in config/settings.yaml,
    where each one is explained."""
    block_start_m: float = 0.75
    block_approach_m: float = 0.25
    block_lookahead_m: float = 0.18
    block_clearance_m: float = 0.09
    block_min_clearance_m: float = 0.02
    block_fix_side_m: float = 0.60
    block_max_heading: float = 0.60
    block_confirm_scans: int = 3
    block_stop_m: float = 0.13
    block_back_m: float = 0.12
    block_back_speed: float = 0.10
    block_max_tries: int = 6
    block_see_m: float = 0.65
    lane_memory_m: float = 0.70
    lane_memory_s: float = 8.0
    lane_memory_max_turn: float = 0.08
    lane_memory_near_m: float = 0.60
    lane_memory_outvote: int = 4
    lane_memory_wrong_m: float = 0.125


@dataclass(frozen=True)
class Lane:
    """A straight lane seen from the robot. heading: direction of the lane, + is to our left.
    offset: how far we are from its centre line, + means we are left of the centre."""
    heading: float
    offset: float

    def to_lane(self, points):
        """base_link points -> (distance along the lane, distance left of its centre)."""
        x, y = np.asarray(points, float).reshape(-1, 2).T
        c, s = cos(self.heading), sin(self.heading)
        return np.column_stack((x * c + y * s, -x * s + y * c + self.offset))

    def to_robot(self, along, left):
        left -= self.offset
        c, s = cos(self.heading), sin(self.heading)
        return along * c - left * s, along * s + left * c


def fit_lane(yellow, white, near=None, tolerance=0.025):
    """Find the straight 65 cm lane that most line points agree with, or None.

    Every pair of points on one line proposes a lane; the proposal with the most supporters wins,
    so a curved piece or a few false points cannot bend the result. near is the lane expected from
    the last pictures: then a short piece of one line is enough. Without it we need both lines, or
    one line that is straight for 40 cm. The colour tells which line it is.
    """
    sides = np.concatenate((np.full(len(yellow), HALF_LANE), np.full(len(white), -HALF_LANE)))
    points = np.vstack((np.reshape(yellow, (-1, 2)), np.reshape(white, (-1, 2))))
    if len(points) < 5:
        return None
    i, j = np.triu_indices(len(points), 1)
    step = points[j] - points[i]
    good = (sides[i] == sides[j]) & (np.abs(step[:, 0]) > 0.12)
    i, step = i[good], step[good]
    if not len(i):
        return None
    angle = np.arctan2(step[:, 1], step[:, 0])
    angle = np.where(np.abs(angle) > np.pi / 2, angle - np.sign(angle) * np.pi, angle)
    c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
    across = -points[:, 0] * s + points[:, 1] * c               # proposals x points
    offset = sides[i] - across[np.arange(len(i)), i]
    if near is not None:
        close = (np.abs(angle - near.heading) < 0.25) & (np.abs(offset - near.offset) < 0.08)
        across, angle, offset = across[close], angle[close], offset[close]
        if not len(angle):
            return None
    agree = np.abs(across + offset[:, None] - sides) < tolerance
    left, right = agree[:, sides > 0].sum(axis=1), agree[:, sides < 0].sum(axis=1)
    best = int(np.argmax(left + right))
    supporters = points[agree[best]]
    if len(supporters) < 5:
        return None
    if near is None and min(left[best], right[best]) < 4 and (
            len(supporters) < 12 or np.ptp(supporters[:, 0]) < 0.40):
        return None
    # Straighten the winner with all its supporters: a line through what is left of the error.
    lane = Lane(float(angle[best]), float(offset[best]))
    along, across = lane.to_lane(supporters).T
    turn, shift = np.polyfit(along, across - sides[agree[best]], 1)
    return Lane(lane.heading + float(np.arctan(turn)), lane.offset - float(shift))


class StraightLane:
    """Remember the lane in the frame of ShortRangePose and correct it with every picture.

    The blocks stand on a straight, so the direction of the lane is nearly constant there. A picture
    that shows another direction already looks into the next bend and is not used. But the memory may
    be the wrong one (a straight piece of the zigzag looks like a lane too), so it can be outvoted:
    lane_memory_outvote pictures in a row that agree with each other replace it."""

    def __init__(self, config=BlockConfig()):
        self.config = config
        self.clear()

    def clear(self):
        self.point = self.direction = None   # a point on the centre line and its direction
        self.seen_at = self.seen_time = 0.0
        self.average, self.pictures = 0.0, 0
        self.rival, self.votes = None, 0     # another lane that the last pictures show
        self.against = 0                     # pictures in a row whose lines contradict the memory

    def update(self, yellow, white, pose, travelled, now):
        near = self.local(pose, travelled, now)
        if self.pictures > 10:
            yellow, white = (line[line[:, 0] < self.config.lane_memory_near_m] for line in (yellow, white))
        fit = fit_lane(yellow, white, near)
        if fit is None:
            return self._outvote(yellow, white, near, pose, travelled, now)
        if near is not None:             # average with the memory: one picture may be a little off
            fit = Lane(near.heading + 0.4 * (fit.heading - near.heading),
                       near.offset + 0.4 * (fit.offset - near.offset))
        direction = pose[2] + fit.heading
        if near is None:
            self.average = direction
        elif self.pictures > 10 and abs(direction - self.average) > self.config.lane_memory_max_turn:
            return self._outvote(yellow, white, near, pose, travelled, now)
        self.votes = self.against = 0
        self.pictures += 1
        self.average += (direction - self.average) / min(self.pictures, 60)
        self._remember(fit, pose, travelled, now)
        return fit

    def _remember(self, fit, pose, travelled, now):
        self.direction = pose[2] + fit.heading
        self.point = np.array([pose[0] + fit.offset * sin(self.direction),
                               pose[1] - fit.offset * cos(self.direction)])
        self.seen_at, self.seen_time = travelled, now

    def _outvote(self, yellow, white, near, pose, travelled, now):
        """The picture does not fit the memory. Does it show another lane, and the same one each time?"""
        if near is not None:
            self.against = self.against + 1 if self._contradicts(yellow, white, near) else 0
            if self.against >= self.config.lane_memory_outvote:
                self.clear()       # better no lane than a wrong one: it would steer us over a line
                return None
        fit = fit_lane(yellow, white) if near is not None else None
        if fit is None:
            return near
        direction = pose[2] + fit.heading
        middle = pose[1] * cos(direction) - pose[0] * sin(direction) - fit.offset
        same = self.votes and abs(direction - self.rival[0]) < 0.06 and abs(middle - self.rival[1]) < 0.05
        self.rival, self.votes = (direction, middle), self.votes + 1 if same else 1
        if self.votes < self.config.lane_memory_outvote:
            return near
        self.votes, self.pictures, self.average = 0, 1, direction
        self._remember(fit, pose, travelled, now)
        return fit

    def _contradicts(self, yellow, white, lane):
        """Most lines are far from where they should be. At the end of the zigzag the lane is still narrower
        and a line may lie 10 cm inside the remembered lane; that is no contradiction."""
        off = np.concatenate((lane.to_lane(yellow)[:, 1] - HALF_LANE, lane.to_lane(white)[:, 1] + HALF_LANE))
        return len(off) >= 6 and np.mean(np.abs(off) > self.config.lane_memory_wrong_m) > 0.5

    def local(self, pose, travelled, now):
        """The remembered lane seen from the present pose, or None if it is too old."""
        if self.point is None:
            return None
        if (travelled - self.seen_at > self.config.lane_memory_m
                or now - self.seen_time > self.config.lane_memory_s):
            self.clear()
            return None
        dx, dy = pose[0] - self.point[0], pose[1] - self.point[1]
        return Lane(wrap(self.direction - pose[2]), -dx * sin(self.direction) + dy * cos(self.direction))


@dataclass
class Block:
    """An obstacle in lane coordinates: from start to end along the lane, from right to left across."""
    start: float
    end: float
    right: float
    left: float


def find_blocks(scan, lane, ahead=1.10, behind=-0.45):
    """Group the lidar points that lie between the lines. Things outside the lane do not matter."""
    if not len(scan):
        return []
    points = lane.to_lane(scan)
    points = points[(np.abs(points[:, 1]) < HALF_LANE - 0.03) & (points[:, 0] > behind) & (points[:, 0] < ahead)]
    if not len(points):
        return []
    points = points[np.argsort(points[:, 0])]
    groups = np.split(points, np.flatnonzero(np.diff(points[:, 0]) > 0.15) + 1)
    return [Block(float(g[0, 0]), float(max(g[-1, 0], g[0, 0] + BLOCK_DEPTH_M)),
                  float(g[:, 1].min()), float(g[:, 1].max())) for g in groups if len(g) >= 4]


def find_gap(block, side=0, clearance=BlockConfig.block_min_clearance_m,
             from_block=BlockConfig.block_clearance_m):
    """Return (side, where to drive), side +1 for the gap on the left, or None if we do not fit.

    side: the gap we expect or have already chosen. It is kept as long as the robot fits through it.
    clearance: free space the gap must leave on both sides.
    from_block: in a wide gap stay this far from the block, there is no need to go farther."""
    left, right = HALF_LANE - block.left, block.right + HALF_LANE
    needed = 2 * (HALF_WIDTH_M + clearance)
    if not side or (left if side > 0 else right) < needed:
        side = 1 if left >= right else -1
    width = left if side > 0 else right
    if width < needed:
        return None
    middle = min(width / 2, HALF_WIDTH_M + from_block)
    return side, block.left + middle if side > 0 else block.right - middle


def something_ahead(scan, distance=BlockConfig.block_see_m):
    """Anything roughly in front of the robot, whether we know the lane or not."""
    return len(scan) > 0 and np.count_nonzero(
        (scan[:, 0] > FRONT_M) & (scan[:, 0] < distance) & (np.abs(scan[:, 1]) < 0.20)) >= 3


def drives_into(scan, v, w, distance, margin=0.01):
    """Would the robot touch a lidar point within this distance, going on with this turn?"""
    return free_way(scan, v, w, distance, margin) is not None


def free_way(scan, v, w, distance, margin=0.01):
    """How far the robot can go on with this turn until it touches a lidar point. None: the whole distance."""
    if not len(scan) or v == 0.0:
        return None
    for way in np.arange(0.02, distance + 0.01, 0.03) * (1 if v > 0 else -1):
        turn = w / v * way
        x = way if abs(turn) < 1e-3 else way * sin(turn) / turn
        y = 0.0 if abs(turn) < 1e-3 else way * (1 - cos(turn)) / turn
        px, py = scan[:, 0] - x, scan[:, 1] - y
        fx, fy = px * cos(turn) + py * sin(turn), -px * sin(turn) + py * cos(turn)
        inside = (fx > REAR_M - margin) & (fx < FRONT_M + margin) & (np.abs(fy) < HALF_WIDTH_M + margin)
        if np.count_nonzero(inside) >= 2:
            return abs(float(way))
    return None


@dataclass(eq=False)
class TrackedBlock:
    place: np.ndarray     # middle of the block in the frame of ShortRangePose
    seen: int = 0         # number of scans
    side: int = 0         # the gap we use, fixed when the block is closer than block_fix_side_m
    target: float = 0.0   # where to drive, across the lane
    fits: bool = True


class BlockPilot:
    """Steer past the blocks. step() returns (v, w, reason), or None when there is no block to pass."""

    def __init__(self, speed=0.15, max_angular=0.85, config=BlockConfig()):
        self.speed, self.max_angular, self.config = speed, max_angular, config
        self.reset()

    def reset(self):
        self.lane = StraightLane(self.config)
        self.blocks = []
        self.passed = 0
        self.travelled = 0.0
        self.pose = None
        self.back_from = None      # travelled distance where backing off began
        self.stuck_since = None
        self.tries = 0             # how often we backed off since we last got past a block
        self.last_side = 0         # the side of the block we passed last

    def move(self, pose):
        """Tell the pilot where we are; call it before see_lines() and step()."""
        if self.pose is not None:
            self.travelled += float(np.hypot(pose[0] - self.pose[0], pose[1] - self.pose[1]))
        self.pose = pose

    def see_lines(self, yellow, white, now):
        if self.pose is not None:
            self.lane.update(yellow, white, self.pose, self.travelled, now)

    def step(self, now, scan, new_scan, speed_now):
        for block in list(self.blocks):
            if self._to_robot(block.place)[0] + BLOCK_DEPTH_M / 2 < REAR_M:   # the rear is past it
                self.blocks.remove(block)
                self.passed += block.seen >= self.config.block_confirm_scans
                self.tries, self.last_side = 0, block.side
        lane = self.lane.local(self.pose, self.travelled, now)
        if lane is None:
            self.back_from = self.stuck_since = None
            return None
        if new_scan:
            self._track(find_blocks(scan, lane), lane)
        ahead = [(lane.to_lane(self._to_robot(block.place))[0, 0], block)
                 for block in self.blocks if block.seen >= self.config.block_confirm_scans]
        if not ahead or min(along for along, _ in ahead) > self.config.block_start_m:
            return None
        ahead.sort(key=lambda item: item[0])
        w = self._steer(lane, ahead)
        return self._go_or_stop(now, scan, lane, w, speed_now, all(b.fits for along, b in ahead if along < 0.5))

    @property
    def _clearance(self):
        """Every failed try asks for less room. Standing in front of a block until the time is over
        costs the rest of the lap, brushing against it costs 3 points."""
        return self.config.block_min_clearance_m - 0.01 * min(self.tries, 3)

    def _to_robot(self, place):
        dx, dy = place[0] - self.pose[0], place[1] - self.pose[1]
        c, s = cos(self.pose[2]), sin(self.pose[2])
        return np.array([dx * c + dy * s, -dx * s + dy * c])

    def _track(self, found, lane):
        known = [(lane.to_lane(self._to_robot(b.place))[0, 0], b) for b in self.blocks]
        for block in found:
            middle = 0.5 * (block.start + block.end)
            near = [b for along, b in known if abs(along - middle) < 0.20]
            x, y = lane.to_robot(middle, 0.5 * (block.left + block.right))
            c, s = cos(self.pose[2]), sin(self.pose[2])
            place = np.array([self.pose[0] + x * c - y * s, self.pose[1] + x * s + y * c])
            if near:
                track = near[0]
                track.place = place if middle > 0.0 else track.place  # beside us only its side is visible
            elif middle > FRONT_M:
                track = TrackedBlock(place)
                self.blocks.append(track)
            else:
                continue   # something appeared beside or behind us: not a block we came up to
            track.seen += 1
            side = track.side if block.start < self.config.block_fix_side_m else self._expected_side(track)
            gap = find_gap(block, side, self._clearance, self.config.block_clearance_m)
            track.fits = gap is not None
            if gap is not None:
                side, target = gap
                same = track.seen > 1 and side == track.side
                track.target = 0.5 * (track.target + target) if same else target
                track.side = side

    def _expected_side(self, track):
        """The rules say that the blocks alternate. This is only a hint, find_gap() checks it."""
        nearer = [b for b in self.blocks if b is not track and b.seen >= self.config.block_confirm_scans
                  and self._to_robot(b.place)[0] < self._to_robot(track.place)[0]]
        return -nearer[-1].side if nearer else -self.last_side

    def _steer(self, lane, ahead):
        """Pure pursuit: aim at the point of the wanted path that is block_lookahead_m in front of us."""
        way = [(along + shift, b.target) for along, b in ahead for shift in (-0.09, 0.06)]
        if ahead[0][0] > 0.0:                             # stay in the middle until it is time to turn
            way.insert(0, (way[0][0] - self.config.block_approach_m, 0.0))
        way.append((way[-1][0] + 0.25, 0.0))              # after the last block back to the middle
        lookahead = self.config.block_lookahead_m
        across = float(np.interp(lookahead, *zip(*way)))
        x, y = lane.to_robot(lookahead, across)
        w = self.speed * 2.0 * y / (x * x + y * y)
        if abs(lane.heading) > self.config.block_max_heading and w * lane.heading < 0:
            w = 0.0                                        # already turned far enough away from the lane
        return float(clamp(w, -self.max_angular, self.max_angular))

    def back_off(self, now, scan, speed_now):
        """Something is right in front of us and we do not know the lane: stop, back up, look again."""
        if self.tries >= self.config.block_max_tries and self.back_from is None:
            return 0.0, 0.0, 'obstacle'
        v, w, reason = self._go_or_stop(now, scan, Lane(0.0, 0.0), 0.0, speed_now, fits=False)
        return v, w, 'obstacle' if v == 0.0 else reason

    def _go_or_stop(self, now, scan, lane, w, speed_now, fits):
        """Drive, or stop in front of the block, back up a little and look again. Never turn on the spot."""
        margin = self._clearance / 2
        # The robot turns at once but takes a moment to roll. Without this it would turn on the spot.
        rolling = clamp(abs(speed_now) / self.speed, 0.0, 1.3)
        if self.back_from is not None:
            # Turn towards the lane direction on the way back, so that the next try starts straighter.
            back_w = clamp(1.5 * lane.heading, -0.2, 0.2)
            enough = self.travelled - self.back_from >= self.config.block_back_m
            behind = scan[scan[:, 0] < 0.0]
            if enough or drives_into(behind, -self.config.block_back_speed, back_w, 0.08, margin):
                self.back_from = None
            else:
                return -self.config.block_back_speed, back_w * rolling, 'backing_off'
        if fits:
            # If this turn would touch a block, take the closest one that does not.
            for change in (0.0, 0.15, -0.15, 0.3, -0.3, 0.45, -0.45, 0.6, -0.6):
                turn = clamp(w + change, -self.max_angular, self.max_angular)
                if not drives_into(scan, self.speed, turn, self.config.block_stop_m - 0.03 * min(self.tries, 3), margin):
                    self.stuck_since = None
                    return self.speed, clamp(turn * rolling, -self.max_angular, self.max_angular), 'passing_block'
        if self.stuck_since is None or abs(speed_now) > 0.02:
            self.stuck_since = now
        if now - self.stuck_since > 0.8:
            self.stuck_since, self.back_from = None, self.travelled
            self.tries += 1
        return 0.0, 0.0, 'no_gap'
