"""Stop at a chosen place although the robot rolls on after a stop command. No ROS in this file."""
from dataclasses import dataclass

from .track import clamp

STANDING_MS = 0.02    # slower than this counts as standing


@dataclass(frozen=True)
class StopConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    stop_roll_s: float = 0.9
    stop_slow_down: float = 0.6


def speed_to_stop(remaining_m, speed_now, slowest, fastest, config=StopConfig()):
    """Speed to ask for if the robot has to stand after remaining_m. 0.0 means: brake now.

    The robot gets slower on the way, because the roll grows with the speed: about 6 cm from
    0.10 m/s, but 30 cm from 0.30 m/s."""
    if remaining_m <= abs(speed_now) * config.stop_roll_s:
        return 0.0
    return clamp(config.stop_slow_down * remaining_m, min(slowest, fastest), fastest)


class StandTimer:
    """How long the robot has really been standing, by its wheels."""

    def __init__(self):
        self.since = None

    def update(self, now, speed):
        if abs(speed) > STANDING_MS:
            self.since = None
        elif self.since is None:
            self.since = now
        return 0.0 if self.since is None else now - self.since
