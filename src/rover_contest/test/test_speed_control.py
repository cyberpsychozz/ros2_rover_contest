"""Speed control, checked on a small model of the robot.

The model is ArduPilot's speed regulator with its standard gains plus friction. First it has to
reproduce the bench test of 2026-12-25, only then it is used to check SpeedController. It is
still a model: it overestimates distances by about 20%, and says nothing about steering.
"""
import math
import time
from collections import deque
from pathlib import Path

import pytest
import yaml

from rover_contest.mavlink_bridge import MavlinkBridgeNode, SpeedController, clamp

ODOM_SCALE = 0.75
DT = 0.02


class ModelRover:
    """Inside, speeds are as the Pixhawk sees them, i.e. 1/0.75 of the real ones."""

    def __init__(self, stick=0.60, roll=0.50, strength=0.92, lag_s=0.1, inertia_s=0.4):
        self.stick, self.roll, self.strength, self.inertia_s = stick, roll, strength, inertia_s
        self.target = self.memory = self.speed = self.power = self.lowest_power = 0.0
        self.reports = deque([0.0] * int(round(lag_s / DT)))

    def step(self, thrust):
        """Advance by DT and return the delayed real speed that the bridge would see."""
        self.target += clamp(thrust * 2.0 - self.target, 1.0 * DT)
        error = self.target - self.speed
        power = 0.45 * self.target - 0.2 * self.speed + self.memory
        if not (power >= 1.0 and error > 0.0 or power <= 0.0 and error < 0.0):
            self.memory += 0.2 * error * DT
        if thrust == 0.0 and self.target < 1e-6 and self.speed < 0.1:
            power = self.memory = 0.0   # the Pixhawk switches the motors off below 0.1 m/s
        self.lowest_power = min(self.lowest_power, power)
        self.power = min(max(power, 0.0), 1.0)
        turns = self.power > (self.roll if self.speed > 0.02 else self.stick)
        settled = max(0.0, (self.power - self.roll) * self.strength) if turns else 0.0
        self.speed += (settled - self.speed) * DT / self.inertia_s
        self.reports.append(self.speed)
        return self.reports.popleft() * ODOM_SCALE

    @property
    def real_speed(self):
        return self.speed * ODOM_SCALE


ROVERS = {
    'as measured': {},
    'weak battery': dict(stick=0.65, roll=0.52, strength=0.78, lag_s=0.25),
    'full battery': dict(stick=0.55, roll=0.45, strength=1.06, lag_s=0.25, inertia_s=0.3),
    'slow reports': dict(lag_s=0.3, inertia_s=0.6),
}


def controller(**changes):
    path = Path(__file__).parents[1] / 'config' / 'settings.yaml'
    values = yaml.safe_load(path.read_text(encoding='utf-8'))['mavlink_bridge']['ros__parameters']
    names = dict(thrust_per_ms='thrust_per_ms', max_thrust='max_thrust', gain='speed_gain', integral='speed_integral',
                 start_thrust='start_thrust', brake_thrust='brake_thrust', start_boost_s='start_boost_s',
                 brake_until='brake_until', brake_max_s='brake_max_s')
    return SpeedController(**{**{name: values[setting] for name, setting in names.items()}, **changes})


def drive(rover, control, *plan):
    """plan: (wanted speed, seconds), ... Returns the real speed every DT."""
    speeds, seen, thrust = [], 0.0, 0.0
    for wanted, seconds in plan:
        for _ in range(int(round(seconds / DT))):
            if len(speeds) % 5 == 0:  # the bridge sends 10 commands a second
                thrust = control.step(wanted, seen, 0.1)
            seen = rover.step(thrust)
            speeds.append(rover.real_speed)
    return speeds


def seconds_until(speeds, condition):
    return next((i * DT for i, v in enumerate(speeds) if condition(v)), math.inf)


@pytest.mark.parametrize('thrust, seconds, top_speed', [(0.50, 5, 0.46), (0.30, 8, 0.36), (0.20, 8, 0.17)])
def test_model_reproduces_the_bench_test(thrust, seconds, top_speed):
    rover = ModelRover()
    for _ in range(int(seconds / DT)):
        rover.step(thrust)
    assert rover.speed == pytest.approx(top_speed, abs=0.03)


def test_calibration_alone_would_not_start_the_robot():
    plain = controller(gain=0.0, integral=0.0, start_thrust=0.0)
    assert max(drive(ModelRover(), plain, (0.20, 6))) == 0.0


@pytest.mark.parametrize('name', ROVERS)
@pytest.mark.parametrize('wanted', [0.10, 0.15, 0.20, 0.25])
def test_starts_quickly_and_holds_the_speed(name, wanted):
    speeds = drive(ModelRover(**ROVERS[name]), controller(), (wanted, 8))
    assert seconds_until(speeds, lambda v: v > 0.02) < 1.5
    average = sum(speeds[200:]) / len(speeds[200:])
    assert average == pytest.approx(wanted, rel=0.15)   # the limit from the task
    assert max(speeds) < wanted + 0.11


@pytest.mark.parametrize('name', ROVERS)
def test_slows_down_for_a_bend(name):
    speeds = drive(ModelRover(**ROVERS[name]), controller(), (0.30, 6), (0.20, 4))
    bend = speeds[300:]
    assert seconds_until(bend, lambda v: v < 0.23) < 1.0
    assert min(bend) > 0.12


@pytest.mark.parametrize('name', ROVERS)
@pytest.mark.parametrize('speed, seconds, metres', [(0.20, 2.2, 0.22), (0.30, 3.0, 0.38)])
def test_stops_without_driving_back(name, speed, seconds, metres):
    rover = ModelRover(**ROVERS[name])
    stop = drive(rover, controller(), (speed, 6), (0.0, 5))[300:]
    assert seconds_until(stop, lambda v: v < 0.02) < seconds
    assert sum(stop) * DT < metres
    assert rover.lowest_power > -0.05


def test_without_braking_the_robot_would_roll_on():
    stop = drive(ModelRover(), controller(brake_thrust=0.0), (0.30, 6), (0.0, 5))[300:]
    assert seconds_until(stop, lambda v: v < 0.02) > 4.0


def test_braking_is_short_and_only_after_driving():
    control = controller()
    assert control.step(0.0, 0.30, 0.1) == 0.0      # pushed by hand: do not fight it
    control.step(0.20, 0.20, 0.1)
    thrusts = [control.step(0.0, 0.20, 0.1) for _ in range(30)]   # the report is stuck
    assert thrusts[0] == -0.30 and thrusts[-1] == 0.0
    assert thrusts.count(-0.30) in (14, 15)
    control.step(-0.20, -0.20, 0.1)
    assert control.step(0.0, -0.20, 0.1) == 0.30    # stopping while reversing
    assert control.step(0.0, None, 0.1) == 0.0      # no speed report: no braking


def test_never_reverses_to_slow_down_and_respects_the_limit():
    control = controller()
    assert control.step(0.30, 0.0, 0.1) == 0.85
    assert control.step(0.10, 0.35, 0.1) == 0.0


def test_reversing_mirrors_driving_forward():
    forward, backward = controller(), controller()
    for seen in (0.0, 0.0, 0.05, 0.12, 0.2, 0.16):
        assert backward.step(-0.15, -seen, 0.1) == -forward.step(0.15, seen, 0.1)


def test_blocked_robot_is_boosted_only_for_a_moment():
    control = controller(gain=1.0)
    thrusts = [control.step(0.10, 0.0, 0.1) for _ in range(40)]
    assert thrusts[0] == 0.70
    assert thrusts[-1] == pytest.approx(0.67 * 0.20)
    assert control.correction == 0.0


def test_stale_odometry_means_no_boost_and_no_correction():
    control = controller()
    control.step(0.20, 0.10, 0.1)
    assert control.correction > 0.0
    assert control.step(0.20, None, 0.1) == pytest.approx(0.134)
    assert control.correction == 0.0


def test_stop_forgets_the_correction():
    control = controller()
    for _ in range(5):
        control.step(0.20, 0.10, 0.1)
    control.step(0.0, 0.10, 0.1)
    assert control.correction == 0.0


def test_bridge_measures_real_speed_and_notices_stale_odometry():
    node = MavlinkBridgeNode.__new__(MavlinkBridgeNode)
    vars(node).update(odom_scale=0.75, ned_vel=(0.0, 0.4), yaw_ned=math.pi / 2, yawspeed_ned=0.0,
                      pos_mono=time.monotonic())
    assert node.measured_speed() == pytest.approx(0.30)
    node.pos_mono -= 1.0
    assert node.measured_speed() is None
    node.pos_mono = None
    assert node.measured_speed() is None
