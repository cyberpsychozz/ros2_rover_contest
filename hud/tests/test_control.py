"""Run from the hud folder:  python -m pytest tests/test_control.py"""
import math
import stat
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from control import Control, OwnerCode, TurnMemory, code_proof

SETTINGS = {'hud_manual_min_speed': 0.1, 'hud_manual_max_speed': 0.42, 'hud_manual_max_turn': 0.85, 'hud_manual_unturn': 0.88,
            'hud_drive_timeout_s': 0.4, 'hud_manual_idle_s': 60.0, 'hud_zero_wait_s': 3.0, 'hud_prepare_tries': 3}


class FakeRobot:
    """Behaves like the bridge: control only goes on when Guided and the switch on the robot is on."""

    def __init__(self):
        self.now, self.on, self.mode, self.switch = 100.0, False, 4, True
        self.absent, self.log, self.still = [], [], True
        self.drivers, self.script_results = 1, []
        self.during_guided = None

    def clock(self): return self.now
    def sleep(self, s): self.now += s
    def enabled(self): return self.on
    def problems(self): return [] if self.switch else ['Rover is Disarmed']
    def missing(self): return self.absent
    def steady(self): return self.still
    def turn_rate(self): return None
    def pixhawk_mode(self): return self.mode
    def running_mode(self): return None
    def zero(self): self.log.append('zero')
    def other_drivers(self): return self.drivers

    def request_guided(self):
        self.mode = 15
        if self.during_guided:
            self.during_guided()

    def send_enable(self, on):
        self.log.append('on' if on else 'off')
        ok = not on or (self.switch and self.mode == 15)
        self.on = on and ok
        if not on:
            self.mode = 4
        return lambda _timeout: (ok, 'ok' if ok else 'Rover is Disarmed')

    def stop_driver(self):
        self.log.append('driver stopped')
        self.drivers = 0

    def start_script(self, mode, restart_base):
        self.log.append(f'script {mode}{" restart" if restart_base else ""}')
        self.drivers = 1
        return self.script_results.pop(0) if self.script_results else (True, '')


@pytest.fixture
def made():
    robot = FakeRobot()
    control = Control(robot, SETTINGS, robot.clock, robot.sleep)
    control.boot()
    robot.log.clear()
    return control, robot


def do(control, name, **data):
    control.command({'cmd': name, **data})
    while not control.jobs.empty():
        control.work(*control.jobs.get())


def test_power_on_ends_in_idle_with_motors_off():
    robot = FakeRobot()
    robot.script_results = [(False, 'MISSING camera'), (True, '')]
    control = Control(robot, SETTINGS, robot.clock, robot.sleep)
    control.boot()
    assert (control.state, control.mode, control.busy) == ('idle', 'race', False)
    assert robot.log == ['script race', 'script race restart'] and 'on' not in robot.log


def test_restarting_this_program_leaves_a_run_alone():
    robot = FakeRobot()
    robot.on = True
    control = Control(robot, SETTINGS, robot.clock, robot.sleep)
    control.boot()
    assert control.state == 'running' and robot.log == []


def test_carrying_it_around_changes_nothing(made):
    control, robot = made
    robot.still = False
    for _ in range(100):
        robot.now += 1
        control.tick()
        control.drive(1, 1)
        assert control.output() is None
    assert control.state == 'idle' and robot.log == []


def test_zero_then_start_then_stop(made):
    control, robot = made
    do(control, 'zero')
    assert control.state == 'zeroed'
    do(control, 'start')
    assert control.state == 'running' and robot.on
    do(control, 'stop')
    assert control.state == 'idle' and not robot.on
    assert robot.log == ['zero', 'on', 'off']


def test_start_works_without_zero_and_drift_does_not_block_zero(made):
    control, robot = made
    robot.still = False
    do(control, 'zero')
    assert control.state == 'zeroed' and 'drifting' in control.note
    do(control, 'stop')
    do(control, 'start')
    assert control.state == 'running'


def test_run_survives_a_lost_phone(made):
    control, robot = made
    do(control, 'start')
    robot.now += 600
    control.tick()
    assert control.state == 'running' and robot.on and control.output() is None


def test_run_refuses_everything_except_stop(made):
    control, robot = made
    do(control, 'start')
    robot.log.clear()
    for name in ('zero', 'start', 'manual_on', 'prepare'):
        do(control, name)
        assert control.state == 'running' and robot.log == [], name


@pytest.mark.parametrize('name', ['start', 'manual_on'])
def test_stop_during_the_start_wins(made, name):
    control, robot = made
    robot.during_guided = control.stop
    do(control, name)
    assert control.state == 'idle' and not robot.on and 'on' not in robot.log


def test_switch_on_the_robot_is_off(made):
    control, robot = made
    robot.switch = False
    do(control, 'start')
    assert control.state == 'idle' and 'Safety button' in control.note and robot.log[-1] == 'off'


def test_missing_sensor_is_named(made):
    control, robot = made
    robot.absent = ['camera']
    do(control, 'start')
    assert control.state == 'idle' and 'camera' in control.note and robot.log == []


def test_manual_driving(made):
    control, robot = made
    do(control, 'manual_on')
    assert control.state == 'manual' and robot.log == ['driver stopped', 'on']
    assert control.output() == (0.0, 0.0)
    control.drive(1, 0)
    assert control.output() == (pytest.approx(0.42), 0.0)
    control.drive(-0.5, 1)
    assert control.output() == (pytest.approx(-0.26), pytest.approx(-0.85))
    for part in (0.1, 0.5, -0.5):               # n% of the slider = n% of the turn speed
        control.drive(-0.5, part)
        assert control.output()[1] == pytest.approx(-0.85 * part)
    for bad in (float('nan'), None, True, 'x'):
        control.drive(bad, 0)
    assert control.output()[0] == pytest.approx(-0.26)
    robot.now += 0.5                            # phone gone
    assert control.output() == (0.0, 0.0) and control.state == 'manual'
    do(control, 'manual_off')
    assert control.state == 'idle' and not robot.on and robot.log[-1] == 'script race' and robot.drivers == 1


def test_manual_never_runs_next_to_the_race_code(made):
    control, robot = made
    robot.stop_driver = lambda: None
    do(control, 'manual_on')
    assert 'on' not in robot.log and control.state == 'idle' and 'did not stop' in control.note


def test_forgotten_manual_mode_goes_back(made):
    control, robot = made
    do(control, 'manual_on')
    robot.now += 61
    control.output()
    while not control.jobs.empty():
        control.work(*control.jobs.get())
    assert control.state == 'idle' and not robot.on and not control.busy


def test_button_on_the_robot_ends_manual_mode(made):
    control, robot = made
    do(control, 'manual_on')
    robot.now += 2
    robot.on = robot.switch = False
    control.tick()
    assert control.state == 'preparing' and control.output() is None


def test_start_from_the_terminal_is_shown(made):
    control, robot = made
    robot.on, robot.now = True, robot.now + 2
    control.tick()
    assert control.state == 'running'


def test_a_bug_in_a_job_switches_the_motors_off(made):
    control, robot = made
    robot.request_guided = lambda: 1 / 0
    do(control, 'start')
    assert control.state == 'problem' and robot.log[-1] == 'off' and not control.busy


class Pixhawk:
    """Its turn controller with the numbers from run_20261228_033354. Motor units: 0 = off, 430 = the wheels break loose."""

    def __init__(self):
        self.i = self.w = 0.0

    def step(self, wanted, rolling, dt):
        self.i += 176 * (wanted - self.w) * dt
        push = self.i + 120 * wanted + 80 * (wanted - self.w)
        if rolling:
            goal = push / 350
        elif abs(push) < (430 if abs(self.w) < 0.02 else 330):
            goal = 0.0
        else:
            goal = math.copysign(abs(push) - 330, push) / 230
        self.w += (goal - self.w) * dt / 0.15


def drive_plan(strength, plan):
    """plan: (seconds, turn, rolling). Returns [(time, real turn, degrees turned)] at 20 Hz."""
    pixhawk, memory = Pixhawk(), TurnMemory(strength, 0.85)
    now, angle, seen = 0.0, 0.0, []
    for seconds, turn, rolling in plan:
        for _ in range(round(seconds * 20)):
            out = memory.step(turn, pixhawk.w, rolling, now)
            for _ in range(5):
                pixhawk.step(out, rolling, 0.01)
                angle += math.degrees(pixhawk.w) * 0.01
            now += 0.05
            seen.append((now, pixhawk.w, angle))
    return seen


def starts_after(seen, begin, sign):
    return next(t for t, w, _ in seen if t > begin and w * sign > 0.1) - begin


def test_turn_memory_as_measured_without_it():
    seen = drive_plan(0, [(4.5, 0.85, False), (1.7, 0, False), (6, -0.85, False)])
    assert starts_after(seen, 0, 1) == pytest.approx(1.7, abs=0.4)
    assert starts_after(seen, 6.2, -1) == pytest.approx(4.4, abs=0.6)


def test_turn_the_other_way_starts_sooner():
    seen = drive_plan(0.88, [(4.5, 0.85, False), (1.7, 0, False), (6, -0.85, False)])
    print('other way:', starts_after(seen, 6.2, -1))
    assert starts_after(seen, 6.2, -1) < 2.9
    seen = drive_plan(0.88, [(4.5, 0.85, False), (3, 0, False), (6, -0.85, False)])
    print('other way after 3 s:', starts_after(seen, 7.5, -1))
    assert starts_after(seen, 7.5, -1) < 2.2


@pytest.mark.parametrize('side', [1, -1])
def test_straight_after_a_turn_is_straight(side):
    def curve(strength):
        seen = drive_plan(strength, [(4.5, 0.85 * side, False), (1.7, 0, False), (3, 0, True)])
        rest = seen[124:]                           # from 6.2 s, where it drives off
        return max(abs(a - rest[0][2]) for _, _, a in rest)
    print('curve without, with:', curve(0), curve(0.88))
    assert curve(0) > 25 and curve(0.88) < curve(0) / 3


def test_standing_robot_does_not_move_while_the_memory_empties():
    seen = drive_plan(0.88, [(4.5, 0.85, False), (8, 0, False)])
    assert abs(seen[-1][2] - seen[105][2]) < 1      # from 5.3 s, when it stands again


def test_wrong_guess_cannot_turn_the_standing_robot():
    pixhawk, memory = Pixhawk(), TurnMemory(0.88, 0.85)
    memory.stored = 99.0        # we think there is a lot, but the Pixhawk remembers nothing
    memory.step(0.0, 0.0, False, 0.0), memory.step(0.0, 0.0, False, 0.05)
    for i in range(300):
        out = memory.step(0.0, pixhawk.w, False, 0.1 + i * 0.05)
        for _ in range(5):
            pixhawk.step(out, False, 0.01)
        assert pixhawk.w == 0.0


def test_turn_memory_needs_the_real_turn_and_can_be_off():
    memory = TurnMemory(0.88, 0.85)
    memory.step(0.85, 0.0, False, 0.0), memory.step(0.85, 0.0, False, 0.2)
    assert memory.step(0.0, 0.0, False, 0.4) < 0
    assert memory.step(0.0, None, False, 0.6) == 0.0 and memory.step(0.0, 0.0, False, 0.8) == 0.0
    off = TurnMemory(0, 0.85)
    assert [off.step(0.85, 0, False, 0.0), off.step(0.0, 0, False, 0.2)] == [0.85, 0.0]


def test_owner_code(tmp_path):
    now = [0.0]
    code = OwnerCode('t' * 40, tmp_path / 'code', 60, lambda: now[0])
    first = code.code
    assert len(first) == 8 and (tmp_path / 'code').read_text().strip() == first
    assert stat.S_IMODE((tmp_path / 'code').stat().st_mode) == 0o600
    assert first not in str(code.message()) and code.message()['proof'] == code_proof('t' * 40, first)
    now[0] = 61
    assert code.expired()
    code.renew()
    assert not code.expired() and (tmp_path / 'code').read_text().strip() == code.code
