"""Decisions of start_robot.sh, with fake processes: nothing real is started or killed."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
FAKES = {
    # $PROCS is the list of "running" processes, one command line per row.
    'pgrep': 'grep -Eq -- "$2" "$PROCS"',
    'pkill': 'grep -Eq -- "$3" "$PROCS" || exit 1\n'
             'echo "kill $3" >>"$LOG"; grep -Ev -- "$3" "$PROCS" >"$PROCS.new"; mv "$PROCS.new" "$PROCS"',
    'setsid': 'shift; echo "$*" >>"$LOG"; echo "$*" >>"$PROCS"\ncase "$*" in\n'
              '*base.launch.py*) printf "lib/rover_contest/mavlink_bridge\\nv4l2_camera_node\\n" >>"$PROCS";;\n'
              '*sllidar_c1*) echo sllidar_node >>"$PROCS";; esac',
    'python3': 'shift; echo "ready $*" >>"$LOG"; [ "$1" != "$FAIL" ]',
    'hostname': 'echo robot',
    'git': 'echo abc1234',
}


@pytest.fixture
def robot(tmp_path):
    repo = tmp_path / 'rover'
    (repo / 'tools').mkdir(parents=True)
    shutil.copy(REPO / 'tools/start_robot.sh', repo / 'tools')
    (repo / 'tools/robot-env.bash').write_text('')
    package = repo / 'src/rover_contest'
    shutil.copytree(REPO / 'src/rover_contest/launch', package / 'launch')
    shutil.copytree(REPO / 'src/rover_contest/config', package / 'config')
    (package / 'rover_contest').mkdir()
    bridge = package / 'rover_contest/mavlink_bridge.py'
    bridge.write_text('v1\n')
    for name, body in FAKES.items():
        path = tmp_path / 'bin' / name
        path.parent.mkdir(exist_ok=True)
        path.write_text(f'#!/bin/bash\n{body}\n')
        path.chmod(0o755)
    log, procs = tmp_path / 'log', tmp_path / 'procs'
    procs.write_text('')
    env = {**os.environ, 'PATH': f'{tmp_path}/bin:{os.environ["PATH"]}', 'HOME': str(tmp_path),
           'LOG': str(log), 'PROCS': str(procs), 'ROVER_LOG_DIR': str(tmp_path)}

    def run(*args, fail=''):
        log.write_text('')
        result = subprocess.run(['bash', str(repo / 'tools/start_robot.sh'), *args], env={**env, 'FAIL': fail},
                                capture_output=True, text=True, stdin=subprocess.DEVNULL, timeout=30)
        result.out = result.stdout + result.stderr
        result.steps = log.read_text()
        return result

    run.bridge, run.procs, run.settings = bridge, procs, package / 'config/settings.yaml'
    return run


def test_base_stays_up_until_its_code_or_arguments_change(robot):
    first = robot('--practice')
    assert first.returncode == 0, first.out
    assert 'base.launch.py' in first.steps and 'wait_for_green:=false' in first.steps
    assert 'PRACTICE' in first.out

    again = robot('--race')
    assert again.returncode == 0 and 'Base keeps running' in again.out
    assert 'base.launch.py' not in again.steps and 'wait_for_green:=true' in again.steps
    assert again.steps.count('checkpoints.launch.py') == 1
    # control is checked, the driver killed, control switched off, and only then a new driver starts
    order = [again.steps.index(s) for s in ('ready disabled', 'kill ', 'ready stop', 'ros2 launch rover_contest')]
    assert order == sorted(order)

    robot.bridge.write_text('v2\n')
    assert 'RESTARTING BASE' in robot('--race').out
    changed = robot('--practice', 'max_linear:=0.15')
    assert 'RESTARTING BASE' in changed.out and changed.steps.count('max_linear:=0.15') >= 2


def test_only_bridge_settings_restart_the_base(robot):
    robot('--practice')
    text = robot.settings.read_text()
    robot.settings.write_text(text.replace('kp: 1.40', 'kp: 1.10   # calmer'))
    assert 'Base keeps running' in robot('--practice').out
    robot.settings.write_text(text.replace('brake_thrust: 0.30', 'brake_thrust: 0.20'))
    assert 'RESTARTING BASE' in robot('--practice').out


def test_recorder_gets_the_same_settings(robot, tmp_path):
    steps = robot('--race', 'record_raw_fps:=5').steps
    line = next(x for x in steps.splitlines() if 'record_run.py' in x)
    assert f'{tmp_path}/runs' in line and f'--settings={robot.settings}' in line and line.endswith('record_raw_fps:=5')
    assert f'--logs={tmp_path}' in line
    view = next(x for x in steps.splitlines() if 'live_view.py' in x)
    assert f'--runs {tmp_path}/runs' in view and f'--settings {robot.settings}' in view
    assert view.endswith('record_raw_fps:=5')
    assert ':8080/runs' in robot('--practice').out


def add_hud_key(home):
    (home / 'hud').mkdir()
    (home / 'hud/config.robot.json').write_text('{}')


def test_hud_starts_and_stops_with_every_run(robot, tmp_path):
    add_hud_key(tmp_path)
    for mode in ('--practice', '--race'):
        result = robot(mode)
        assert result.returncode == 0 and 'HUD       : sending' in result.out
        assert robot.procs.read_text().count('hud/robot_node.py') == 1      # the old one was stopped
    line = next(x for x in result.steps.splitlines() if 'hud/robot_node.py' in x)
    assert f'--config {tmp_path}/hud/config.robot.json' in line and 'config/track.yaml' in line
    robot('--stop')
    assert 'hud/robot_node.py' not in robot.procs.read_text()


def test_hud_can_be_switched_off(robot, tmp_path):
    add_hud_key(tmp_path)
    result = robot('--practice', 'hud_enabled:=false')
    assert result.returncode == 0 and 'robot_node.py' not in result.steps and 'HUD       : off' in result.out
    robot.settings.write_text(robot.settings.read_text().replace('hud_enabled: true', 'hud_enabled: false'))
    assert 'robot_node.py' not in robot('--race').steps
    assert 'robot_node.py' in robot('--race', 'hud_enabled:=true').steps
    wrong = robot('--race', 'hud_enabled:=maybe')
    assert wrong.returncode != 0 and wrong.steps == ''


def test_a_missing_hud_key_does_not_stop_the_start(robot):
    result = robot('--race')
    assert result.returncode == 0 and 'HUD       : NOT RUNNING' in result.out
    assert 'robot_node.py' not in result.steps


def test_another_settings_file(robot, tmp_path):
    variant = tmp_path / 'fast.yaml'
    variant.write_text(robot.settings.read_text())
    result = robot('--practice', f'settings:={variant}')
    assert result.returncode == 0 and result.steps.count(f'settings:={variant}') >= 2
    assert robot('--practice', 'settings:=/no/such/file.yaml').returncode != 0


def test_touches_nothing_while_control_is_on(robot):
    assert robot('--practice').returncode == 0
    before = robot.procs.read_text()
    result = robot('--practice', fail='disabled')
    assert result.returncode != 0 and 'not touching anything' in result.out
    assert robot.procs.read_text() == before and result.steps == 'ready disabled\n'


def test_does_not_start_a_driver_if_control_off_is_not_confirmed(robot):
    assert robot('--practice').returncode == 0
    result = robot('--practice', fail='stop')
    assert result.returncode != 0 and 'ros2 launch rover_contest' not in result.steps


def test_starting_never_switches_control_on(robot):
    for mode in ('--practice', '--race'):
        assert 'ready go' not in robot(mode).steps
    assert robot('--go', 'race').steps == 'ready go race\n'


def test_missing_sensor_is_an_error(robot):
    assert 'base is not ready' in robot('--race', fail='base').out


@pytest.mark.parametrize('args', [
    [], ['--practice', '--race'], ['--go'], ['--race', '--no-record'], ['--race', '--no-checkpoints'],
    ['--race', 'wait_for_green:=false'], ['--practice', 'max_linaer:=0.1'], ['--auto-go', '--practice']])
def test_bad_options_start_nothing(robot, args):
    result = robot(*args)
    assert result.returncode != 0 and result.steps == ''


def test_stop_stops_everything(robot):
    assert robot('--race').returncode == 0
    assert robot('--stop').steps.startswith('ready stop')
    assert robot.procs.read_text() == ''
