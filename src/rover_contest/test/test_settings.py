"""config/settings.yaml must be complete and free of typing mistakes: ROS silently ignores a wrong name."""
import importlib.util
import re
from pathlib import Path

import pytest
import yaml

from rover_contest.lane_follower import LaneDetector

from test_wait_green_node import drive  # noqa: F401
from track_sim import ROBOT_PARAMS, robot_settings

PACKAGE = Path(__file__).parents[1]
SETTINGS = PACKAGE / 'config' / 'settings.yaml'
ELSEWHERE = {'checkpoints', 'wait_for_green', *vars(LaneDetector())}   # launch arguments, lane_thresholds.yaml


def test_lane_follower_reads_every_setting_and_nothing_else(drive):  # noqa: F811
    def scenario(robot):
        declared = robot.node.declared
        assert set(declared) - ELSEWHERE == set(robot_settings())
        for name, value in robot_settings().items():
            whole = isinstance(declared[name], int) and not isinstance(declared[name], bool)
            assert not whole or value == int(value), f'{name} must be a whole number'
            assert isinstance(value, bool) == isinstance(declared[name], bool), name
    drive(scenario, **ROBOT_PARAMS)


def test_bridge_reads_every_setting_and_nothing_else():
    code = (PACKAGE / 'rover_contest/mavlink_bridge.py').read_text(encoding='utf-8')
    content = yaml.safe_load(SETTINGS.read_text(encoding='utf-8'))
    names = set(content['/**']['ros__parameters']) | set(content['mavlink_bridge']['ros__parameters'])
    assert names == set(re.findall(r"self\.setting\('(\w+)'", code))


def test_whole_numbers_work_for_decimal_settings(drive):  # noqa: F811
    def scenario(robot):
        assert robot.node.brake.config.brake_hold_s == 2.0 and isinstance(robot.node.brake.config.brake_hold_s, float)
        assert robot.node.light_config.light_blob_min_px == 40
    drive(scenario, **{**ROBOT_PARAMS, 'brake_hold_s': 2, 'light_blob_min_px': 40.0})


def test_no_setting_is_written_twice():
    names = re.findall(r'^ +(\w+):', SETTINGS.read_text(encoding='utf-8'), re.M)
    names = [n for n in names if n != 'ros__parameters']
    assert len(names) == len(set(names))


def launch_file(name):
    spec = importlib.util.spec_from_file_location(name, PACKAGE / 'launch' / f'{name}.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_command_line_wins_over_the_file():
    pytest.importorskip('launch_ros')
    read_settings = launch_file('lane').read_settings
    nodes = read_settings(SETTINGS, {'max_linear': '0.2', 'avoid_obstacles': 'false', 'settings': 'x'})
    assert nodes['lane_follower']['max_linear'] == nodes['mavlink_bridge']['max_linear'] == 0.2
    assert nodes['lane_follower']['avoid_obstacles'] is False
    assert 'settings' not in nodes['lane_follower'] and nodes['lane_follower']['kp'] == 1.4


@pytest.mark.parametrize('name, checkpoints, programs', [
    ('lane', False, 3), ('checkpoints', True, 3), ('base', None, 2)])
def test_launch_files_pass_the_settings_on(name, checkpoints, programs, monkeypatch):
    launch = pytest.importorskip('launch')
    substitutions = pytest.importorskip('launch_ros.substitutions')
    monkeypatch.setattr(substitutions.FindPackageShare, 'find', lambda self, package: str(PACKAGE))
    context = launch.LaunchContext()
    context.launch_configurations['brake_hold_s'] = '2'      # as if given on the command line
    nodes, todo = [], [launch_file(name).generate_launch_description()]
    while todo:
        entity = todo.pop(0)
        if hasattr(entity, 'node_executable'):
            nodes.append(entity)
        else:
            todo = list(entity.visit(context) or []) + todo
    assert len(nodes) == programs
    if checkpoints is not None:
        from launch_ros.utilities import evaluate_parameters
        values = evaluate_parameters(context, nodes[-1]._Node__parameters)[0]
        assert values['checkpoints'] is checkpoints and values['brake_hold_s'] == 2
        assert values['max_linear'] == robot_settings()['max_linear']
