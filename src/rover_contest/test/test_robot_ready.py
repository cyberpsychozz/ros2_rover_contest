"""robot_ready.py go: every way in which it must NOT switch control on. ROS is mocked."""
import importlib.util
import io
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / 'tools/robot_ready.py'
MOCKED = ['rclpy', 'rclpy.node', 'rclpy.qos', 'nav_msgs', 'nav_msgs.msg', 'rcl_interfaces', 'rcl_interfaces.srv',
          'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg', 'std_srvs', 'std_srvs.srv']


class FakeRobot:
    """Stands in for Checker: remembers every enable_control call."""

    def __init__(self, mode='race', enabled=False, fresh=True, accepts=True):
        self.mode, self.fresh, self.accepts = mode, fresh, accepts
        self.status = {'enabled': enabled, 'mode': 15}
        self.control = []

    def running_mode(self):
        return self.mode

    def wait_fresh(self, names, _timeout):
        return self.fresh or names == ['bridge']

    def wait(self, condition, _timeout):
        return condition()

    def get_node_names(self):
        return ['run_recorder']

    def call(self, *_args):
        return SimpleNamespace(success=True)

    def set_control(self, on):
        self.control.append(on)
        self.status['enabled'] = on and self.accepts
        return SimpleNamespace(success=self.accepts, message='Rover is Disarmed')


@pytest.fixture
def go(monkeypatch):
    for name in MOCKED:
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules['rclpy.node'].Node = object
    spec = importlib.util.spec_from_file_location('robot_ready_under_test', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.select = SimpleNamespace(select=lambda r, _w, _x, _t: (r, [], []))   # input is always waiting

    def run(robot, wanted='race', typed='go\n\n'):
        monkeypatch.setattr(sys, 'stdin', io.StringIO(typed))
        return module.go(robot, wanted)
    return run


@pytest.mark.parametrize('robot, typed', [
    (FakeRobot(mode='practice'), 'go\n'), (FakeRobot(mode=None), 'go\n'), (FakeRobot(enabled=True), 'go\n'),
    (FakeRobot(fresh=False), 'go\n'), (FakeRobot(), '\n'), (FakeRobot(), '')])
def test_control_is_not_switched_on(go, robot, typed):
    assert not go(robot, typed=typed)
    assert robot.control == []


def test_go_then_enter_stops(go):
    robot = FakeRobot()
    assert go(robot)
    assert robot.control == [True, False]


def test_refused_by_bridge_is_switched_off_again(go):
    robot = FakeRobot(accepts=False)
    assert not go(robot)
    assert robot.control == [True, False]
