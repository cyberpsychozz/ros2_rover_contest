"""When record_run.py opens and closes runs. ROS is replaced by mocks, so this runs anywhere."""
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import yaml

SCRIPT = Path(__file__).resolve().parents[3] / 'tools/record_run.py'
MOCKED = ['rclpy', 'rclpy.node', 'rclpy.parameter', 'rclpy.qos', 'cv_bridge', 'geometry_msgs', 'geometry_msgs.msg',
          'nav_msgs', 'nav_msgs.msg', 'rcl_interfaces', 'rcl_interfaces.srv', 'sensor_msgs', 'sensor_msgs.msg',
          'std_msgs', 'std_msgs.msg']


class FakeNode:
    def __init__(self, _name):
        self.logger = MagicMock()

    def get_logger(self):
        return self.logger

    def create_subscription(self, *_args):
        pass

    create_timer = create_subscription

    def create_client(self, *_args):
        return MagicMock(**{'service_is_ready.return_value': False})


@pytest.fixture
def make(tmp_path, monkeypatch):
    for name in MOCKED:
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules['rclpy.node'].Node = FakeNode
    spec = importlib.util.spec_from_file_location('record_run_under_test', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = SimpleNamespace(now=100.0)
    module.time = SimpleNamespace(monotonic=lambda: clock.now, time=lambda: 1.7e9 + clock.now,
                                  strftime=lambda _f: 'run_20261228_120000')     # always the same second

    def build(**kwargs):
        rec = module.RunRecorder(tmp_path / 'runs', '--race', 'abc', **kwargs)

        def status(enabled, seconds=0.5):
            clock.now += seconds
            rec.on_mav(SimpleNamespace(data=json.dumps({'enabled': enabled})))
            rec.check_state()
        rec.status, rec.clock, rec.module = status, clock, module
        return rec
    build.runs = tmp_path / 'runs'
    return build


def meta(run):
    return json.loads((run / 'meta.json').read_text())


def lines(run):
    return [json.loads(line) for line in (run / 'telemetry.jsonl').read_text().splitlines()]


def test_two_attempts_give_two_complete_folders(make):
    rec = make()
    rec.status(False)
    assert not make.runs.exists()                       # nothing is written before the start
    for _ in range(2):
        rec.status(True)
        rec.status(True)
        rec.on_cmd(MagicMock(**{'twist.linear.x': 0.1, 'twist.angular.z': 0.0}))
        for _ in range(6):
            rec.status(False)
    runs = sorted(make.runs.iterdir())
    assert [r.name for r in runs] == ['run_20261228_120000', 'run_20261228_120000_2']
    for run in runs:
        m = meta(run)
        assert {'run', 'commit', 'branch', 'dirty', 'options', 'params', 'started_unix'} <= m.keys()
        assert m['run'] == run.name and m['options'] == '--race' and m['end_reason'] == 'control disabled'
        assert 2.0 <= m['ended_unix'] - m['started_unix'] - 0.5 <= 3.0
        assert [x['topic'] for x in lines(run)].count('/cmd_vel') == 1
        assert lines(run)[0]['t'] == 0.0 and (run / 'scans.jsonl').exists()
        assert (run / 'raw').is_dir() and (run / 'debug').is_dir()


def test_quick_restart_during_the_tail_opens_a_new_run(make):
    rec = make()
    rec.status(True)
    rec.status(False)
    rec.status(True)
    first, second = sorted(make.runs.iterdir())
    assert meta(first)['end_reason'] == 'enabled again' and rec.run_dir == second


def test_bridge_dies_or_recorder_is_stopped(make):
    rec = make()
    rec.status(True)
    run = rec.run_dir
    rec.clock.now += 5.0
    rec.check_state()
    assert meta(run)['end_reason'] == '/mavlink/status lost'
    rec.status(True)
    run = rec.run_dir
    assert meta(run)['ended_unix'] is None              # this is how a killed recorder looks
    rec.close_run('recorder stopped')
    assert meta(run)['ended_unix'] is not None


def test_low_disk_refuses_and_deletes_nothing(make):
    rec = make()
    rec.status(True)
    run = rec.run_dir
    rec.free_gb = lambda: 0.1
    rec.flush_all()
    assert rec.run_dir is None and meta(run)['end_reason'] == 'disk full'
    rec.status(False)
    rec.status(True)
    assert rec.run_dir is None and list(make.runs.iterdir()) == [run]


def test_parameters_arrive_later_without_blocking(make):
    rec = make()
    asked = []
    rec.param_clients['lane_follower'][0].service_is_ready.return_value = True
    rec.param_clients['lane_follower'][0].call_async.return_value.add_done_callback = asked.append
    get = rec.param_clients['lane_follower'][1].call_async.return_value
    get.add_done_callback = asked.append
    rec.module.parameter_value_to_python = lambda v: v
    rec.status(True)
    assert meta(rec.run_dir)['params'] == {}            # the run is open before any answer
    done = {'exception.return_value': None}
    asked[0](MagicMock(**done, **{'result.return_value.result.names': ['kp']}))
    asked[1](MagicMock(**done, **{'result.return_value.values': [1.4]}))
    assert meta(rec.run_dir)['params'] == {'lane_follower': {'kp': 1.4}}


def test_record_now_needs_no_control(make):
    rec = make(record_now=True)
    rec.status(False)
    assert rec.run_dir is not None and len(lines(rec.run_dir) or [1]) == 1


def test_logs_and_local_changes_are_kept_with_the_run(make, tmp_path):
    logs = tmp_path / 'logs'
    logs.mkdir()
    (logs / 'lane.log').write_text('old\n' * 300_000 + 'the end\n')
    (logs / 'other.log').write_text('not ours')
    rec = make(logs=logs)
    rec.changes = b'a patch'
    rec.status(True)
    run = rec.run_dir
    rec.close_run('control disabled')
    assert (run / 'changes.patch').read_bytes() == b'a patch'
    assert [p.name for p in (run / 'logs').iterdir()] == ['lane.log']
    text = (run / 'logs/lane.log').read_text()
    assert text.endswith('the end\n') and len(text) == rec.module.LOG_END_BYTES


def test_settings_of_the_recorder(make, tmp_path):
    rec = make()
    read, default = rec.module.read_config, rec.module.RecordConfig()
    assert read(rec.module.SETTINGS) == default            # the file and the code say the same
    names = yaml.safe_load(rec.module.SETTINGS.read_text())['run_recorder']['ros__parameters']
    assert set(names) == set(vars(default))
    changed = read(rec.module.SETTINGS, ['record_raw_fps:=0', 'max_linear:=0.2'])
    assert changed.record_raw_fps == 0.0 and changed.record_debug_fps == 5.0
    old = tmp_path / 'old.yaml'
    old.write_text('lane_follower: {ros__parameters: {}}')  # a copy of settings.yaml from before this block
    assert read(old) == default


@pytest.mark.parametrize('fps, pictures', [(3.0, 3), (1.0, 1), (0.0, 0)])
def test_picture_rate(make, fps, pictures):
    rec = make()
    rec.config = rec.module.RecordConfig(record_raw_fps=fps)
    rec.module.cv = MagicMock()
    rec.status(True)
    for _ in range(10):
        rec.clock.now += 0.1
        rec.on_raw(MagicMock())
    assert rec.raw_idx == pictures
