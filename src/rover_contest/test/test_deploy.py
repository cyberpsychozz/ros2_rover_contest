"""deploy.sh against throwaway git repositories, with a fake ssh that runs the script locally."""
import os
import subprocess
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[3] / 'tools'
PKG = 'src/rover_contest/rover_contest'


def write(path: Path, text: str, mode: int = 0o644) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(mode)


class World:
    """github.git, the Mac's clone, the robot's clone, and fake ssh/ros2/colcon/pgrep."""

    def __init__(self, root: Path) -> None:
        self.root = root
        self.mac = root / 'mac'
        self.robot = root / 'home' / 'rover'
        self.log = root / 'log'
        self.log.write_text('')
        self.env = {
            **os.environ, 'HOME': str(root / 'home'), 'LOG': str(self.log),
            'PATH': f'{root}/bin:{os.environ["PATH"]}',
            'SSH_CMD': f'{root}/bin/fake_ssh', 'ROS_SETUP': '/dev/null',
            'GIT_CONFIG_GLOBAL': '/dev/null', 'GIT_CONFIG_SYSTEM': '/dev/null',
            'GIT_AUTHOR_NAME': 't', 'GIT_AUTHOR_EMAIL': 't@example.com',
            'GIT_COMMITTER_NAME': 't', 'GIT_COMMITTER_EMAIL': 't@example.com',
        }
        fakes = {
            'fake_ssh': 'echo "ssh $1" >>"$LOG"; shift; cd "$HOME"; exec bash -c "$*"',
            'pgrep': '[ -n "$BRIDGE" ]',
            'ros2': '[ "$BRIDGE" = silent ] || echo "{\\"hb_ok\\": true, \\"enabled\\": $BRIDGE}"',
            'timeout': 'shift; exec "$@"',      # macOS has no timeout
            'colcon': 'echo colcon >>"$LOG"; mkdir -p install; ! grep -q BROKEN src/rover_contest/setup.py',
        }
        for name, body in fakes.items():
            write(root / 'bin' / name, f'#!/bin/bash\n{body}\n', 0o755)
        self.git(root, 'init', '-q', '--bare', '-b', 'main', 'github.git')
        self.git(root, 'clone', '-q', 'github.git', 'mac')
        for name in ('deploy.sh', 'deploy_on_robot.sh', 'robot-env.bash'):
            write(self.mac / 'tools' / name, (TOOLS / name).read_text(), 0o755)
        write(self.mac / 'tools/start_robot.sh', '#!/bin/bash\necho "start $*" >>"$LOG"\n', 0o755)
        write(self.mac / '.gitignore', '/install/\n/tools/robot.conf\n__pycache__/\n')
        write(self.mac / f'{PKG}/node.py', 'x = 1\n')
        write(self.mac / 'src/rover_contest/setup.py', '# setup\n')
        self.git(self.mac, 'switch', '-q', '-C', 'main')
        self.commit(self.mac, 'first')
        self.git(self.mac, 'push', '-q', '-u', 'origin', 'main')
        self.git(root, 'clone', '-q', 'github.git', 'home/rover')
        write(self.mac / 'tools/robot.conf', 'ROBOT=testbot\nROBOT_REPO=rover\n')

    def git(self, cwd: Path, *args) -> str:
        return subprocess.run(['git', *args], cwd=cwd, env=self.env, check=True,
                              capture_output=True, text=True).stdout.strip()

    def commit(self, repo: Path, message: str) -> str:
        self.git(repo, 'add', '-A')
        self.git(repo, 'commit', '-q', '-m', message)
        return self.git(repo, 'rev-parse', 'HEAD')

    def push(self, path: str, text: str) -> str:
        write(self.mac / path, text)
        commit = self.commit(self.mac, f'change {path}')
        self.git(self.mac, 'push', '-q')
        return commit

    def deploy(self, *args, bridge: str = '') -> subprocess.CompletedProcess:
        self.log.write_text('')
        result = subprocess.run(['/bin/bash', 'tools/deploy.sh', *(args or ['--practice'])], cwd=self.mac,
                                env={**self.env, 'BRIDGE': bridge}, capture_output=True, text=True,
                                stdin=subprocess.DEVNULL, timeout=60)
        result.out = result.stdout + result.stderr
        result.steps = self.log.read_text().splitlines()
        return result

    def robot_head(self) -> str:
        return self.git(self.robot, 'rev-parse', 'HEAD')


@pytest.fixture
def world(tmp_path):
    return World(tmp_path)


def test_happy_path_builds_only_when_needed(world):
    first = world.deploy('--practice', 'max_linear:=0.15')
    assert first.returncode == 0, first.out
    assert first.steps == ['ssh testbot', 'colcon', 'start --practice max_linear:=0.15']

    commit = world.push(f'{PKG}/node.py', 'x = 2\n')
    edited = world.deploy('--race', bridge='false')
    assert edited.returncode == 0, edited.out
    assert edited.steps == ['ssh testbot', 'start --race']      # an edit needs no build
    assert world.robot_head() == commit and commit[:7] in edited.out

    world.push(f'{PKG}/new_node.py', 'y = 1\n')
    assert 'colcon' in world.deploy().steps                      # a new file does


def test_switches_branch_and_keeps_old_one(world):
    world.git(world.mac, 'switch', '-q', '-c', 'daniel')
    write(world.mac / f'{PKG}/node.py', 'x = 3\n')
    commit = world.commit(world.mac, 'on branch')
    assert 'Not pushed yet' in world.deploy().out
    world.git(world.mac, 'push', '-q', '-u', 'origin', 'daniel')
    old = world.robot_head()
    assert world.deploy().returncode == 0
    assert world.robot_head() == commit
    assert world.git(world.robot, 'rev-parse', '--abbrev-ref', 'HEAD') == 'daniel'
    assert world.git(world.robot, 'rev-parse', 'main') == old


@pytest.mark.parametrize('args, text', [
    (['--branch', 'main'], 'no default'), (['--race', '--practice'], 'not both')])
def test_mode_must_be_chosen(world, args, text):
    result = world.deploy(*args)
    assert result.returncode != 0 and text in result.out and result.steps == []


def test_refuses_dirty_or_unpushed_mac(world):
    write(world.mac / f'{PKG}/node.py', 'x = 9\n')
    dirty = world.deploy()
    assert dirty.returncode != 0 and 'not committed' in dirty.out and dirty.steps == []
    world.commit(world.mac, 'local only')
    unpushed = world.deploy()
    assert unpushed.returncode != 0 and 'not pushed' in unpushed.out and unpushed.steps == []


def test_refuses_local_changes_on_robot(world):
    world.push(f'{PKG}/node.py', 'x = 2\n')
    old = world.robot_head()
    write(world.robot / f'{PKG}/node.py', 'teammate = 1\n')
    result = world.deploy()
    assert result.returncode != 0 and 'node.py' in result.out
    assert result.steps == ['ssh testbot'] and world.robot_head() == old
    assert (world.robot / f'{PKG}/node.py').read_text() == 'teammate = 1\n'

    mine = world.commit(world.robot, 'teammate commit')
    result = world.deploy()
    assert result.returncode != 0 and 'teammate commit' in result.out
    assert result.steps == ['ssh testbot'] and world.robot_head() == mine


def test_untracked_file_in_the_way_is_kept(world):
    write(world.robot / f'{PKG}/extra.py', 'teammate = 1\n')
    old = world.robot_head()
    world.push(f'{PKG}/extra.py', 'mine = 1\n')
    result = world.deploy()
    assert result.returncode != 0 and world.robot_head() == old
    assert (world.robot / f'{PKG}/extra.py').read_text() == 'teammate = 1\n'
    assert result.steps == ['ssh testbot']


@pytest.mark.parametrize('bridge, text', [('true', 'CONTROL IS ON'), ('silent', 'cannot tell')])
def test_refuses_while_control_is_on_or_unknown(world, bridge, text):
    world.push(f'{PKG}/node.py', 'x = 2\n')
    old = world.robot_head()
    result = world.deploy(bridge=bridge)
    assert result.returncode != 0 and text in result.out
    assert result.steps == ['ssh testbot'] and world.robot_head() == old


@pytest.mark.parametrize('path, text', [
    ('src/rover_contest/setup.py', '# BROKEN\n'), (f'{PKG}/node.py', 'def broken(:\n')])
def test_failed_build_brings_the_old_source_back(world, path, text):
    assert world.deploy().returncode == 0
    old = world.robot_head()
    world.push(path, text)
    result = world.deploy()
    assert result.returncode != 0 and 'does not build' in result.out
    assert world.robot_head() == old
    assert not any(step.startswith('start') for step in result.steps)
    fixed = world.push(path, '# fine\n')                         # and the next deploy works again
    assert world.deploy().returncode == 0 and world.robot_head() == fixed
