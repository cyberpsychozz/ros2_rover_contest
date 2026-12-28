"""What the phone can ask the robot to do, and in which order. No ROS in here, see remote.py.

  preparing   start_robot.sh is running, motors off
  idle        everything is awake, motors off. The robot can be carried around. Always the state after power-on
  zeroed      like idle, but position and heading now count from here
  starting    motors are being switched on
  running     the race code drives. Losing the phone or the internet changes nothing
  manual      the sliders drive, the race code is not running
  problem     something did not start, see the note
"""
import hashlib
import hmac
import math
import os
import queue
import secrets
import threading
import time
from pathlib import Path

GUIDED = 15
RESTING = ('idle', 'zeroed')
JOBS = ('zero', 'start', 'manual_on', 'manual_off', 'prepare')
HINTS = {
    'lidar': 'no lidar data',
    'camera': 'no camera picture',
    'pixhawk': 'no signal from the Pixhawk',
    'odom': 'no position from the Pixhawk yet',
    'driver': 'the race code is not running',
}


def code_proof(token: str, code: str) -> str:
    """Lets the relay check a code without the robot ever sending the code itself."""
    return hmac.new(token.encode(), b'owner-code:' + code.encode(errors='backslashreplace'), hashlib.sha256).hexdigest()


class OwnerCode:
    """The one-time code that makes a phone the owner. Always one valid code, replaced once used or too old."""

    def __init__(self, token: str, path: Path, valid_s: float, clock=time.monotonic) -> None:
        self.token, self.path, self.valid_s, self.clock = token, path, valid_s, clock
        self.renew()

    def renew(self) -> None:
        self.code = f'{secrets.randbelow(10 ** 8):08d}'
        self.until = self.clock() + self.valid_s
        fd = os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w', encoding='utf-8') as file:
            file.write(self.code + '\n')
        print(f'[remote] owner code: {self.code} (enter it at /owner, works once)', flush=True)

    def expired(self) -> bool:
        return self.clock() >= self.until

    def message(self) -> dict:
        return {'type': 'owner_code', 'proof': code_proof(self.token, self.code),
                'valid_s': round(max(0.0, self.until - self.clock()), 1)}


def explain(problems: list) -> str:
    """The bridge's own words, made readable on a phone."""
    if any('Disarmed' in p for p in problems):
        return 'the switch or the Safety button on the robot is off'
    return '; '.join(p for p in problems if 'mode=' not in p) or 'the Pixhawk did not accept the start'


class TurnMemory:
    """Cancels the turn that the Pixhawk still "remembers" after the slider is back in the middle.

    Its turn controller adds up what is missing (wanted minus real turn) until the wheels break loose, and keeps that
    while the robot stands. The next turn the other way first had to use it up (4.4 s instead of 1.7 s on 28.12), and
    driving off straight became a curve. Here we add up the same thing and ask for a little turn against it: too little
    to move the standing robot, but it empties the memory. Only for the sliders, the race code never comes here.
    """
    LIMIT = 2.3         # rad. Even if the Pixhawk remembers nothing, this much cannot turn the standing robot
    ROLLING_S = 1.0     # rolling wheels need no such push: what we counted fades this fast

    def __init__(self, strength: float, max_turn: float) -> None:
        self.strength, self.max_turn = strength, max_turn       # strength 0 = off
        self.stored, self.at = 0.0, None

    def step(self, wanted: float, real: float | None, rolling: bool, now: float) -> float:
        dt = 0.0 if self.at is None else min(max(now - self.at, 0.0), 0.2)
        self.at = now
        if real is None:        # without the real turn we would only guess
            self.stored = 0.0
            return wanted
        out = wanted
        if wanted * self.stored <= 0:       # never against a turn to the same side
            out = max(-self.max_turn, min(self.max_turn, wanted - self.strength * self.stored))
        self.stored += (out - real) * dt
        if rolling:
            self.stored *= max(0.0, 1 - dt / self.ROLLING_S)
        self.stored = max(-self.LIMIT, min(self.LIMIT, self.stored))
        return out


class Control(threading.Thread):
    """Long jobs run in this thread one after the other. Stop and the sliders never wait for them.

    robot: the object that really does things (RosRobot in remote.py, a fake one in the tests).
    """

    def __init__(self, robot, settings: dict, clock=time.monotonic, sleep=time.sleep) -> None:
        super().__init__(daemon=True)
        self.robot, self.set, self.clock, self.sleep = robot, settings, clock, sleep
        self.lock = threading.RLock()
        self.jobs: queue.Queue = queue.Queue()
        self.state, self.note, self.since = 'preparing', '', clock()
        self.mode = 'race'
        self.busy = True            # until boot() is done
        self.cancel = False         # Stop was pressed after the last accepted job
        self.sticks = (0.0, 0.0)
        self.sticks_at = -math.inf
        self.memory = TurnMemory(0.0, 0.0)      # a new one for every manual drive

    # ---- called from other threads, all return at once ----
    def command(self, data: dict) -> None:
        name = data.get('cmd')
        if name == 'stop':
            self.stop()
        elif name == 'drive':
            self.drive(data.get('speed'), data.get('turn'))
        elif name in JOBS:
            with self.lock:
                if name == 'manual_on' and self.state == 'manual':
                    return      # another page of the owner took over the sliders
                if self.busy:
                    self.note = 'still busy, try again in a moment'
                    return
                # Set here and not in the job, so a Stop pressed right after Start is never lost.
                self.busy, self.cancel = True, False
            self.jobs.put((name, data))

    def stop(self) -> None:
        with self.lock:
            self.cancel = True
            self.sticks = (0.0, 0.0)
            self.robot.send_enable(False)
            if self.state == 'running':
                self._go('idle', 'stopped')
            elif self.state == 'manual':
                self._leave_manual('stopped')

    def drive(self, speed, turn) -> None:
        for value in (speed, turn):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                return
        with self.lock:
            if self.state == 'manual':
                self.sticks = tuple(max(-1.0, min(1.0, float(v))) for v in (speed, turn))
                self.sticks_at = self.clock()

    def output(self):
        """(v, w) for /cmd_vel, or None when the sliders are not in charge."""
        with self.lock:
            if self.state != 'manual':
                return None
            silent = self.clock() - max(self.sticks_at, self.since)
            if silent > self.set['hud_manual_idle_s']:
                self._leave_manual('the phone was gone for a while')
                return 0.0, 0.0
            if self.clock() - self.sticks_at > self.set['hud_drive_timeout_s']:
                return 0.0, 0.0     # the phone is gone: stand still
            speed, turn = self.sticks
        v = w = 0.0
        if abs(speed) > 0.04:
            low, high = self.set['hud_manual_min_speed'], self.set['hud_manual_max_speed']
            v = math.copysign(low + (high - low) * abs(speed), speed)
        if abs(turn) > 0.04:
            # Linear: slider at n% = n% of the turn speed. To the right = clockwise = negative in ROS.
            w = -turn * self.set['hud_manual_max_turn']
        return v, self.memory.step(w, self.robot.turn_rate(), v != 0, self.clock())

    def tick(self) -> None:
        """Keep up with what the bridge says: the start can also come from the terminal, and it can stop by itself."""
        with self.lock:
            enabled = self.robot.enabled()
            if self.busy or enabled is None or self.clock() - self.since < 1.0:
                return
            if self.state == 'running' and not enabled:
                self._go('idle', 'the motors went off: ' + explain(self.robot.problems()))
            elif self.state == 'manual' and not enabled:
                self._leave_manual('the motors went off: ' + explain(self.robot.problems()))
            elif self.state in (*RESTING, 'problem') and enabled:
                self._go('running', 'started from the terminal')

    def snapshot(self) -> dict:
        with self.lock:
            return {'state': self.state, 'mode': self.mode, 'note': self.note, 'busy': self.busy,
                    'missing': [HINTS[name] for name in self.robot.missing()]}

    # ---- inside ----
    def _go(self, state: str, note: str = '') -> None:
        self.state, self.note, self.since = state, note, self.clock()
        print(f'[remote] {state}{": " + note if note else ""}', flush=True)

    def _leave_manual(self, note: str) -> None:
        self.robot.send_enable(False)
        self._go('preparing', note)
        self.busy = True
        self.jobs.put(('manual_off', {}))

    def _wait(self, condition, timeout: float) -> bool:
        end = self.clock() + timeout
        while not condition():
            if self.cancel or self.clock() > end:
                return False
            self.sleep(0.05)
        return True

    def run(self) -> None:
        self.boot()
        while True:
            self.work(*self.jobs.get())

    def work(self, name: str, data: dict) -> None:
        try:
            getattr(self, '_' + name)(data)
        except Exception as error:      # a bug here must not end the thread: Stop and the page stay alive
            with self.lock:
                self.robot.send_enable(False)
                self._go('problem', f'{type(error).__name__}: {error}')
        finally:
            with self.lock:
                self.busy = not self.jobs.empty()

    def boot(self) -> None:
        """After power-on, or after this program alone was restarted. Never switches the motors on."""
        self._wait(lambda: self.robot.enabled() is not None, 4.0)
        with self.lock:
            if self.robot.enabled():        # restarted during a run: do not touch it
                self._go('running', 'reconnected to a run')
                self.busy = False
                return
        mode = self.robot.running_mode() if not self.robot.missing() else None
        if mode:
            with self.lock:
                self.mode = mode
                self._go('idle')
                self.busy = False
        else:
            self.work('prepare', {})

    def _prepare(self, data: dict) -> None:
        mode = data.get('mode', self.mode)
        if mode not in ('race', 'practice') or self.state in ('running', 'manual'):
            self.note = 'stop first'
            return
        tries = int(self.set['hud_prepare_tries'])
        for attempt in range(1, tries + 1):
            with self.lock:
                self.mode = mode
                self._go('preparing', f'starting everything, motors stay off (try {attempt} of {tries})')
            ok, text = self.robot.start_script(mode, restart_base=attempt > 1)
            if ok:
                with self.lock:
                    self._go('idle')
                return
        self._go('problem', text)

    def _zero(self, _data: dict) -> None:
        if self.state not in RESTING:
            self.note = 'not now'
            return
        missing = self.robot.missing()
        if missing:
            self.note = 'cannot zero: ' + ', '.join(HINTS[name] for name in missing)
            return
        self.note = 'zeroing, keep it still'
        steady = self._wait(self.robot.steady, self.set['hud_zero_wait_s'])
        # Zero anyway: the heading sometimes drifts at rest, and that must not block a start.
        self.robot.zero()
        with self.lock:
            self._go('zeroed', 'zeroed' if steady else 'zeroed, but position or heading is still drifting')

    def _start(self, _data: dict) -> None:
        if self.state not in RESTING:
            self.note = 'not ready to start'
            return
        missing = self.robot.missing()
        if missing:
            self.note = 'cannot start: ' + ', '.join(HINTS[name] for name in missing)
            return
        self._motors_on('running')

    def _motors_on(self, state: str) -> bool:
        with self.lock:
            self._go('starting')
        self.robot.request_guided()
        self._wait(lambda: self.robot.pixhawk_mode() == GUIDED, 4.0)
        with self.lock:
            # Both requests go out under the same lock through the same client, so a Stop always arrives last.
            reply = None if self.cancel else self.robot.send_enable(True)
        ok, text = reply(4.0) if reply else (False, 'stopped')
        with self.lock:
            if ok and not self.cancel:
                self._go(state)
                return True
            self.robot.send_enable(False)
            self._go('idle', 'stopped' if self.cancel else 'not started: ' + explain(text.split('; ')))
            return False

    def _manual_on(self, _data: dict) -> None:
        if self.state not in RESTING:
            self.note = 'stop first'
            return
        with self.lock:
            self._go('starting', 'switching the race code off')
        self.robot.stop_driver()
        alone = self._wait(lambda: self.robot.other_drivers() == 0, 8.0)
        self.sticks, self.sticks_at = (0.0, 0.0), -math.inf
        self.memory = TurnMemory(self.set['hud_manual_unturn'], self.set['hud_manual_max_turn'])
        if not alone or not self._motors_on('manual'):
            why = self.note if alone else 'the race code did not stop'
            self._prepare({})
            if self.state == 'idle':
                self.note = 'manual driving did not start: ' + why

    def _manual_off(self, _data: dict) -> None:
        with self.lock:
            self.robot.send_enable(False)
            if self.state in ('manual', 'preparing'):
                self._go('preparing', 'back to the race code')
        self._prepare({})
