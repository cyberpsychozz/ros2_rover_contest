"""Mixes four kinds of sound into one: engine, songs, driver (voice lines), board (soundboard). No ROS in here.

While the driver talks, everything else gets a little quieter.

Sound files are found by folder, any format ffmpeg reads:
  board/*                 one button each, named after the file
  songs/<stage>/*         picked at random when the robot gets to that stage, loops
  songs/default/*         while driving, when the stage has no songs of its own
  driver/<stage or event>/*   picked at random when it happens
Stages: idle wait_green start blocks parking gate finish done
Events: brake_hold avoiding_obstacle obstacle lane_lost
"""
import json
import os
import queue
import random
import subprocess
import threading
from pathlib import Path

import numpy as np

RATE, BLOCK = 48000, 1024       # one block is 21 ms
CHANNELS = ('engine', 'songs', 'driver', 'board')
DEFAULTS = {'on': False, 'master': 0.8, 'engine': 0.7, 'songs': 0.6, 'driver': 1.0, 'board': 0.9}
STAGES = {'wait_green': 'wait_green', 'start_and_brake': 'start', 'blocks': 'blocks', 'seek_parking': 'parking',
          'gate_approach': 'gate', 'gate_wait': 'gate', 'finish': 'finish', 'done': 'done'}
EVENTS = ('brake_hold', 'avoiding_obstacle', 'obstacle', 'lane_lost')
SPEECH_RMS = 0.18               # board and driver files are brought to the same loudness
SILENCE = np.zeros((BLOCK, 2), np.float32)


def stage_of(enabled: bool, checkpoint: str) -> str:
    if not enabled:
        return 'idle'
    return 'parking' if checkpoint.startswith('parking') else STAGES.get(checkpoint, 'default')


def files(folder: Path) -> list[Path]:
    if not folder.is_dir():
        return []
    return sorted(p for p in folder.iterdir() if p.is_file() and not p.name.startswith('.'))


def decoder(path: Path, *options) -> list:
    return ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin', *options, '-i', str(path), '-vn',
            '-f', 's16le', '-ac', '2', '-ar', str(RATE), '-']


def load_clip(path: Path, longest_s: float) -> np.ndarray | None:
    """A short sound, whole in memory so that it starts at once."""
    try:
        done = subprocess.run(decoder(path, '-t', str(longest_s)), capture_output=True, timeout=30)
    except (OSError, subprocess.TimeoutExpired):
        return None
    data = np.frombuffer(done.stdout[:len(done.stdout) // 4 * 4], np.int16).reshape(-1, 2)
    if not len(data):
        print(f'[sound] cannot read {path.name}', flush=True)
        return None
    level = data.astype(np.float32) / 32768
    loud = np.sqrt(np.mean(level ** 2)) + 1e-6
    gain = min(SPEECH_RMS / loud, 0.95 / (np.abs(level).max() + 1e-6))
    return (level * gain * 32767).astype(np.int16)


class Clip:
    def __init__(self, data: np.ndarray) -> None:
        self.data, self.at = data, 0

    def block(self) -> np.ndarray | None:
        part = self.data[self.at:self.at + BLOCK]
        if not len(part):
            return None
        self.at += BLOCK
        out = part.astype(np.float32) / 32768
        return out if len(out) == BLOCK else np.vstack([out, SILENCE[len(out):]])


class Song:
    """Decoded while it plays. A slow disk gives a gap in the song, never in the other sounds."""

    def __init__(self, path: Path, fade_s: float) -> None:
        self.path, self.step = path, BLOCK / RATE / max(fade_s, 0.02)
        self.level, self.goal = 0.0, 1.0
        self.blocks: queue.Queue = queue.Queue(maxsize=60)
        self.process = subprocess.Popen(decoder(path, '-stream_loop', '-1'), stdout=subprocess.PIPE)
        self.over = False
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        while not self.over:
            data = self.process.stdout.read(BLOCK * 4)
            if len(data) < BLOCK * 4:
                break
            while not self.over:
                try:
                    self.blocks.put(data, timeout=0.5)
                    break
                except queue.Full:
                    pass

    def block(self) -> np.ndarray | None:
        """None once it has faded out."""
        before = self.level
        self.level = min(self.goal, before + self.step) if self.goal > before else max(self.goal, before - self.step)
        if self.goal == 0 and before == 0:
            return None
        try:
            data = np.frombuffer(self.blocks.get_nowait(), np.int16).reshape(-1, 2).astype(np.float32) / 32768
        except queue.Empty:
            return SILENCE
        return data * np.linspace(before, self.level, BLOCK, dtype=np.float32)[:, None]

    def close(self) -> None:
        self.over = True
        self.process.kill()
        self.process.wait()


class Mixer:
    def __init__(self, engine, folder: Path, duck_db: float = 4.0, driver_gap_s: float = 8.0, song_fade_s: float = 1.0,
                 board_max_s: float = 15.0, saved: Path | None = None, seed=None) -> None:
        """engine() returns the next block of the engine sound."""
        self.engine, self.folder, self.saved = engine, folder, saved
        self.duck, self.driver_gap, self.song_fade = 10 ** (-duck_db / 20), int(driver_gap_s * RATE), song_fade_s
        self.board_max_s = board_max_s
        self.rng = random.Random(seed)
        self.lock = threading.Lock()
        self.levels = dict(DEFAULTS)
        if saved and saved.exists():
            try:
                self.set_levels(json.loads(saved.read_text(encoding='utf-8')))
            except (OSError, ValueError, AttributeError):
                pass
        self.names: list[str] = []
        self.clips: list[np.ndarray] = []
        self.lines: dict[str, list] = {}        # driver: stage or event -> clips
        self.board: list[Clip] = []
        self.voice: Clip | None = None
        self.songs: list[Song] = []             # the last one is current, the others fade out
        self.stage, self.event = 'idle', ''
        self.now = 0                            # samples played
        self.quiet_until = 0                    # the driver says nothing before this
        self.gains = {name: 0.0 for name in CHANNELS}
        self.limit = 1.0

    def load(self) -> None:
        for path in files(self.folder / 'board')[:60]:
            clip = load_clip(path, self.board_max_s)
            if clip is not None:
                self.clips.append(clip)
                self.names.append(path.stem.replace('_', ' '))
        for folder in sorted(p for p in (self.folder / 'driver').glob('*') if p.is_dir()):
            self.lines[folder.name] = [c for c in (load_clip(p, 20) for p in files(folder)) if c is not None]
        print(f'[sound] {len(self.names)} buttons, driver lines for: {", ".join(self.lines) or "nothing"}', flush=True)

    # ---- orders ----
    def set_levels(self, data: dict) -> None:
        with self.lock:
            for name, value in data.items():
                if name == 'on' and isinstance(value, bool):
                    self.levels['on'] = value
                elif name in self.levels and name != 'on' and isinstance(value, (int, float)) and 0 <= value <= 1:
                    self.levels[name] = float(value)

    def save(self) -> None:
        if self.saved:
            part = self.saved.with_suffix('.part')
            part.write_text(json.dumps(self.levels), encoding='utf-8')
            os.replace(part, self.saved)

    def play(self, number: int) -> None:
        with self.lock:
            if self.levels['on'] and 0 <= number < len(self.clips):
                self.board = self.board[-3:] + [Clip(self.clips[number])]

    def follow(self, stage: str, reason: str = '') -> None:
        """Call it all the time with what the robot is doing; it reacts to changes."""
        with self.lock:
            if not self.levels['on']:
                return
            if stage != self.stage or not self.songs:
                changed, self.stage = stage != self.stage, stage
                self._song_for(stage, changed)
                if changed:
                    self._say(stage)
            event = reason if reason in EVENTS else ''
            if event and event != self.event:
                self._say(event)
            self.event = event

    def _song_for(self, stage: str, changed: bool) -> None:
        choice = files(self.folder / 'songs' / stage)
        playing = bool(self.songs) and self.songs[-1].goal > 0
        if not choice and stage != 'idle' and not playing:
            choice = files(self.folder / 'songs' / 'default')
        if choice and (changed or not playing):
            self._fade_songs()
            self.songs.append(Song(self.rng.choice(choice), self.song_fade))
        elif stage == 'idle' and not choice:
            self._fade_songs()

    def _fade_songs(self) -> None:
        for song in self.songs:
            song.goal = 0.0

    def _say(self, what: str) -> None:
        if self.lines.get(what) and self.voice is None and self.now >= self.quiet_until:
            self.voice = Clip(self.rng.choice(self.lines[what]))

    # ---- sound ----
    def silent(self) -> bool:
        """Switched off and faded out: nothing has to be calculated."""
        return not self.levels['on'] and max(self.gains.values()) < 1e-3

    def reset(self) -> None:
        with self.lock:
            for song in self.songs:
                song.close()
            self.songs, self.board, self.voice, self.stage, self.event = [], [], None, 'idle', ''
            self.gains = {name: 0.0 for name in CHANNELS}

    def block(self) -> np.ndarray:
        """The next 21 ms as 16-bit stereo."""
        engine = self.engine() if self.levels['engine'] > 0 else SILENCE
        with self.lock:
            voice = self.voice.block() if self.voice else None
            if self.voice and voice is None:
                self.voice, self.quiet_until = None, self.now + self.driver_gap
            parts = {'engine': engine, 'songs': SILENCE, 'driver': SILENCE if voice is None else voice, 'board': SILENCE}
            for name, sources in (('songs', self.songs), ('board', self.board)):
                for source in list(sources):
                    data = source.block()
                    if data is None:
                        sources.remove(source)
                        if name == 'songs':
                            source.close()
                    else:
                        parts[name] = parts[name] + data
            talking = voice is not None
            out = np.zeros((BLOCK, 2), np.float32)
            for name in CHANNELS:
                # Squared, because that is how loudness feels. Changes are spread over about 0.15 s.
                goal = (self.levels['master'] * self.levels[name]) ** 2 if self.levels['on'] else 0.0
                if talking and name != 'driver':
                    goal *= self.duck
                before = self.gains[name]
                after = self.gains[name] = before + (goal - before) * 0.15
                out += parts[name] * np.linspace(before, after, BLOCK, dtype=np.float32)[:, None]
            self.now += BLOCK
        # Turn everything down together when the sum is too loud, instead of distorting.
        peak = float(np.abs(out).max())
        before = self.limit
        self.limit = min(0.97 / peak if peak > 0.97 else 1.0, before + 0.01)
        out *= np.linspace(min(before, self.limit), self.limit, BLOCK, dtype=np.float32)[:, None]
        return (np.clip(out, -1, 1) * 32767).astype(np.int16)

    def status(self) -> dict:
        with self.lock:
            song = self.songs[-1].path.stem if self.songs and self.songs[-1].goal > 0 else None
            return {**self.levels, 'song': song, 'talking': self.voice is not None}
