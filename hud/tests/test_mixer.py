"""Run from the hud folder:  python -m pytest tests/test_mixer.py   (needs ffmpeg)"""
import sys
import time
import wave
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from mixer import BLOCK, RATE, Mixer, stage_of

TONES = {'engine': 300, 'songs': 1000, 'driver': 2000, 'board': 4000}


def tone(hz, seconds, level=0.3):
    t = np.arange(int(seconds * RATE)) / RATE
    return np.repeat((level * np.sin(2 * np.pi * hz * t))[:, None], 2, axis=1)


def write(path, hz, seconds):
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), 'wb') as file:
        file.setnchannels(2), file.setsampwidth(2), file.setframerate(RATE)
        file.writeframes((tone(hz, seconds) * 32767).astype(np.int16).tobytes())


@pytest.fixture
def mixer(tmp_path):
    write(tmp_path / 'board/air_horn.wav', TONES['board'], 1)
    write(tmp_path / 'songs/default/a.wav', TONES['songs'], 5)
    write(tmp_path / 'songs/blocks/b.wav', 1500, 5)
    write(tmp_path / 'driver/start/hello.wav', TONES['driver'], 1)
    write(tmp_path / 'driver/obstacle/hey.wav', TONES['driver'], 1)
    (tmp_path / 'board/.DS_Store').write_text('x')
    (tmp_path / 'board/broken.mp3').write_text('not a sound')
    at = [0]

    def engine():
        t = (np.arange(BLOCK) + at[0]) / RATE
        at[0] += BLOCK
        return np.repeat((0.3 * np.sin(2 * np.pi * TONES['engine'] * t))[:, None], 2, axis=1).astype(np.float32)
    made = Mixer(engine, tmp_path, saved=tmp_path / 'audio.json', seed=1)
    made.load()
    yield made
    made.reset()


def listen(mixer, seconds):
    out = [mixer.block() for _ in range(int(seconds * RATE / BLOCK))]
    return np.concatenate(out).astype(np.float64)[:, 0] / 32768


def level(sound, hz):
    """How loud one tone is in the last 0.3 s."""
    part = sound[-int(0.3 * RATE):]
    return 2 * abs(np.mean(part * np.exp(-2j * np.pi * hz * np.arange(len(part)) / RATE)))


def on(mixer, **levels):
    mixer.set_levels({'on': True, 'master': 1.0, 'engine': 0.7, 'songs': 0.7, 'driver': 0.7, 'board': 0.7, **levels})


def test_files_become_buttons_and_broken_ones_are_skipped(mixer):
    assert mixer.names == ['air horn']


def test_all_four_together_and_each_volume_works(mixer):
    on(mixer)
    mixer.follow('start')
    time.sleep(0.4)
    listen(mixer, 0.4)
    mixer.play(0)
    sound = listen(mixer, 0.5)
    assert all(level(sound, hz) > 0.03 for hz in TONES.values())
    for name in ('engine', 'songs'):
        mixer.set_levels({name: 0.0})
        time.sleep(0.4)
        assert level(listen(mixer, 0.8), TONES[name]) < 0.002
        mixer.set_levels({name: 0.7})


def test_the_rest_fades_a_little_while_the_driver_talks(mixer):
    on(mixer)
    before = level(listen(mixer, 1), TONES['engine'])
    mixer.follow('start')
    during = level(listen(mixer, 0.9), TONES['engine'])
    assert during / before == pytest.approx(10 ** (-4 / 20), abs=0.03)
    assert level(listen(mixer, 1.5), TONES['engine']) / before == pytest.approx(1, abs=0.03)


def test_driver_does_not_chatter(mixer):
    on(mixer)
    mixer.follow('start')
    listen(mixer, 1.5)
    mixer.follow('start', 'obstacle')
    assert level(listen(mixer, 0.5), TONES['driver']) < 0.002       # too soon after the last line
    listen(mixer, 8)
    mixer.follow('start', '')
    mixer.follow('start', 'obstacle')
    assert level(listen(mixer, 0.5), TONES['driver']) > 0.03


def test_song_changes_with_the_track_and_ends_when_the_motors_go_off(mixer):
    on(mixer, engine=0)
    mixer.follow('start')
    time.sleep(0.4)
    assert level(listen(mixer, 1.2), TONES['songs']) > 0.03
    mixer.follow('blocks')
    time.sleep(0.4)
    listen(mixer, 1.1)                                      # the old song fades for 1 s
    time.sleep(0.2)
    sound = listen(mixer, 0.5)
    assert level(sound, 1500) > 0.03 and level(sound, TONES['songs']) < 0.002
    mixer.follow('parking')                                 # no song of its own: keep the current one
    time.sleep(0.4)
    assert level(listen(mixer, 1), 1500) > 0.03
    mixer.follow('idle')
    assert np.abs(listen(mixer, 1.5)[-4800:]).max() < 1e-3 and not mixer.songs


def test_off_is_silent_and_buttons_do_not_pile_up(mixer):
    assert mixer.silent()
    mixer.play(0)
    mixer.follow('start')
    assert not mixer.board and not mixer.songs
    on(mixer)
    listen(mixer, 0.3)
    mixer.set_levels({'on': False})
    listen(mixer, 1.2)
    assert mixer.silent()


def test_never_distorts(mixer):
    on(mixer, engine=1, songs=1, driver=1, board=1)
    mixer.follow('start')
    time.sleep(0.4)
    for _ in range(4):
        mixer.play(0)
    sound = listen(mixer, 0.9)
    assert 0.5 < np.abs(sound).max() <= 0.98
    assert np.mean(np.abs(sound) > 0.975) < 0.001


def test_volumes_survive_a_reboot(mixer, tmp_path):
    on(mixer, songs=0.25)
    mixer.set_levels({'songs': 7, 'board': 'x', 'evil': 1})
    mixer.save()
    again = Mixer(None, tmp_path, saved=tmp_path / 'audio.json')
    assert again.levels == {**mixer.levels} and again.levels['songs'] == 0.25
    (tmp_path / 'audio.json').write_text('[broken')
    assert Mixer(None, tmp_path, saved=tmp_path / 'audio.json').levels['on'] is False


def test_stages():
    assert stage_of(False, 'blocks') == 'idle'
    assert stage_of(True, 'parking_drive_in') == stage_of(True, 'seek_parking') == 'parking'
    assert stage_of(True, 'start_and_brake') == 'start' and stage_of(True, '') == 'default'


@pytest.mark.skipif(not (Path(__file__).parents[3] / 'dynamic_rev/engine.py').exists(), reason='no dynamic_rev here')
def test_real_engine_is_fast_enough(tmp_path):
    sys.path.append(str(Path(__file__).parents[3] / 'dynamic_rev'))
    from audio import ToCard
    from engine import Synth
    synth, convert = Synth(seed=1), ToCard()
    synth.car.start()
    started = time.perf_counter()
    total = sum(len(convert(synth.render(4))) for _ in range(400)) / 4 / RATE
    share = (time.perf_counter() - started) / total
    print(f'engine sound uses {100 * share:.0f}% of one core here')
    assert share < 0.5
