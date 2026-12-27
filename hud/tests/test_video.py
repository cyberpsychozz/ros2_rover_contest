"""Run from the hud folder:  python -m pytest tests/test_video.py   (needs ffmpeg)"""
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from video import CALM_S, Encoder, Levels, find_encoder


@pytest.mark.skipif(not shutil.which('ffmpeg'), reason='no ffmpeg')
@pytest.mark.parametrize('pix_fmt, bytes_per_pixel', [('yuyv422', 2), ('bgr24', 3)])
def test_every_picture_comes_out_at_once(pix_fmt, bytes_per_pixel):
    packets, taken = [], []
    encoder = Encoder('raw', (640, 480), pix_fmt, (480, 15, 600), 'libx264',
                      lambda kind, header, data, t: packets.append((header, data, t, time.monotonic())))
    rng = np.random.default_rng(1)
    try:
        # While ffmpeg starts, only the newest picture is kept, so some are skipped on purpose.
        encoder.put(bytes(640 * 480 * bytes_per_pixel), 0.0)
        started = time.monotonic()
        while not packets and time.monotonic() - started < 10:
            time.sleep(0.02)
        for _ in range(35):
            taken.append(time.monotonic())
            encoder.put(rng.integers(0, 255, 640 * 480 * bytes_per_pixel, np.uint8).tobytes(), taken[-1])
            time.sleep(1 / 15)
        time.sleep(0.3)
    finally:
        encoder.close()
    assert [p[2] for p in packets] == [0.0] + taken      # none lost, none held back
    assert [i for i, p in enumerate(packets) if p[0]['key']] == [0, 15, 30]
    first = packets[0][0]
    assert first['codec'].startswith('avc1.') and (first['w'], first['h']) == (480, 360) and first['avcc']
    assert 'avcc' not in packets[1][0]
    delays = sorted(done - t for _h, _d, t, done in packets[5:])
    assert delays[len(delays) // 2] < 0.05


def test_no_usable_encoder_is_reported():
    assert find_encoder('no_such_encoder') is None


def test_levels_go_down_fast_and_up_slowly():
    now = [100.0]
    levels = Levels(3, lambda: now[0])
    assert not levels.fine() and levels.trouble() and levels.now == 1
    now[0] += 0.5
    assert not levels.trouble()                 # give the new level a moment
    now[0] += 2
    assert levels.trouble() and levels.now == 2
    now[0] += 5
    assert not levels.trouble() and levels.now == 2     # nothing lower
    now[0] += CALM_S - 1
    assert not levels.fine()
    now[0] += 2
    assert levels.fine() and levels.now == 1
    now[0] += 3
    assert levels.trouble() and levels.now == 2 and levels.calm == 2 * CALM_S   # that was too early
