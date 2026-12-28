"""Real video through a real relay over a connection that is slowed down on purpose. About 20 s.
Run from the hud folder:  python -m pytest -s tests/test_slow_network.py   (needs ffmpeg)"""
import asyncio
import json
import shutil
import socket
import time

import numpy as np
import pytest
from test_hud import Server, next_of, run

from video import Video

LEVELS = [(640, 15, 1200), (480, 12, 600), (320, 8, 250)]


async def slow_road(to_port: int, kbit: float, delay: float):
    """A TCP proxy: `kbit` towards the relay, `delay` seconds each way."""
    async def pump(reader, writer, rate):
        loop, free = asyncio.get_running_loop(), 0.0
        try:
            while data := await reader.read(2048):
                if rate:
                    free = max(free, loop.time()) + len(data) * 8 / rate
                    await asyncio.sleep(max(0, free - loop.time()))
                loop.call_later(delay, writer.write, data)
        except (ConnectionError, asyncio.CancelledError):
            pass
        finally:
            writer.close()

    async def connect(reader, writer):
        # Small buffers: a real slow link has no megabytes of hidden storage.
        there, back = await asyncio.open_connection('127.0.0.1', to_port)
        await asyncio.gather(pump(reader, back, kbit * 1000), pump(there, writer, None))
    listening = socket.socket()
    listening.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 16384)
    listening.bind(('127.0.0.1', 0))
    return await asyncio.start_server(connect, sock=listening, limit=8192)


@pytest.mark.skipif(not shutil.which('ffmpeg'), reason='no ffmpeg')
@pytest.mark.parametrize('kbit, delay, level, most_age', [(8000, 0.03, 0, 0.3), (800, 0.05, 1, 0.8), (400, 0.1, 2, 1.0)])
def test_quality_follows_the_network(kbit, delay, level, most_age):
    async def check():
        async with Server() as server:
            await server.login()
            road = await slow_road(server.port, kbit, delay)
            port = road.sockets[0].getsockname()[1]
            video = Video(f'ws://127.0.0.1:{port}/video', 't' * 40, LEVELS, 'libx264',
                          lambda picture: (640, 480, 'bgr24', picture, 0.0))
            video.watch({'raw'})
            video.start()
            noise = np.random.default_rng(1).integers(0, 255, (60, 80, 3), np.uint8).repeat(8, 0).repeat(8, 1)
            stop = asyncio.Event()

            async def camera():
                n = 0
                while not stop.is_set():
                    n += 1
                    video.on_frame('raw', np.roll(noise, 6 * n, 1).tobytes(), time.monotonic())
                    await asyncio.sleep(1 / 30)
            filming = asyncio.create_task(camera())
            async with server.viewer() as viewer:
                await viewer.send_json({'cmd': 'watch', 'streams': ['raw']})
                started, late = time.monotonic(), []
                while time.monotonic() - started < 16:
                    try:
                        packet = await asyncio.wait_for(next_of(viewer, 'picture'), 3)
                    except (asyncio.TimeoutError, AssertionError):
                        continue
                    head = json.loads(packet.split(b'\n', 1)[0])
                    if time.monotonic() - started > 9:         # after it has settled
                        late.append(head['age_s'] + delay)
            stop.set()
            await filming
            used = video.levels.now
            await asyncio.get_running_loop().run_in_executor(None, video.stop)
            road.close()
            late.sort()
            print(f'\n{kbit} kbit/s, {1000 * delay:.0f} ms: level {used} {LEVELS[used]}, {len(late) / 7:.1f} pictures/s, '
                  f'age {1000 * late[len(late) // 2]:.0f} ms, 95% below {1000 * late[int(len(late) * .95)]:.0f} ms')
            assert used == level and len(late) > 20 and late[len(late) // 2] < most_age
    run(check())
