"""Turns camera pictures into H.264 and sends them to the relay, on a connection of its own.

Only streams that somebody watches are encoded. When the network cannot keep up, pictures are skipped
up to the next keyframe and the quality goes down one level; when it is good for a while, up again.
ffmpeg does the encoding in its own process, so a crash there cannot hurt this program.
"""
import base64
import json
import os
import select
import subprocess
import threading
import time
from collections import deque

from wsclient import BINARY, WsClient, WsError

CANDIDATES = {
    'h264_rkmpp': [],                       # the Orange Pi's video chip, if ffmpeg was built with it
    'libx264': ['-preset', 'ultrafast', '-tune', 'zerolatency', '-threads', '2', '-bf', '0'],
}
BEHIND_S = 0.6          # the relay confirms this late = the network cannot keep up
CALM_S = 15.0           # no trouble for this long: try a better level


def find_encoder(wanted: str = 'auto') -> str | None:
    """The first encoder that really works here, or None: then the page gets JPEG pictures."""
    for name in CANDIDATES if wanted == 'auto' else [wanted]:
        try:
            done = subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'lavfi', '-i',
                                   'testsrc2=size=640x480:rate=30', '-frames:v', '10', '-pix_fmt', 'yuv420p',
                                   '-c:v', name, *CANDIDATES.get(name, []), '-f', 'null', '-'],
                                  capture_output=True, timeout=8)
        except (OSError, subprocess.TimeoutExpired):
            continue
        if done.returncode == 0:
            return name
    return None


class Encoder:
    """One ffmpeg for one stream at one quality level. on_packet(kind, header, data, taken)."""

    def __init__(self, kind: str, size: tuple, pix_fmt: str, level: tuple, codec: str, on_packet) -> None:
        self.kind, self.size, self.pix_fmt, self.on_packet = kind, size, pix_fmt, on_packet
        width, fps, kbit = level
        self.out = (width, round(size[1] * width / size[0] / 2) * 2)
        self.period, self.next_due = 1 / fps, 0.0
        self.slot, self.wake, self.closed = None, threading.Condition(), False
        self.times: deque = deque(maxlen=120)       # when the pictures inside ffmpeg were taken
        self.process = subprocess.Popen(
            ['nice', '-n', '10', 'ffmpeg', '-hide_banner', '-loglevel', 'error', '-probesize', '32', '-analyzeduration', '0',
             # No "-fflags nobuffer" here: it throws the first picture away and shifts all the ages.
             '-f', 'rawvideo', '-pix_fmt', pix_fmt, '-video_size', f'{size[0]}x{size[1]}',
             '-framerate', str(fps), '-i', '-', '-vf', f'scale={self.out[0]}:{self.out[1]}:flags=fast_bilinear',
             '-pix_fmt', 'yuv420p', '-c:v', codec, *CANDIDATES.get(codec, []), '-g', str(fps),
             '-b:v', f'{kbit}k', '-maxrate', f'{kbit}k', '-bufsize', f'{kbit // 2}k',
             '-flvflags', 'no_duration_filesize', '-flush_packets', '1', '-f', 'flv', '-'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        for work in (self._feed, self._read):
            threading.Thread(target=work, daemon=True).start()

    def due(self, now: float) -> bool:
        """Drops pictures down to the wanted rate, evenly."""
        if now < self.next_due - 0.005:
            return False
        self.next_due = max(self.next_due + self.period, now)
        return True

    def put(self, data, taken: float) -> None:
        with self.wake:
            self.slot = (data, taken)       # newest only
            self.wake.notify()

    def _feed(self) -> None:
        try:
            while True:
                with self.wake:
                    self.wake.wait_for(lambda: self.slot or self.closed)
                    if self.closed:
                        return
                    (data, taken), self.slot = self.slot, None
                self.times.append(taken)
                self.process.stdin.write(data)
                self.process.stdin.flush()
        except (OSError, ValueError):
            self.closed = True

    def _read(self) -> None:
        """FLV is used only because every packet in it starts with its size."""
        pipe, config = self.process.stdout, None
        try:
            if len(pipe.read(13)) < 13:
                return
            while True:
                head = pipe.read(11)
                if len(head) < 11:
                    return
                size = int.from_bytes(head[1:4], 'big')
                body = pipe.read(size + 4)[:size]
                if head[0] != 9 or len(body) < 5 or body[0] & 15 != 7:
                    continue
                if body[1] == 0:            # decoder settings (avcC), sent once at the start
                    avcc = body[5:]
                    config = {'codec': 'avc1.' + avcc[1:4].hex(), 'avcc': base64.b64encode(avcc).decode(),
                              'w': self.out[0], 'h': self.out[1]}
                elif body[1] == 1 and config:
                    key = body[0] >> 4 == 1
                    taken = self.times.popleft() if self.times else time.monotonic()
                    # Every keyframe carries the settings, so a page can join at any keyframe.
                    self.on_packet(self.kind, {'key': key, **(config if key else {})}, body[5:], taken)
        except (OSError, ValueError):
            pass
        finally:
            self.closed = True

    def close(self) -> None:
        with self.wake:
            self.closed = True
            self.wake.notify()
        self.process.kill()
        self.process.wait()


class Levels:
    """Which quality level to use. 0 is the best one."""

    def __init__(self, count: int, clock=time.monotonic) -> None:
        self.count, self.clock = count, clock
        self.now, self.changed, self.trouble_at, self.calm = 0, -1e9, clock(), CALM_S

    def trouble(self) -> bool:
        """The network is behind. True if the level changed."""
        now = self.clock()
        raised_too_early = now - self.changed < 10 and self.trouble_at < self.changed
        self.trouble_at = now
        if now - self.changed < 2 or self.now == self.count - 1:
            return False
        if raised_too_early:
            self.calm = min(self.calm * 2, 120.0)
        self.now, self.changed = self.now + 1, now
        return True

    def fine(self) -> bool:
        now = self.clock()
        if self.now == 0 or now - max(self.trouble_at, self.changed) < self.calm:
            return False
        self.now, self.changed = self.now - 1, now
        return True


class Video(threading.Thread):
    def __init__(self, url: str, token: str, levels: list, codec: str, unpack) -> None:
        """unpack(picture) -> (width, height, ffmpeg pixel format, bytes, age on arrival in s)"""
        super().__init__(daemon=True)
        self.url, self.token, self.codec, self.unpack = url, token, codec, unpack
        self.steps, self.levels = [tuple(level) for level in levels], Levels(len(levels))
        self.lock = threading.Lock()
        self.wanted: frozenset = frozenset()
        self.encoders: dict[str, Encoder] = {}
        self.queue: deque = deque()
        self.need_key: set = set()
        self.wake_read, self.wake_write = os.pipe()
        os.set_blocking(self.wake_write, False)
        os.set_blocking(self.wake_read, False)
        self.stopping = threading.Event()

    # ---- pictures in ----
    def watch(self, kinds) -> None:
        with self.lock:
            self.wanted = frozenset(kinds)
            gone = [self.encoders.pop(kind) for kind in list(self.encoders) if kind not in self.wanted]
        for encoder in gone:
            encoder.close()

    def on_frame(self, kind: str, picture, taken: float) -> None:
        with self.lock:
            encoder = self.encoders.get(kind)
            if kind not in self.wanted or (encoder and not encoder.closed and not encoder.due(taken)):
                return
        width, height, pix_fmt, data, age = self.unpack(picture)
        with self.lock:
            if kind not in self.wanted:
                return
            encoder = self.encoders.get(kind)
            if encoder is None or encoder.closed or (encoder.size, encoder.pix_fmt) != ((width, height), pix_fmt):
                if encoder:
                    encoder.close()
                encoder = self.encoders[kind] = Encoder(kind, (width, height), pix_fmt, self.steps[self.levels.now],
                                                        self.codec, self._on_packet)
        encoder.put(data, taken - age)

    def _on_packet(self, kind: str, header: dict, data: bytes, taken: float) -> None:
        self.queue.append((kind, header, data, taken))
        try:
            os.write(self.wake_write, b'x')
        except BlockingIOError:
            pass

    def _restart_encoders(self) -> None:
        with self.lock:
            old, self.encoders = list(self.encoders.values()), {}
        for encoder in old:
            encoder.close()

    # ---- packets out ----
    def run(self) -> None:
        while not self.stopping.is_set():
            ws = None
            try:
                ws = WsClient(self.url, self.token)
                self._stream(ws)
            except (OSError, WsError, ValueError) as error:
                print(f'[video] no connection: {error}', flush=True)
            finally:
                if ws:
                    ws.close()
            self.stopping.wait(1.0)

    def _stream(self, ws: WsClient) -> None:
        self.queue.clear()
        self.need_key = {'raw', 'debug'}
        number, unconfirmed = 0, deque()        # (number, time sent)
        while not self.stopping.is_set():
            readable, _, _ = select.select([ws.sock, self.wake_read], [], [], 0.5)
            if self.wake_read in readable:
                os.read(self.wake_read, 4096)
            while (text := ws.poll_text(0)) is not None:
                ack = json.loads(text).get('ack', 0)
                while unconfirmed and unconfirmed[0][0] <= ack:
                    unconfirmed.popleft()
            now = time.monotonic()
            behind = bool(unconfirmed) and now - unconfirmed[0][1] > BEHIND_S
            if unconfirmed and now - unconfirmed[0][1] > 5:
                raise WsError('the relay stopped answering')
            if self.levels.trouble() if behind else self.levels.fine():
                print(f'[video] level {self.levels.now}: {self.steps[self.levels.now]}', flush=True)
                self._restart_encoders()
            while self.queue:
                kind, header, data, taken = self.queue.popleft()
                if behind:
                    self.need_key.add(kind)
                if header['key'] and not behind:
                    self.need_key.discard(kind)
                if kind in self.need_key:
                    continue
                number += 1
                now = time.monotonic()
                head = json.dumps({'kind': kind, 'n': number, 'mono': now, 'age_s': round(now - taken, 3), **header})
                ws.send(BINARY, head.encode() + b'\n' + data)
                unconfirmed.append((number, now))

    def status(self) -> dict:
        width, fps, kbit = self.steps[self.levels.now]
        return {'codec': self.codec, 'level': self.levels.now, 'width': width, 'fps': fps, 'kbit': kbit}

    def stop(self) -> None:
        self.stopping.set()
        self.join(timeout=4)
        self.watch(())
