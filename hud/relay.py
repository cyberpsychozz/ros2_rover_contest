#!/usr/bin/env python3
"""The relay: connects ONE robot with many browsers.

Robot to browsers: telemetry, video. Browsers to robot, checked here first:
  everybody   which streams they watch, and the soundboard (with cooldowns)
  the owner   zero, start, stop, sliders, sound levels. The owner entered the robot's one-time code
The robot opens three connections: /robot (telemetry), /video, /commands. Nothing ever connects to the robot.
"""
import argparse
import asyncio
import hashlib
import hmac
import json
import math
import sys
import time
from collections import deque
from pathlib import Path

from aiohttp import WSMsgType, web

from control import code_proof

HERE = Path(__file__).resolve().parent
STATIC = HERE / 'static'
COOKIE, OWNER_COOKIE = 'hud_session', 'hud_owner'
SESSION_S, OWNER_S = 24 * 3600, 30 * 24 * 3600
MAX_STATE = 64 * 1024        # bytes, one state message
MAX_FRAME = 256 * 1024       # bytes, one picture
MAX_VIEWERS = 60             # 50 people, and a few who have it open twice. The owner always gets in
STREAMS = {'raw', 'debug', 'raw_jpeg', 'debug_jpeg'}
MAX_VIDEO_QUEUE = 20         # packets waiting for one viewer; then skip to the next keyframe
SOUND_WAIT_S = 3.0           # soundboard: one person, between two sounds
SOUND_GAP_S = 0.7            # soundboard: everybody together
LATE_S = 0.4                 # slider data older than this is thrown away
MAX_PER_S = 40               # messages from one browser
OWNER_COMMANDS = {'zero', 'start', 'stop', 'manual_on', 'manual_off', 'prepare', 'drive', 'audio', 'engine'}
LEVELS = {'master', 'engine', 'songs', 'driver', 'board'}
ROBOT_SILENT_S = 5.0         # drop the robot connection after this much silence
ROBOT_BUSY_S = 2.0           # a second sender is refused while the first was heard this recently
HISTORY = 1500               # about 5 minutes at 5 messages per second
SLIDE_FILES = {'.css', '.js', '.jpg', '.png', '.mp4', '.woff2'}
FILES = {'/': 'index.html', '/app.js': 'app.js', '/style.css': 'style.css', '/live.js': 'live.js',
         '/drive': 'drive.html', '/login.js': 'login.js',
         '/util': 'util.html', '/util.js': 'util.js', '/util.css': 'util.css',
         '/presentation': 'presentation/index.html',
         **{f'/{p.relative_to(STATIC).as_posix()}': p.relative_to(STATIC).as_posix()                # slides and their files
            for p in (STATIC / 'presentation').rglob('*.*') if p.suffix in SLIDE_FILES},
         **{f'/keys/{p.name}': f'keys/{p.name}' for p in (STATIC / 'keys').glob('*.webp')}}     # soundboard pictures
OPEN = {'/login', '/login.js', '/owner', '/robot', '/video', '/commands'}   # these check for themselves


def load_config(path: Path) -> dict:
    """Read the secrets. Refuse to start if they are missing, short or the example values."""
    try:
        config = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError) as error:
        raise SystemExit(f'cannot read {path}: {error}. Create it with make_config.py.')
    for key, shortest in (('viewer_passcode', 8), ('robot_token', 32)):
        value = config.get(key)
        if not isinstance(value, str) or len(value) < shortest or 'CHANGE_ME' in value:
            raise SystemExit(f'{path}: "{key}" is missing, too short (min {shortest}) or still the example value')
    if config['viewer_passcode'] == config['robot_token']:
        raise SystemExit(f'{path}: viewer_passcode and robot_token must differ')
    origin = config.setdefault('public_origin', '')
    if origin and (not origin.startswith('https://') or origin.endswith('/')):
        raise SystemExit(f'{path}: public_origin must look like https://ros.gehrman.me')
    return config


def same(a: str, b: str) -> bool:
    """Compare secrets in constant time, so timing does not reveal how much was right."""
    return hmac.compare_digest(a.encode(errors='backslashreplace'), b.encode(errors='backslashreplace'))


def reject_constant(name: str):
    raise ValueError(f'{name} is not valid JSON')


def parse_object(text: str) -> dict:
    data = json.loads(text, parse_constant=reject_constant)
    if not isinstance(data, dict):
        raise ValueError('expected a JSON object')
    return data


def number(value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('expected a number')
    return float(value)


class LoginLimit:
    """At most 5 wrong passcodes per address and 50 in total per minute."""

    def __init__(self) -> None:
        self.failures: deque[tuple[float, str]] = deque()

    def blocked(self, address: str) -> bool:
        while self.failures and time.monotonic() - self.failures[0][0] > 60:
            self.failures.popleft()
        return len(self.failures) >= 50 or sum(a == address for _, a in self.failures) >= 5

    def failed(self, address: str) -> None:
        self.failures.append((time.monotonic(), address))


class Delay:
    """How much later than usual a message arrived. Two clocks are never compared directly:
    the fastest message of a connection counts as "no delay"."""

    def __init__(self) -> None:
        self.fastest = None

    def __call__(self, their_clock: float) -> float:
        offset = time.monotonic() - their_clock
        self.fastest = offset if self.fastest is None else min(offset, self.fastest)
        return offset - self.fastest


class Viewer:
    """Holds only the newest message of each kind, so a slow phone skips instead of lagging."""

    def __init__(self, owner: bool = False) -> None:
        self.owner = owner
        self.pending: dict[str, str | bytes] = {}
        self.wake = asyncio.Event()
        # A page that asks for nothing gets JPEG pictures, like before there was video.
        self.streams = {'raw_jpeg', 'debug_jpeg'}
        self.video: deque[bytes] = deque()
        self.need_key = {'raw', 'debug'}
        self.delay = Delay()
        self.sound_at = -math.inf
        self.second, self.count = 0, 0

    def put(self, kind: str, message: str | bytes) -> None:
        self.pending[kind] = message
        self.wake.set()

    def put_video(self, kind: str, key: bool, message: bytes) -> None:
        """Video packets build on each other: after a gap, wait for the next keyframe."""
        if len(self.video) >= MAX_VIDEO_QUEUE:
            self.video.clear()
            self.need_key = {'raw', 'debug'}
        if key:
            self.need_key.discard(kind)
        if kind not in self.need_key:
            self.video.append(message)
            self.wake.set()

    def watch(self, streams: set) -> None:
        self.need_key |= streams - self.streams
        self.streams = streams

    def too_many(self) -> bool:
        second = int(time.monotonic())
        self.count = self.count + 1 if second == self.second else 1
        self.second = second
        return self.count > MAX_PER_S


class ToRobot:
    """Commands on their way to the robot. Slider positions are never queued, only the newest counts."""

    def __init__(self) -> None:
        self.commands: deque[dict] = deque(maxlen=50)
        self.drive = None
        self.wake = asyncio.Event()

    def put(self, data: dict) -> None:
        if data['cmd'] == 'drive':
            self.drive = data
        else:
            self.commands.append(data)
        self.wake.set()

    async def send(self, ws: web.WebSocketResponse) -> None:
        try:
            while True:
                await self.wake.wait()
                self.wake.clear()
                while self.commands or self.drive:
                    if self.commands:
                        data = self.commands.popleft()
                    else:
                        data, self.drive = self.drive, None
                    await asyncio.wait_for(ws.send_str(json.dumps({**data, 'clock': time.monotonic()})), 5)
        except (ConnectionError, asyncio.TimeoutError):
            await ws.close()


class Relay:
    def __init__(self, config: dict) -> None:
        self.config = config
        self.limit, self.owner_limit = LoginLimit(), LoginLimit()
        self.viewers: set[Viewer] = set()
        self.robot = None               # the current robot WebSocket
        self.video = self.commands = None   # its other two connections
        self.to_robot = ToRobot()
        self.owner_code = None          # (proof, valid until) of the robot's current one-time code
        self.driver = None              # the owner's page that has the sliders
        self.sounds: list[str] = []
        self.sound_at = -math.inf
        self.last_heard = None          # when the last valid state arrived
        self.hello = None
        self.attempt = None
        self.history: deque[dict] = deque(maxlen=HISTORY)
        # Signing key for cookies. Derived from both secrets: changing either logs everyone out,
        # and a relay restart does not, so open pages can reconnect by themselves.
        self.cookie_key = hmac.new(config['robot_token'].encode(),
                                   b'viewer-cookie:' + config['viewer_passcode'].encode(), hashlib.sha256).digest()

    # ---- login ----
    def sign(self, name: str, expires: str) -> str:
        # The name is part of the signature, so a viewer's cookie can never pass as the owner's.
        text = ('' if name == COOKIE else name + ':') + expires
        return hmac.new(self.cookie_key, text.encode(errors='backslashreplace'), hashlib.sha256).hexdigest()

    def set_cookie(self, response: web.StreamResponse, name: str, seconds: int) -> None:
        expires = str(int(time.time()) + seconds)
        response.set_cookie(name, f'{expires}.{self.sign(name, expires)}', max_age=seconds, httponly=True,
                            samesite='Lax', secure=bool(self.config['public_origin']), path='/')

    def has_cookie(self, request: web.Request, name: str) -> bool:
        expires, _, signature = request.cookies.get(name, '').partition('.')
        return same(signature, self.sign(name, expires)) and expires.isdigit() and int(expires) > time.time()

    def is_owner(self, request: web.Request) -> bool:
        return self.has_cookie(request, OWNER_COOKIE)

    def logged_in(self, request: web.Request) -> bool:
        return self.has_cookie(request, COOKIE) or self.is_owner(request)

    def client_address(self, request: web.Request) -> str:
        # Behind the web server every connection comes from it; the real address is the last
        # one it appended to X-Forwarded-For. Without a public address that header is not trusted.
        forwarded = request.headers.get('X-Forwarded-For', '')
        if self.config['public_origin'] and forwarded:
            return forwarded.split(',')[-1].strip()
        return request.remote or '?'

    def origin_ok(self, request: web.Request) -> bool:
        """Stops other websites from opening our WebSocket with the viewer's cookie."""
        expected = self.config['public_origin'] or f'http://{request.host}'
        return request.headers.get('Origin') == expected

    async def login_page(self, request: web.Request) -> web.StreamResponse:
        slides = 'presentation' in request.query     # came from /presentation: go back there afterwards
        if self.logged_in(request):
            raise web.HTTPFound('/presentation' if slides else '/')
        html = (STATIC / 'login.html').read_text(encoding='utf-8')
        if slides:
            html = html.replace('action="/login"', 'action="/login?presentation"')
        note = 'Wrong passcode.' if 'wrong' in request.query else ''
        return web.Response(text=html.replace('<!--NOTE-->', note), content_type='text/html')

    async def login(self, request: web.Request) -> web.StreamResponse:
        if not self.origin_ok(request):
            raise web.HTTPForbidden(text='wrong origin')
        address = self.client_address(request)
        if self.limit.blocked(address):
            raise web.HTTPTooManyRequests(text='Too many wrong passcodes. Wait a minute.')
        slides = 'presentation' in request.query
        passcode = (await request.post()).get('passcode')
        if not isinstance(passcode, str) or not same(passcode.strip(), self.config['viewer_passcode']):
            self.limit.failed(address)
            raise web.HTTPFound('/login?wrong&presentation' if slides else '/login?wrong')
        response = web.HTTPFound('/presentation' if slides else '/')
        self.set_cookie(response, COOKIE, SESSION_S)
        raise response

    async def owner_page(self, request: web.Request) -> web.StreamResponse:
        if self.is_owner(request):
            raise web.HTTPFound('/drive')
        html = (STATIC / 'owner.html').read_text(encoding='utf-8')
        note = {'wrong': 'Wrong or used code.', 'offline': 'The robot is not connected.'}.get(request.query_string, '')
        return web.Response(text=html.replace('<!--NOTE-->', note), content_type='text/html')

    async def owner_login(self, request: web.Request) -> web.StreamResponse:
        if not self.origin_ok(request):
            raise web.HTTPForbidden(text='wrong origin')
        address = self.client_address(request)
        if self.owner_limit.blocked(address):
            raise web.HTTPTooManyRequests(text='Too many wrong codes. Wait a minute.')
        code = (await request.post()).get('code')
        if self.commands is None or self.owner_code is None:
            raise web.HTTPFound('/owner?offline')
        proof, until = self.owner_code
        if not isinstance(code, str) or time.monotonic() > until \
                or not same(code_proof(self.config['robot_token'], ''.join(code.split())), proof):
            self.owner_limit.failed(address)
            raise web.HTTPFound('/owner?wrong')
        self.owner_code = None          # works once
        self.to_robot.put({'cmd': 'code_used'})
        response = web.HTTPFound('/drive')
        self.set_cookie(response, OWNER_COOKIE, OWNER_S)
        raise response

    async def page(self, request: web.Request) -> web.StreamResponse:
        if request.path == '/drive' and not self.is_owner(request):
            raise web.HTTPFound('/owner')
        return web.FileResponse(STATIC / FILES[request.path])

    # ---- robot side ----
    def tell_viewers(self, kind: str, message: str | bytes) -> None:
        for viewer in self.viewers:
            viewer.put(kind, message)

    def check_robot(self, request: web.Request) -> None:
        scheme, _, token = request.headers.get('Authorization', '').partition(' ')
        if scheme != 'Bearer' or not same(token, self.config['robot_token']):
            raise web.HTTPUnauthorized(text='wrong robot token')

    async def video_socket(self, request: web.Request) -> web.StreamResponse:
        self.check_robot(request)
        ws, delay = web.WebSocketResponse(max_msg_size=MAX_FRAME, compress=False), Delay()
        await ws.prepare(request)
        if self.video is not None:
            await self.video.close()
        self.video = ws
        try:
            async for message in ws:
                if message.type != WSMsgType.BINARY:
                    break
                head, _, data = message.data.partition(b'\n')
                header = parse_object(head[:1024].decode('utf-8'))
                kind, key = header['kind'], header['key']
                if kind not in ('raw', 'debug') or not isinstance(key, bool):
                    raise ValueError('bad video packet')
                late = delay(number(header.pop('mono')))
                number_ = int(number(header.pop('n')))
                header.update(age_s=round(number(header['age_s']) + late, 3), relay_clock=time.monotonic())
                packet = json.dumps(header).encode() + b'\n' + data
                for viewer in self.viewers:
                    if kind in viewer.streams:
                        viewer.put_video(kind, key, packet)
                await ws.send_str(json.dumps({'ack': number_}))
        except (ValueError, TypeError, KeyError, RecursionError) as error:
            print(f'[relay] bad video from the robot: {type(error).__name__}', flush=True)
        except ConnectionError:
            pass
        finally:
            await ws.close()
            if self.video is ws:
                self.video = None
        return ws

    async def command_socket(self, request: web.Request) -> web.StreamResponse:
        self.check_robot(request)
        ws = web.WebSocketResponse(max_msg_size=4096, compress=False)
        await ws.prepare(request)
        if self.commands is not None:
            await self.commands.close()
        self.commands, self.to_robot = ws, ToRobot()    # nothing from before this connection is carried out
        sending = asyncio.create_task(self.to_robot.send(ws))
        self.tell_streams()
        print('[relay] robot takes commands', flush=True)
        try:
            while True:
                message = await asyncio.wait_for(ws.receive(), ROBOT_SILENT_S)
                if message.type != WSMsgType.TEXT:
                    break
                data = parse_object(message.data)
                if data.get('type') == 'owner_code' and isinstance(data['proof'], str):
                    self.owner_code = (data['proof'], time.monotonic() + number(data['valid_s']))
        except (asyncio.TimeoutError, ConnectionError, ValueError, TypeError, KeyError, RecursionError):
            pass
        finally:
            sending.cancel()
            await asyncio.gather(sending, return_exceptions=True)
            await ws.close()
            if self.commands is ws:
                self.commands = self.owner_code = None
            print('[relay] command connection closed', flush=True)
        return ws

    def tell_streams(self) -> None:
        """The robot encodes only what somebody watches."""
        streams = set().union(*(viewer.streams for viewer in self.viewers))
        self.to_robot.put({'cmd': 'watch', 'streams': sorted(streams)})

    async def robot_socket(self, request: web.Request) -> web.StreamResponse:
        self.check_robot(request)
        if self.robot is not None:
            if self.last_heard and time.monotonic() - self.last_heard < ROBOT_BUSY_S:
                raise web.HTTPConflict(text='another sender is connected')
            await self.robot.close()
        ws = web.WebSocketResponse(max_msg_size=MAX_FRAME, compress=False)
        await ws.prepare(request)
        self.robot = ws
        self.network_delay = Delay()
        print('[relay] robot connected', flush=True)
        try:
            while True:
                message = await asyncio.wait_for(ws.receive(), ROBOT_SILENT_S)
                if message.type == WSMsgType.TEXT:
                    await self.robot_text(ws, message.data)
                elif message.type == WSMsgType.BINARY:
                    self.robot_frame(message.data)
                else:
                    break
        except asyncio.TimeoutError:
            print('[relay] robot went silent', flush=True)
        except (ValueError, TypeError, KeyError, RecursionError) as error:
            print(f'[relay] bad message from the robot: {type(error).__name__}', flush=True)
        except ConnectionError:
            pass
        finally:
            await ws.close()
            if self.robot is ws:
                self.robot = None
            print('[relay] robot disconnected', flush=True)
        return ws

    async def robot_text(self, ws: web.WebSocketResponse, text: str) -> None:
        if len(text) > MAX_STATE:
            raise ValueError('state too large')
        data = parse_object(text)
        if data['type'] == 'hello':
            if self.hello is None or self.hello['session'] != data['session']:
                self.history.clear()
                self.attempt = None
            self.hello = data
            self.tell_viewers('hello', text)
        elif data['type'] == 'state':
            seq, delay = int(number(data['seq'])), self.network_delay(number(data['mono']))
            self.last_heard = time.monotonic() - delay
            if data.get('attempt') != self.attempt:
                self.attempt = data.get('attempt')
                self.history.clear()
            # Viewers who open the page later get the past states (without lidar) to draw the trail.
            self.history.append({key: value for key, value in data.items() if key != 'scan'})
            data.update(relay_clock=time.monotonic(), delay_s=round(delay, 3))
            self.tell_viewers('state', json.dumps(data))
            await ws.send_str(json.dumps({'ack': seq}))
        elif data['type'] == 'sounds':
            self.sounds = [str(name)[:40] for name in data['names']][:60]
            self.tell_viewers('sounds', self.sound_list())
        else:
            raise ValueError('unknown message type')

    def robot_frame(self, data: bytes) -> None:
        head = data[:1024].split(b'\n', 1)[0]
        jpeg = data[len(head) + 1:]
        header = parse_object(head.decode('utf-8'))
        kind = header['kind']
        if kind not in ('raw', 'debug') or not jpeg.startswith(b'\xff\xd8'):
            raise ValueError('bad picture')
        delay = self.network_delay(number(header['mono']))
        out = {'kind': kind, 'age_s': round(number(header['age_s']) + delay, 3), 'relay_clock': time.monotonic()}
        packet = json.dumps(out).encode() + b'\n' + jpeg
        for viewer in self.viewers:
            if f'{kind}_jpeg' in viewer.streams:
                viewer.put(kind, packet)

    # ---- browser side ----
    def sound_list(self) -> str:
        return json.dumps({'type': 'sounds', 'names': self.sounds})

    def heartbeat(self, viewer: Viewer) -> str:
        """Lets the page tell "relay is up, robot is gone" from "relay is gone"."""
        now = time.monotonic()
        return json.dumps({'type': 'relay', 'relay_clock': now, 'robot_connected': self.robot is not None,
                           'viewers': len(self.viewers), 'owner': viewer.owner, 'commands': self.commands is not None,
                           'driver': viewer is self.driver,
                           'last_heard_s': None if self.last_heard is None else round(now - self.last_heard, 2)})

    async def viewer_socket(self, request: web.Request) -> web.StreamResponse:
        if not self.origin_ok(request):
            raise web.HTTPForbidden(text='wrong origin')
        owner = self.is_owner(request)
        if len(self.viewers) >= MAX_VIEWERS and not owner:
            raise web.HTTPServiceUnavailable(text='too many viewers')
        ws = web.WebSocketResponse(max_msg_size=1024, heartbeat=10, compress=False)
        await ws.prepare(request)
        viewer = Viewer(owner)
        first = [self.heartbeat(viewer), self.sound_list()]
        if self.hello:
            first += [json.dumps(self.hello), json.dumps({'type': 'history', 'states': list(self.history)})]
        self.viewers.add(viewer)
        self.tell_streams()
        sending = asyncio.create_task(self.send_to_viewer(ws, viewer, first))
        try:
            async for message in ws:
                if message.type == WSMsgType.TEXT and not viewer.too_many():
                    try:
                        self.from_viewer(viewer, parse_object(message.data))
                    except (ValueError, TypeError, KeyError, RecursionError):
                        pass    # nonsense from a browser has no effect
        finally:
            self.viewers.discard(viewer)
            if self.driver is viewer:
                self.driver = None      # the robot stands still when no slider data arrives
            self.tell_streams()
            sending.cancel()
            await asyncio.gather(sending, return_exceptions=True)
        return ws

    def from_viewer(self, viewer: Viewer, data: dict) -> None:
        name = data['cmd']
        if name == 'watch':
            viewer.watch(STREAMS & set(data['streams']))
            self.tell_streams()
        elif name == 'sound':
            self.play_sound(viewer, data['id'])
        elif viewer.owner and name in OWNER_COMMANDS:
            if self.commands is None:
                viewer.put('note', json.dumps({'type': 'note', 'text': 'the robot is not connected'}))
            elif name == 'drive':
                if self.driver is viewer and viewer.delay(number(data['t'])) < LATE_S:
                    self.to_robot.put({'cmd': 'drive', 'speed': number(data['speed']), 'turn': number(data['turn'])})
            elif name == 'audio':
                levels = {k: min(1.0, max(0.0, number(v))) for k, v in data.items() if k in LEVELS}
                if isinstance(data.get('on'), bool):
                    levels['on'] = data['on']
                self.to_robot.put({'cmd': 'audio', **levels})
            elif name == 'engine':      # only the sound of it
                if isinstance(data['on'], bool):
                    self.to_robot.put({'cmd': 'engine', 'on': data['on']})
            else:
                if name == 'manual_on':
                    self.driver = viewer    # the newest page to ask has the sliders
                mode = {'mode': data['mode']} if data.get('mode') in ('race', 'practice') else {}
                self.to_robot.put({'cmd': name, **mode})

    def play_sound(self, viewer: Viewer, sound) -> None:
        if isinstance(sound, bool) or not isinstance(sound, int) or not 0 <= sound < len(self.sounds):
            return
        now = time.monotonic()
        wait = max(self.sound_at + SOUND_GAP_S - now, 0 if viewer.owner else viewer.sound_at + SOUND_WAIT_S - now)
        if wait > 0 or self.commands is None:
            viewer.put('wait', json.dumps({'type': 'wait', 'seconds': round(max(wait, 0), 1)}))
            return
        self.sound_at = viewer.sound_at = now
        self.to_robot.put({'cmd': 'sound', 'id': sound, 'name': self.sounds[sound]})
        self.tell_viewers('played', json.dumps({'type': 'played', 'id': sound}))

    async def send_to_viewer(self, ws: web.WebSocketResponse, viewer: Viewer, first: list[str]) -> None:
        async def send(message) -> None:
            coroutine = ws.send_str(message) if isinstance(message, str) else ws.send_bytes(message)
            await asyncio.wait_for(coroutine, 10)

        try:
            for message in first:
                await send(message)
            while True:
                try:
                    await asyncio.wait_for(viewer.wake.wait(), 0.5)
                except asyncio.TimeoutError:
                    pass
                viewer.wake.clear()
                viewer.pending['relay'] = self.heartbeat(viewer)
                while viewer.pending or viewer.video:
                    if viewer.pending:
                        await send(viewer.pending.pop(next(iter(viewer.pending))))
                    if viewer.video:
                        await send(viewer.video.popleft())
        except (ConnectionError, asyncio.TimeoutError):
            await ws.close()


def make_app(config: dict) -> web.Application:
    relay = Relay(config)

    @web.middleware
    async def guard(request: web.Request, handler):
        """Everything needs the passcode, except the login page and the robot (own token)."""
        if request.path not in OPEN and not relay.logged_in(request):
            if request.path == '/presentation':
                raise web.HTTPFound('/login?presentation')
            if request.path in ('/', '/util'):
                raise web.HTTPFound('/login')
            raise web.HTTPUnauthorized(text='log in first')
        return await handler(request)

    async def headers(request: web.Request, response: web.StreamResponse) -> None:
        response.headers.update({
            'Cache-Control': 'no-store',
            'X-Content-Type-Options': 'nosniff',
            'Referrer-Policy': 'same-origin',
            'Content-Security-Policy': "default-src 'self'; style-src 'self' 'unsafe-inline' https://fonts.googleapis.com; "
                                       "font-src 'self' https://fonts.gstatic.com; img-src 'self' blob:; "
                                       "frame-ancestors 'none'; base-uri 'none'; form-action 'self'",
        })

    app = web.Application(middlewares=[guard], client_max_size=4096)
    app.on_response_prepare.append(headers)
    app.router.add_get('/login', relay.login_page)
    app.router.add_post('/login', relay.login)
    app.router.add_get('/owner', relay.owner_page)
    app.router.add_post('/owner', relay.owner_login)
    app.router.add_get('/robot', relay.robot_socket)
    app.router.add_get('/video', relay.video_socket)
    app.router.add_get('/commands', relay.command_socket)
    app.router.add_get('/ws', relay.viewer_socket)
    for path in FILES:
        app.router.add_get(path, relay.page)

    async def close_sockets(_app) -> None:
        for ws in (relay.robot, relay.video, relay.commands):
            if ws is not None:
                await ws.close()
    app.on_shutdown.append(close_sockets)
    return app


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=HERE / 'config.local.json')
    parser.add_argument('--host', default='127.0.0.1',
                        help='127.0.0.1 = only this computer (default); 0.0.0.0 = also phones on the same Wi-Fi')
    parser.add_argument('--port', type=int, default=8088)
    args = parser.parse_args()
    config = load_config(args.config)
    if args.host != '127.0.0.1' and not config['public_origin']:
        print('[relay] WARNING: plain http, visible to the local network. Only use this on Wi-Fi you trust.',
              file=sys.stderr, flush=True)
    print(f'[relay] http://127.0.0.1:{args.port}  (passcode: see {args.config.name})', flush=True)
    web.run_app(make_app(config), host=args.host, port=args.port, print=None, access_log=None, shutdown_timeout=2)


if __name__ == '__main__':
    main()
