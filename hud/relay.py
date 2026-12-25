#!/usr/bin/env python3
"""The relay: receives messages from ONE robot and passes them on to browsers.

One-way by design: the only thing a browser can send that has any effect is the login form.
What browsers send over the WebSocket is read and thrown away, and the robot is only ever
sent {"ack": number}.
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

HERE = Path(__file__).resolve().parent
STATIC = HERE / 'static'
COOKIE = 'hud_session'
SESSION_S = 24 * 3600
MAX_STATE = 64 * 1024        # bytes, one state message
MAX_FRAME = 256 * 1024       # bytes, one picture
MAX_VIEWERS = 30
ROBOT_SILENT_S = 5.0         # drop the robot connection after this much silence
ROBOT_BUSY_S = 2.0           # a second sender is refused while the first was heard this recently
HISTORY = 1500               # about 5 minutes at 5 messages per second
FILES = {'/': 'index.html', '/app.js': 'app.js', '/style.css': 'style.css'}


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


class Viewer:
    """Holds only the newest message of each kind, so a slow phone skips instead of lagging."""

    def __init__(self) -> None:
        self.pending: dict[str, str | bytes] = {}
        self.wake = asyncio.Event()

    def put(self, kind: str, message: str | bytes) -> None:
        self.pending[kind] = message
        self.wake.set()


class Relay:
    def __init__(self, config: dict) -> None:
        self.config = config
        self.limit = LoginLimit()
        self.viewers: set[Viewer] = set()
        self.robot = None               # the current robot WebSocket
        self.last_heard = None          # when the last valid state arrived
        self.hello = None
        self.attempt = None
        self.history: deque[dict] = deque(maxlen=HISTORY)
        # Signing key for cookies. Derived from both secrets: changing either logs everyone out,
        # and a relay restart does not, so open pages can reconnect by themselves.
        self.cookie_key = hmac.new(config['robot_token'].encode(),
                                   b'viewer-cookie:' + config['viewer_passcode'].encode(), hashlib.sha256).digest()

    # ---- login ----
    def make_cookie(self) -> str:
        expires = str(int(time.time()) + SESSION_S)
        return f'{expires}.{hmac.new(self.cookie_key, expires.encode(), hashlib.sha256).hexdigest()}'

    def logged_in(self, request: web.Request) -> bool:
        expires, _, signature = request.cookies.get(COOKIE, '').partition('.')
        good = hmac.new(self.cookie_key, expires.encode(errors='backslashreplace'), hashlib.sha256).hexdigest()
        return same(signature, good) and expires.isdigit() and int(expires) > time.time()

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
        if self.logged_in(request):
            raise web.HTTPFound('/')
        html = (STATIC / 'login.html').read_text(encoding='utf-8')
        note = 'Wrong passcode.' if 'wrong' in request.query else ''
        return web.Response(text=html.replace('<!--NOTE-->', note), content_type='text/html')

    async def login(self, request: web.Request) -> web.StreamResponse:
        if not self.origin_ok(request):
            raise web.HTTPForbidden(text='wrong origin')
        address = self.client_address(request)
        if self.limit.blocked(address):
            raise web.HTTPTooManyRequests(text='Too many wrong passcodes. Wait a minute.')
        passcode = (await request.post()).get('passcode')
        if not isinstance(passcode, str) or not same(passcode.strip(), self.config['viewer_passcode']):
            self.limit.failed(address)
            raise web.HTTPFound('/login?wrong')
        response = web.HTTPFound('/')
        response.set_cookie(COOKIE, self.make_cookie(), max_age=SESSION_S, httponly=True, samesite='Lax',
                            secure=bool(self.config['public_origin']), path='/')
        raise response

    async def page(self, request: web.Request) -> web.StreamResponse:
        return web.FileResponse(STATIC / FILES[request.path])

    # ---- robot side ----
    def tell_viewers(self, kind: str, message: str | bytes) -> None:
        for viewer in self.viewers:
            viewer.put(kind, message)

    async def robot_socket(self, request: web.Request) -> web.StreamResponse:
        scheme, _, token = request.headers.get('Authorization', '').partition(' ')
        if scheme != 'Bearer' or not same(token, self.config['robot_token']):
            raise web.HTTPUnauthorized(text='wrong robot token')
        if self.robot is not None:
            if self.last_heard and time.monotonic() - self.last_heard < ROBOT_BUSY_S:
                raise web.HTTPConflict(text='another sender is connected')
            await self.robot.close()
        ws = web.WebSocketResponse(max_msg_size=MAX_FRAME, compress=False)
        await ws.prepare(request)
        self.robot = ws
        self.robot_offset = None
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

    def network_delay(self, robot_clock: float) -> float:
        """How much later than usual a message arrived. The two clocks are never compared directly:
        the fastest message of this connection counts as "no delay"."""
        offset = time.monotonic() - robot_clock
        self.robot_offset = offset if self.robot_offset is None else min(offset, self.robot_offset)
        return offset - self.robot_offset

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
        self.tell_viewers(kind, json.dumps(out).encode() + b'\n' + jpeg)

    # ---- browser side ----
    def heartbeat(self) -> str:
        """Lets the page tell "relay is up, robot is gone" from "relay is gone"."""
        now = time.monotonic()
        return json.dumps({'type': 'relay', 'relay_clock': now, 'robot_connected': self.robot is not None,
                           'last_heard_s': None if self.last_heard is None else round(now - self.last_heard, 2)})

    async def viewer_socket(self, request: web.Request) -> web.StreamResponse:
        if not self.origin_ok(request):
            raise web.HTTPForbidden(text='wrong origin')
        if len(self.viewers) >= MAX_VIEWERS:
            raise web.HTTPServiceUnavailable(text='too many viewers')
        ws = web.WebSocketResponse(max_msg_size=1024, heartbeat=10, compress=False)
        await ws.prepare(request)
        viewer = Viewer()
        first = [self.heartbeat()]
        if self.hello:
            first += [json.dumps(self.hello), json.dumps({'type': 'history', 'states': list(self.history)})]
        self.viewers.add(viewer)
        sending = asyncio.create_task(self.send_to_viewer(ws, viewer, first))
        try:
            async for _ in ws:
                pass  # one-way: whatever a browser sends is ignored
        finally:
            self.viewers.discard(viewer)
            sending.cancel()
            await asyncio.gather(sending, return_exceptions=True)
        return ws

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
                viewer.pending['relay'] = self.heartbeat()
                while viewer.pending:
                    kind = next(iter(viewer.pending))
                    await send(viewer.pending.pop(kind))
        except (ConnectionError, asyncio.TimeoutError):
            await ws.close()


def make_app(config: dict) -> web.Application:
    relay = Relay(config)

    @web.middleware
    async def guard(request: web.Request, handler):
        """Everything needs the passcode, except the login page and the robot (own token)."""
        if request.path not in ('/login', '/robot') and not relay.logged_in(request):
            if request.path == '/':
                raise web.HTTPFound('/login')
            raise web.HTTPUnauthorized(text='log in first')
        return await handler(request)

    async def headers(request: web.Request, response: web.StreamResponse) -> None:
        response.headers.update({
            'Cache-Control': 'no-store',
            'X-Content-Type-Options': 'nosniff',
            'Referrer-Policy': 'same-origin',
            'Content-Security-Policy': "default-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' blob:; "
                                       "frame-ancestors 'none'; base-uri 'none'; form-action 'self'",
        })

    app = web.Application(middlewares=[guard], client_max_size=4096)
    app.on_response_prepare.append(headers)
    app.router.add_get('/login', relay.login_page)
    app.router.add_post('/login', relay.login)
    app.router.add_get('/robot', relay.robot_socket)
    app.router.add_get('/ws', relay.viewer_socket)
    for path in FILES:
        app.router.add_get(path, relay.page)

    async def close_sockets(_app) -> None:
        if relay.robot is not None:
            await relay.robot.close()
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
