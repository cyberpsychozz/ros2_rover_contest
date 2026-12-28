"""Run from the hud folder:  python -m pytest tests"""
import asyncio
import json
import math
import re
import socket
import sys
import time
from pathlib import Path

import numpy as np
import pytest
from aiohttp import ClientSession, CookieJar, WSMsgType, WSServerHandshakeError, web

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import relay as relay_module
from relay import load_config, make_app
from sender import RunState, Sender, load_sender_config

CONFIG = {'viewer_passcode': 'test-passcode', 'robot_token': 't' * 40, 'public_origin': ''}
TRACK = {'spawn': [0, 0, 0], 'route': [[0, 0], [1, 0]]}


def free_port() -> int:
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class Server:
    """A real relay on a local port."""

    def __init__(self, port=None, **config):
        self.port, self.config = port or free_port(), {**CONFIG, **config}

    async def __aenter__(self):
        self.app = make_app(self.config)
        self.runner = web.AppRunner(self.app, shutdown_timeout=0.2)
        await self.runner.setup()
        await web.TCPSite(self.runner, '127.0.0.1', self.port).start()
        self.url = f'http://127.0.0.1:{self.port}'
        self.http = ClientSession(cookie_jar=CookieJar(unsafe=True))
        return self

    async def __aexit__(self, *_):
        await self.http.close()
        await self.runner.cleanup()

    async def login(self, passcode='test-passcode', **headers):
        return await self.http.post(self.url + '/login', data={'passcode': passcode}, allow_redirects=False,
                                    headers={'Origin': self.url, **headers})

    def viewer(self, **headers):
        return self.http.ws_connect(self.url + '/ws', headers={'Origin': self.url, **headers})

    def robot(self, token='t' * 40):
        return self.http.ws_connect(self.url + '/robot', headers={'Authorization': 'Bearer ' + token})


def state_message(seq=1, **extra):
    return {'type': 'state', 'seq': seq, 'mono': time.monotonic(), 'attempt': 0, **extra}


HELLO = {'type': 'hello', 'source': 'robot', 'session': 'a', 'track': TRACK}


async def next_of(ws, kind):
    while True:
        message = await asyncio.wait_for(ws.receive(), 3)
        assert message.type in (WSMsgType.TEXT, WSMsgType.BINARY), message
        if message.type == WSMsgType.TEXT:
            data = json.loads(message.data)
            if data['type'] == kind:
                return data
        elif kind == 'picture':
            return message.data


def run(coroutine):
    asyncio.run(asyncio.wait_for(coroutine, 30))


# ---------- secrets and login ----------
@pytest.mark.parametrize('change', [
    {'viewer_passcode': ''}, {'viewer_passcode': 'CHANGE_ME'}, {'viewer_passcode': 'short'}, {'viewer_passcode': None},
    {'robot_token': 'CHANGE_ME'}, {'robot_token': 'x' * 10}, {'public_origin': 'http://ros.gehrman.me'},
])
def test_refuses_bad_secrets(tmp_path, change):
    path = tmp_path / 'config.json'
    path.write_text(json.dumps({**CONFIG, **change}))
    with pytest.raises(SystemExit):
        load_config(path)


def test_refuses_missing_and_example_config(tmp_path):
    with pytest.raises(SystemExit):
        load_config(tmp_path / 'nothing.json')
    with pytest.raises(SystemExit):
        load_config(Path(relay_module.__file__).parent / 'config.example.json')


def test_robot_token_is_not_sent_unencrypted(tmp_path):
    path = tmp_path / 'config.json'
    path.write_text(json.dumps({**CONFIG, 'relay_url': 'ws://example.test/robot'}))
    with pytest.raises(SystemExit):
        load_sender_config(path, None, allow_plain=False)
    assert load_sender_config(path, None, allow_plain=True)[0] == 'ws://example.test/robot'


def test_everything_needs_the_passcode():
    async def check():
        async with Server() as server:
            for path in ('/app.js', '/style.css', '/ws', '/config.local.json', '/static/index.html', '/nothing'):
                assert (await server.http.get(server.url + path)).status == 401, path
            page = await server.http.get(server.url + '/', allow_redirects=False)
            assert (page.status, page.headers['Location']) == (302, '/login')
            with pytest.raises(WSServerHandshakeError) as error:
                await server.viewer()
            assert error.value.status == 401
            for cookie in ('9999999999.0000', 'x.y', '', '9999999999.', '٣.ü'):
                answer = await server.http.get(server.url + '/app.js', headers={'Cookie': f'hud_session={cookie}'})
                assert answer.status == 401
            assert (await server.login('wrong-passcode')).headers['Location'] == '/login?wrong'
            assert (await server.http.get(server.url + '/app.js')).status == 401
            good = await server.login()
            cookie = good.headers['Set-Cookie']
            assert 'HttpOnly' in cookie and 'SameSite=Lax' in cookie and 'Secure' not in cookie
            assert (await server.http.get(server.url + '/app.js')).status == 200
            assert (await server.http.get(server.url + '/config.local.json')).status == 404
    run(check())


def test_public_mode_uses_secure_cookie_and_checks_origin():
    async def check():
        origin = 'https://ros.example.test'
        async with Server(public_origin=origin) as server:
            assert (await server.login()).status == 403          # wrong origin
            good = await server.login(Origin=origin)
            assert 'Secure' in good.headers['Set-Cookie']
    run(check())


def test_login_rate_limit():
    async def check():
        async with Server() as server:
            for _ in range(5):
                assert (await server.login('wrong')).status == 302
            assert (await server.login('wrong')).status == 429
            assert (await server.login()).status == 429           # even the right one has to wait
    run(check())


def test_viewer_websocket_checks_origin():
    async def check():
        async with Server() as server:
            await server.login()
            with pytest.raises(WSServerHandshakeError) as error:
                await server.viewer(Origin='https://evil.test')
            assert error.value.status == 403
            await (await server.viewer()).close()
    run(check())


def test_robot_token():
    async def check():
        async with Server() as server:
            await server.login()  # a viewer's cookie must not open the robot side
            for token in ('', 'wrong', 'test-passcode'):
                with pytest.raises(WSServerHandshakeError) as error:
                    await server.robot(token)
                assert error.value.status == 401
            assert (await server.http.get(server.url + '/robot?token=' + 't' * 40)).status == 401
    run(check())


# ---------- one-way ----------
def test_browser_messages_are_ignored():
    async def check():
        async with Server() as server:
            await server.login()
            async with server.robot() as robot, server.viewer() as viewer, server.viewer() as other:
                await robot.send_json(HELLO)
                for text in ('{"type":"state","seq":99,"mono":0}', '{"ack":7}', 'go', json.dumps(HELLO)):
                    await viewer.send_str(text)
                await viewer.send_bytes(b'{"kind":"raw"}\n\xff\xd8')
                await robot.send_json(state_message(1, note='real'))
                assert (await robot.receive_json()) == {'ack': 1}  # the only thing the robot ever hears
                assert (await next_of(other, 'state'))['note'] == 'real'
                with pytest.raises(asyncio.TimeoutError):
                    await asyncio.wait_for(robot.receive(), 0.7)
    run(check())


def test_big_and_broken_messages():
    async def check():
        async with Server() as server:
            await server.login()
            async with server.viewer() as viewer:
                await viewer.send_str('x' * 5000)
                while (message := await asyncio.wait_for(viewer.receive(), 3)).type == WSMsgType.TEXT:
                    pass
                assert message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED)
            for bad in ('no json', '[]', '{"type":"state","seq":1,"mono":NaN}', '{"type":"other"}', 'x' * 70000):
                async with server.robot() as robot:
                    await robot.send_str(bad)
                    assert (await asyncio.wait_for(robot.receive(), 3)).type == WSMsgType.CLOSE
            async with server.robot() as robot:  # not a JPEG
                await robot.send_bytes(b'{"kind":"raw","age_s":0,"mono":0}\n<html>')
                assert (await asyncio.wait_for(robot.receive(), 3)).type == WSMsgType.CLOSE
    run(check())


# ---------- staleness ----------
def test_relay_reports_silence_and_late_messages():
    async def check():
        async with Server() as server:
            await server.login()
            async with server.viewer() as viewer, server.robot() as robot:
                assert (await next_of(viewer, 'relay'))['last_heard_s'] is None
                await robot.send_json(HELLO)
                await robot.send_json(state_message(1))
                assert (await next_of(viewer, 'state'))['delay_s'] == 0
                # A message that left the robot 3 s ago arrives now: must not look fresh.
                late = state_message(2)
                late['mono'] -= 3
                await robot.send_json(late)
                assert (await next_of(viewer, 'state'))['delay_s'] == pytest.approx(3, abs=0.2)
                assert (await next_of(viewer, 'relay'))['last_heard_s'] >= 2.8
    run(check())


def test_late_viewer_gets_history_not_a_live_state():
    async def check():
        async with Server() as server:
            await server.login()
            async with server.robot() as robot:
                await robot.send_json(HELLO)
                for seq in (1, 2):
                    await robot.send_json(state_message(seq, scan={'pts': []}))
                    await robot.receive_json()
                async with server.viewer() as viewer:
                    history = await next_of(viewer, 'history')
                    assert [s['seq'] for s in history['states']] == [1, 2]
                    assert 'scan' not in history['states'][0]
                await robot.send_json(state_message(3, attempt=1))  # a new attempt starts a new trail
                await robot.receive_json()
                async with server.viewer() as viewer:
                    assert [s['seq'] for s in (await next_of(viewer, 'history'))['states']] == [3]
    run(check())


def test_second_sender_is_refused_while_first_is_active():
    async def check():
        async with Server() as server:
            async with server.robot() as robot:
                await robot.send_json(HELLO)
                await robot.send_json(state_message(1))
                await robot.receive_json()
                with pytest.raises(WSServerHandshakeError) as error:
                    await server.robot()
                assert error.value.status == 409
    run(check())


# ---------- sender ----------
def test_sender_drops_and_reconnects():
    async def check():
        port, state = free_port(), RunState(TRACK, [0, 0, 0])
        sender = Sender(f'ws://127.0.0.1:{port}/robot', CONFIG['robot_token'], state, 'robot')
        sender.start()  # the relay does not exist yet
        try:
            await asyncio.sleep(0.3)
            async with Server(port) as server:
                await server.login()
                async with server.viewer() as viewer:
                    assert (await next_of(viewer, 'state'))['odom'] is None
                    started = time.monotonic()
                    for i in range(200):  # far more than can be sent
                        state.on_topic('odom', {'x': i, 'y': 0, 'yaw_deg': math.nan})
                        state.on_frame('raw', np.zeros((480, 640, 3), np.uint8))
                    assert time.monotonic() - started < 0.5  # callbacks never wait for the network
                    assert (await next_of(viewer, 'picture')).split(b'\n', 1)[1].startswith(b'\xff\xd8')
                    while (await next_of(viewer, 'state'))['odom']['data'] != {'x': 199, 'y': 0, 'yaw_deg': None}:
                        pass
                    before = sender.sent
                    await asyncio.sleep(2)
                    assert sender.sent - before <= 11  # at most 5 per second
            await asyncio.sleep(1)  # relay gone
            assert sender.is_alive()
            async with Server(port) as server:  # relay back
                await server.login()
                async with server.viewer() as viewer:
                    assert (await next_of(viewer, 'state'))['odom']['data']['x'] == 199
            assert sender.connections >= 2
        finally:
            await asyncio.to_thread(sender.stop)
    run(check())


def test_cookie_survives_relay_restart():
    async def check():
        port = free_port()
        async with Server(port) as server:
            cookie = (await server.login()).cookies['hud_session'].value
        headers = {'Cookie': 'hud_session=' + cookie}
        async with Server(port) as server:
            assert (await server.http.get(server.url + '/app.js', headers=headers)).status == 200
        async with Server(port, viewer_passcode='changed-passcode') as server:
            assert (await server.http.get(server.url + '/app.js', headers=headers)).status == 401
    run(check())


# ---------- start alignment ----------
def test_alignment_is_fixed_and_position_stays_raw():
    state = RunState(TRACK, [5, 6, 90])
    state.on_topic('odom', {'x': 1.0, 'y': 2.0, 'yaw_deg': 10.0})
    state.on_topic('mavlink', {'enabled': False})
    state.on_topic('odom', {'x': 1.5, 'y': 2.0, 'yaw_deg': 20.0})
    assert state.align['odom'] == [1.0, 2.0, 10.0]
    state.on_topic('mavlink', {'enabled': True})
    expected = {'odom': [1.5, 2.0, 20.0], 'track': [5, 6, 90], 'taken_at': 'control enabled'}
    assert (state.attempt, state.align) == (1, expected)
    for x in range(50):
        state.on_topic('odom', {'x': float(x), 'y': -99.0, 'yaw_deg': 0.0})
        state.on_topic('mavlink', {'enabled': x < 40})  # switched off at the end
        assert state.align == expected
        assert state.message()['odom']['data'] == {'x': float(x), 'y': -99.0, 'yaw_deg': 0.0}


# ---------- presentation ----------
def test_presentation_needs_the_passcode_and_comes_back_after_login():
    async def check():
        async with Server() as server:
            async def get(path, **headers):
                return await server.http.get(server.url + path, allow_redirects=False, headers=headers)

            assert (await get('/presentation')).headers['Location'] == '/login?presentation'
            assert (await get('/presentation/contents/r1.mp4')).status == 401
            assert 'action="/login?presentation"' in await (await get('/login?presentation')).text()

            async def login(passcode):
                answer = await server.http.post(server.url + '/login?presentation', data={'passcode': passcode},
                                                allow_redirects=False, headers={'Origin': server.url})
                return answer.headers['Location']
            assert await login('nope') == '/login?wrong&presentation'
            assert await login('test-passcode') == '/presentation'

            page = await (await get('/presentation')).text()
            files = set(re.findall(r'(?:src|href|poster)="(/[^"]+)"', page))
            files |= set(re.findall(r'url\((/[^)]+)\)', await (await get('/presentation/presentation.css')).text()))
            assert len(files) == 26
            for path in files:
                assert (await get(path)).status == 200, path
            part = await get('/presentation/contents/r1.mp4', Range='bytes=0-9')    # iPhones ask for videos in parts
            assert (part.status, part.content_type) == (206, 'video/mp4')
    run(check())
