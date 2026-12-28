"""Owner login, commands, soundboard and video in the relay.  python -m pytest tests/test_remote_relay.py"""
import asyncio
import contextlib
import json
import time

import pytest
from aiohttp import ClientSession, CookieJar, WSServerHandshakeError
from test_hud import CONFIG, HELLO, Server, next_of, run, state_message

import relay as relay_module
from control import code_proof
from wsclient import TEXT, WsClient

BEARER = {'Authorization': 'Bearer ' + 't' * 40}
CODE = '12345678'


def owner_code(code=CODE, valid_s=60):
    return {'type': 'owner_code', 'proof': code_proof('t' * 40, code), 'valid_s': valid_s}


async def command(ws, *skip):
    """The next command the robot gets, leaving out the ones in `skip`."""
    while True:
        data = json.loads((await asyncio.wait_for(ws.receive(), 3)).data)
        if data['cmd'] not in skip:
            data.pop('clock')
            return data


async def nothing(ws, *skip):
    with pytest.raises(asyncio.TimeoutError):
        await asyncio.wait_for(command(ws, *skip), 0.3)


@contextlib.asynccontextmanager
async def second_person(server):
    async with ClientSession(cookie_jar=CookieJar(unsafe=True)) as http:
        await http.post(server.url + '/login', data={'passcode': CONFIG['viewer_passcode']}, allow_redirects=False,
                        headers={'Origin': server.url})
        yield http


async def enter(server, code):
    return await server.http.post(server.url + '/owner', data={'code': code}, allow_redirects=False,
                                  headers={'Origin': server.url})


def test_owner_code_works_once():
    async def check():
        async with Server() as server:
            assert (await enter(server, CODE)).headers['Location'] == '/owner?offline'
            async with server.http.ws_connect(server.url + '/commands', headers=BEARER) as robot:
                await robot.send_json(owner_code())
                await asyncio.sleep(0.1)
                assert (await enter(server, '00000000')).headers['Location'] == '/owner?wrong'
                good = await enter(server, ' 1234 5678 ')
                assert good.headers['Location'] == '/drive'
                assert 'HttpOnly' in good.headers['Set-Cookie']
                assert await command(robot, 'watch') == {'cmd': 'code_used'}
                assert (await server.http.get(server.url + '/', allow_redirects=False)).status == 200   # viewer too
                async with second_person(server) as other:
                    again = await other.post(server.url + '/owner', data={'code': CODE}, allow_redirects=False,
                                             headers={'Origin': server.url})
                    assert again.headers['Location'] == '/owner?offline'
                    drive = await other.get(server.url + '/drive', allow_redirects=False)
                    assert drive.headers['Location'] == '/owner'
    run(check())


def test_expired_code_and_guessing():
    async def check():
        async with Server() as server:
            async with server.http.ws_connect(server.url + '/commands', headers=BEARER) as robot:
                await robot.send_json(owner_code(valid_s=0))
                await asyncio.sleep(0.1)
                assert (await enter(server, CODE)).headers['Location'] == '/owner?wrong'
                await robot.send_json(owner_code())
                await asyncio.sleep(0.1)
                for _ in range(4):
                    await enter(server, '1')
                assert (await enter(server, CODE)).status == 429
    run(check())


def test_viewer_cookie_is_not_an_owner_cookie():
    async def check():
        async with Server() as server:
            value = (await server.login()).cookies['hud_session'].value
            page = await server.http.get(server.url + '/drive', allow_redirects=False,
                                         headers={'Cookie': f'hud_owner={value}'})
            assert page.headers['Location'] == '/owner'
            for path in ('/commands', '/video'):
                with pytest.raises(WSServerHandshakeError) as error:
                    await server.http.ws_connect(server.url + path)
                assert error.value.status == 401
    run(check())


def test_util_page_is_for_everybody_with_the_passcode():
    async def check():
        async with Server() as server:
            page = await server.http.get(server.url + '/util', allow_redirects=False)
            assert page.headers['Location'] == '/login'
            for path in ('/util.js', '/keys/boom.webp'):
                assert (await server.http.get(server.url + path)).status == 401
            async with second_person(server) as other:
                for path in ('/', '/app.js', '/util', '/util.js', '/util.css', '/keys/boom.webp'):
                    assert (await other.get(server.url + path, allow_redirects=False)).status == 200
    run(check())


def test_only_the_owner_commands_the_robot():
    async def check():
        async with Server() as server:
            async with server.http.ws_connect(server.url + '/commands', headers=BEARER) as robot, \
                    second_person(server) as other:
                await robot.send_json(owner_code())
                await asyncio.sleep(0.1)
                await enter(server, CODE)
                headers = {'Origin': server.url}
                async with server.viewer() as owner, other.ws_connect(server.url + '/ws', headers=headers) as guest:
                    for name in sorted(relay_module.OWNER_COMMANDS):
                        await guest.send_json({'cmd': name, 'speed': 1, 'turn': 0, 't': 0, 'on': True})
                    await nothing(robot, 'watch', 'code_used')
                    await owner.send_json({'cmd': 'drive', 'speed': 1, 'turn': 0, 't': 0})  # not at the wheel yet
                    await nothing(robot, 'watch')
                    await owner.send_json({'cmd': 'prepare', 'mode': 'practice'})
                    assert await command(robot, 'watch') == {'cmd': 'prepare', 'mode': 'practice'}
                    await owner.send_json({'cmd': 'manual_on'})
                    assert await command(robot, 'watch') == {'cmd': 'manual_on'}
                    now = time.monotonic()
                    await owner.send_json({'cmd': 'drive', 'speed': 0.5, 'turn': -1, 't': now})
                    assert await command(robot, 'watch') == {'cmd': 'drive', 'speed': 0.5, 'turn': -1.0}
                    await owner.send_json({'cmd': 'drive', 'speed': 1, 'turn': 0, 't': now - 1})    # a second late
                    await owner.send_json({'cmd': 'drive', 'speed': 'NaN', 'turn': 0, 't': now})
                    await owner.send_str('nonsense')
                    await nothing(robot, 'watch')
                    await owner.send_json({'cmd': 'audio', 'master': 7, 'songs': 0.5, 'on': False, 'x': 1})
                    assert await command(robot, 'watch') == {'cmd': 'audio', 'master': 1.0, 'songs': 0.5, 'on': False}
                    await owner.send_json({'cmd': 'engine', 'on': 'yes'})
                    await owner.send_json({'cmd': 'engine', 'on': False, 'x': 1})
                    assert await command(robot, 'watch') == {'cmd': 'engine', 'on': False}
                    await owner.send_json({'cmd': 'stop'})
                    assert await command(robot, 'watch') == {'cmd': 'stop'}
    run(check())


def test_soundboard_cooldowns(monkeypatch):
    monkeypatch.setattr(relay_module, 'SOUND_GAP_S', 0.2)
    monkeypatch.setattr(relay_module, 'SOUND_WAIT_S', 0.8)

    async def check():
        async with Server() as server:
            await server.login()
            async with server.robot() as telemetry, second_person(server) as other, \
                    server.http.ws_connect(server.url + '/commands', headers=BEARER) as robot:
                await telemetry.send_json(HELLO)
                await telemetry.send_json({'type': 'sounds', 'names': ['horn', 'boing']})
                await asyncio.sleep(0.1)
                headers = {'Origin': server.url}
                async with server.viewer() as one, other.ws_connect(server.url + '/ws', headers=headers) as two:
                    assert (await next_of(one, 'sounds'))['names'] == ['horn', 'boing']
                    for bad in (2, -1, True, '0', None):
                        await one.send_json({'cmd': 'sound', 'id': bad})
                    await one.send_json({'cmd': 'sound', 'id': 1})
                    assert await command(robot, 'watch') == {'cmd': 'sound', 'id': 1, 'name': 'boing'}
                    assert (await next_of(two, 'played'))['id'] == 1
                    await two.send_json({'cmd': 'sound', 'id': 0})      # too soon after somebody else
                    await asyncio.sleep(0.25)
                    await one.send_json({'cmd': 'sound', 'id': 0})      # too soon after their own
                    assert (await next_of(one, 'wait'))['seconds'] > 0
                    await two.send_json({'cmd': 'sound', 'id': 0})
                    assert (await command(robot, 'watch'))['name'] == 'horn'
                    await nothing(robot, 'watch')
    run(check())


def video_packet(n, kind='raw', key=False, size=100):
    head = {'kind': kind, 'n': n, 'mono': time.monotonic(), 'age_s': 0.05, 'key': key}
    return json.dumps(head).encode() + b'\n' + bytes(size)


def test_video_goes_only_to_those_who_watch_and_starts_at_a_keyframe():
    async def check():
        async with Server() as server:
            await server.login()
            async with server.http.ws_connect(server.url + '/video', headers=BEARER) as video, \
                    server.http.ws_connect(server.url + '/commands', headers=BEARER) as robot, \
                    server.viewer() as watching, server.viewer() as lanes:
                await watching.send_json({'cmd': 'watch', 'streams': ['raw', 'evil']})
                await lanes.send_json({'cmd': 'watch', 'streams': ['debug']})
                for _ in range(10):
                    streams = (await command(robot))['streams']
                    if streams == ['debug', 'raw']:
                        break
                assert streams == ['debug', 'raw']
                for n, key in enumerate([False, True, False]):
                    await video.send_bytes(video_packet(n, key=key))
                    assert json.loads((await video.receive()).data) == {'ack': n}
                await video.send_bytes(video_packet(3, 'debug', True))
                got = [json.loads((await next_of(watching, 'picture')).split(b'\n')[0]) for _ in range(2)]
                assert [(p['kind'], p['key']) for p in got] == [('raw', True), ('raw', False)]
                assert json.loads((await next_of(lanes, 'picture')).split(b'\n')[0])['kind'] == 'debug'
    run(check())


def test_slow_viewer_skips_to_the_next_keyframe():
    async def check():
        viewer = relay_module.Viewer()
        viewer.watch({'raw'})
        for n in range(relay_module.MAX_VIDEO_QUEUE + 5):
            viewer.put_video('raw', n == 0, b'%d' % n)
        assert not viewer.video                 # the old ones are gone, the new ones useless without a keyframe
        viewer.put_video('raw', True, b'key')
        viewer.put_video('raw', False, b'next')
        assert list(viewer.video) == [b'key', b'next']
    run(check())


def test_fifty_viewers():
    async def check():
        async with Server() as server:
            await server.login()
            async with server.http.ws_connect(server.url + '/video', headers=BEARER) as video, server.robot() as robot:
                await robot.send_json(HELLO)
                viewers = await asyncio.gather(*(server.viewer() for _ in range(50)))
                for viewer in viewers:
                    await viewer.send_json({'cmd': 'watch', 'streams': ['raw']})
                await asyncio.sleep(0.2)

                async def count(viewer):
                    pictures = 0
                    while pictures < 45:
                        await next_of(viewer, 'picture')
                        pictures += 1
                    return time.monotonic()
                counting = [asyncio.create_task(count(viewer)) for viewer in viewers]
                for n in range(45):             # 3 s of video at 15 pictures a second
                    await video.send_bytes(video_packet(n, key=n % 15 == 0, size=10000))
                    await robot.send_json(state_message(n))
                    await asyncio.sleep(1 / 15)
                sent = time.monotonic()
                assert max(await asyncio.gather(*counting)) - sent < 0.5
                for viewer in viewers:
                    await viewer.close()
    run(check())


def test_robot_side_client_keeps_half_messages():
    async def check():
        async with Server() as server:
            loop = asyncio.get_running_loop()
            client = await loop.run_in_executor(
                None, WsClient, server.url.replace('http', 'ws') + '/commands', 't' * 40)
            await loop.run_in_executor(None, client.send, TEXT, json.dumps(owner_code()).encode())
            first = json.loads(await loop.run_in_executor(None, client.poll_text, 2))
            assert first['cmd'] == 'watch'
            assert await loop.run_in_executor(None, client.poll_text, 0.05) is None
            whole = bytes([0x81, 5]) + b'hello'
            client.buffer = whole[:4]
            assert await loop.run_in_executor(None, client.poll_text, 0.05) is None and client.buffer == whole[:4]
            client.buffer += whole[4:]
            assert await loop.run_in_executor(None, client.poll_text, 0) == 'hello'
            client.close()
    run(check())
