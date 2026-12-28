#!/usr/bin/env python3
"""Goes through everything the phone can do, on the fake robot (run.sh boot first). Takes about a minute.

  python tests/fake_robot/check.py http://127.0.0.1:8088 VIEWER_PASSCODE [video] [run] [manual] [sound]
"""
import asyncio
import json
import subprocess
import sys
import time

from aiohttp import ClientSession, CookieJar, WSMsgType

URL, PASSCODE = sys.argv[1], sys.argv[2]
PARTS = sys.argv[3:] or ['video', 'run', 'manual', 'sound']
RUN = __file__.rsplit('/', 1)[0] + '/run.sh'


def inside(command: str) -> str:
    return subprocess.run(['docker', 'exec', 'ros2', 'bash', '-c', command], capture_output=True, text=True).stdout.strip()


def pixhawk() -> dict:
    return json.loads(inside('cat /tmp/fake_pixhawk.json'))


class Page:
    """What a browser would see."""

    def __init__(self, ws) -> None:
        self.ws, self.state, self.packets, self.played = ws, {}, [], []
        self.task = asyncio.create_task(self.read())

    async def read(self) -> None:
        async for message in self.ws:
            if message.type == WSMsgType.TEXT:
                data = json.loads(message.data)
                if data['type'] == 'state':
                    self.state = data
                elif data['type'] == 'played':
                    self.played.append(data['id'])
            else:
                head = json.loads(message.data.split(b'\n', 1)[0])
                self.packets.append((time.monotonic(), head, len(message.data)))

    async def send(self, cmd, **data) -> None:
        await self.ws.send_json({'cmd': cmd, **data})

    async def until(self, what, *states, timeout=15.0) -> float:
        started = time.monotonic()
        while (self.state.get('control') or {}).get('state') not in states or self.state['control']['busy']:
            if time.monotonic() - started > timeout:
                raise SystemExit(f'FAILED: {what}: {self.state.get("control")}')
            await asyncio.sleep(0.02)
        took = time.monotonic() - started
        print(f'ok   {what}  ({took:.1f} s, "{self.state["control"]["note"]}")')
        return took


def check(what: str, good, detail='') -> None:
    print(f'{"ok  " if good else "FAILED:"} {what}  {detail}')
    if not good:
        raise SystemExit(1)


async def main() -> None:
    headers = {'Origin': URL}
    async with ClientSession(cookie_jar=CookieJar(unsafe=True), headers=headers) as mine, \
            ClientSession(cookie_jar=CookieJar(unsafe=True), headers=headers) as theirs:
        for _ in range(4):          # right after power-on the code needs a moment to reach the relay
            started = time.monotonic()
            while not (code := inside('cat /root/hudtest/hud/owner_code.txt')) and time.monotonic() - started < 40:
                await asyncio.sleep(1)
            answer = await mine.post(URL + '/owner', data={'code': code}, allow_redirects=False)
            if answer.headers.get('Location') == '/drive':
                break
            await asyncio.sleep(2)
        check('the code makes me the owner', answer.headers.get('Location') == '/drive', answer.headers.get('Location'))
        await theirs.post(URL + '/login', data={'passcode': PASSCODE}, allow_redirects=False)
        me = Page(await mine.ws_connect(URL + '/ws'))
        guest = Page(await theirs.ws_connect(URL + '/ws'))
        await me.until('awake after power-on, motors off', 'idle', timeout=60)
        check('nothing is missing', not me.state['control']['missing'], me.state['control']['missing'])

        for cmd in ('start', 'manual_on', 'zero'):
            await guest.send(cmd)
        await asyncio.sleep(1)
        check('a guest cannot start anything', me.state['control']['state'] == 'idle' and pixhawk()['mode'] == 4)

        if 'video' in PARTS:
            await me.send('watch', streams=['raw', 'debug'])
            await asyncio.sleep(2)
            me.packets.clear()
            await asyncio.sleep(4)
            for kind in ('raw', 'debug'):
                some = [(head, size) for _t, head, size in me.packets if head['kind'] == kind]
                ages = sorted(head['age_s'] for head, _s in some)
                check(f'{kind} video', len(some) > 12, f'{len(some) / 4:.0f} a second, '
                      f'{sum(s for _h, s in some) * 8 / 4e6:.2f} Mbit/s, from the camera to here {1000 * ages[len(ages) // 2]:.0f} ms')
            nice = {name: inside(f'ps -o ni= -C {name}').split()
                    for name in ('lane_follower', 'mavlink_bridge', 'ffmpeg')}
            check('driving has a higher priority than video', nice['lane_follower'] == nice['mavlink_bridge'] == ['0']
                  and all(int(n) >= 10 for n in nice['ffmpeg']), nice)
            await me.send('watch', streams=[])

        if 'run' in PARTS:
            await me.send('zero')
            await me.until('zero', 'zeroed')
            await me.send('start')
            await me.until('start', 'running')
            check('it waits for green', me.state['lane']['data']['checkpoint'] == 'wait_green' and pixhawk()['mode'] == 15)
            for cmd in ('manual_on', 'prepare', 'zero'):
                await me.send(cmd)
            await asyncio.sleep(0.5)
            check('a run accepts nothing but stop', me.state['control']['state'] == 'running')
            inside(r"pkill -KILL -f 'hud/remote\.py'")
            await asyncio.sleep(2.5)
            enabled = 'enabled: true' in inside('source /opt/ros/lyrical/setup.bash; export ROS_DOMAIN_ID=69 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; '
                                                'timeout 6 ros2 topic echo --once /mavlink/status').replace('"', '')
            check('the phone program crashed: the run goes on', enabled and pixhawk()['mode'] == 15)
            me.state = {}
            subprocess.run(['bash', RUN, 'remote'], check=True)
            await me.until('it comes back and shows the run', 'running')
            await me.send('stop')
            await me.until('stop', 'idle')
            check('motors are off', pixhawk()['mode'] == 4)

            # ---- the switch on the robot ----
            inside('echo off > /tmp/fake_switch')
            await asyncio.sleep(1)
            await me.send('start')
            await asyncio.sleep(0.3)
            await me.until('switch on the robot is off', 'idle')
            check('it says why', 'switch' in me.state['control']['note'])
            inside('echo on > /tmp/fake_switch')
            await asyncio.sleep(1)

        if 'manual' in PARTS:
            async def drive(speed, turn, seconds) -> dict:
                """Holds the sliders and looks at the robot before letting go: docker can take longer than the robot waits."""
                end, look = time.monotonic() + seconds, None
                while look is None or not look.done():
                    if look is None and time.monotonic() > end:
                        look = asyncio.create_task(asyncio.to_thread(pixhawk))
                    await me.send('drive', speed=speed, turn=turn, t=time.monotonic())
                    await asyncio.sleep(1 / 15)
                return look.result()

            await me.send('manual_on')
            await me.until('driving by hand', 'manual')
            seen = await drive(0.7, 0, 2)
            check('it drives forwards', seen['v'] > 0.15, seen)
            seen = await drive(0, 1, 3.5)
            check('it turns right', seen['w'] > 0.4, seen)

            async def hold(speed, turn, seconds) -> list:
                """Holds the sliders. Returns (seconds, real turn, heading) as the page sees them, left is positive."""
                started, seen = time.monotonic(), []
                while (now := time.monotonic() - started) < seconds:
                    await me.send('drive', speed=speed, turn=turn, t=time.monotonic())
                    odom = me.state['odom']['data']
                    seen.append((now, odom['w'], odom['yaw_deg']))
                    await asyncio.sleep(1 / 15)
                return seen
            seen = await hold(0, 0, 1.7)
            moved = abs((seen[-1][2] - seen[len(seen) // 2][2] + 180) % 360 - 180)
            check('it stands still after the turn', moved < 1, f'{moved:.1f} degrees')
            left = next((t for t, w, _yaw in await hold(0, -1, 5) if w > 0.1), 99)
            check('it soon turns the other way', left < 3.6, f'after {left:.1f} s (4.4 s without TurnMemory)')
            await hold(0, 0, 1.7)
            seen = await hold(0.7, 0, 2.5)
            curve = max(abs((yaw - seen[0][2] + 180) % 360 - 180) for _t, _w, yaw in seen)
            check('straight after a turn', curve < 35, f'{curve:.0f} degrees off (about 80 without TurnMemory)')
            await drive(0.7, 0, 1)
            await asyncio.sleep(2.5)            # no more slider data, as if the phone was gone
            check('phone gone: it stands', abs(pixhawk()['v']) < 0.05 and me.state['control']['state'] == 'manual', pixhawk())
            await me.send('manual_off')
            await me.until('back to the race code', 'idle', timeout=25)
            await me.send('prepare', mode='practice')
            await asyncio.sleep(0.3)
            await me.until('without the traffic light', 'idle', timeout=25)
            check('mode', me.state['control']['mode'] == 'practice')

        if 'sound' in PARTS:
            await me.send('audio', on=True, master=0.8, songs=0)
            await asyncio.sleep(1.5)
            sound = me.state['sound']
            check('audio is on, songs at 0', sound.get('on') is True and sound.get('songs') == 0, sound)
            await guest.send('sound', id=0)
            await asyncio.sleep(0.6)
            check('a guest plays a sound', guest.played == [0] and me.played == [0])
            size = int(inside('stat -c %s /tmp/speaker.raw') or 0)
            check('the speaker gets sound', size > 100000, f'{size / 192000:.1f} s')
            for on in (False, True):
                await guest.send('engine', on=not on)
                await me.send('engine', on=on)
                await asyncio.sleep(1)
                check(f'engine sound {"on" if on else "off"}, only for the owner', me.state['sound'].get('engine_on') is on)
            await me.send('audio', on=False)
            await me.send('prepare', mode='race')
            await asyncio.sleep(0.3)
            await me.until('ready for the race again', 'idle', timeout=25)
        for page in (me, guest):
            await page.ws.close()
    print('ALL GOOD')


asyncio.run(main())
