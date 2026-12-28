"""The live view must show the newest picture, drop old ones, and rest while nobody watches. No ROS."""
import http.client
import importlib.util
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[3] / 'tools'


def load(name):
    sys.path.insert(0, str(TOOLS))
    try:
        spec = importlib.util.spec_from_file_location(f'{name}_under_test', TOOLS / f'{name}.py')
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(TOOLS))


page, check = load('live_page'), load('view_check')


def picture(value=0):
    return np.full((48, 64, 3), value, np.uint8)


def make(render=None, **config):
    config = {'live_view_fps': 1000.0, **config}
    return page.Pictures(render or (lambda _view, data: (picture(), data)), page.ViewConfig(**config))


@pytest.fixture
def web(tmp_path):
    servers = []

    def start(pictures):
        servers.append(page.serve(pictures, tmp_path, '127.0.0.1', 0))
        return http.client.HTTPConnection('127.0.0.1', servers[-1].server_port, timeout=5)
    yield start
    for server in servers:
        server.shutdown()
        server.server_close()


def ask(connection, path):
    connection.request('GET', path)
    reply = connection.getresponse()
    return reply, reply.read()


def test_only_the_newest_picture_is_rendered():
    seen = []
    pictures = make(lambda _view, data: (seen.append(data), (picture(), 0.0))[1])
    for n in range(50):
        pictures.put('camera', n)
    assert pictures.get('camera').number == 50 and seen == [49]


def test_a_shown_picture_is_not_sent_again():
    pictures = make()
    pictures.put('camera', 0.0)
    shot = pictures.get('camera')
    assert pictures.get('camera', shot.number, wait_s=0.05) is None
    threading.Timer(0.05, pictures.put, ('camera', 0.0)).start()
    assert pictures.get('camera', shot.number, wait_s=2.0).number > shot.number


def test_next_browser_does_not_get_a_leftover_picture():
    pictures = make(live_view_fps=50.0)
    pictures.put('camera', 1.0)
    assert pictures.get('camera').taken == 1.0
    time.sleep(0.05)
    pictures.put('camera', 2.0)
    assert pictures.get('camera').taken == 2.0


def test_two_browsers_share_one_compressed_picture():
    count = []

    def render(_view, data):
        count.append(1)
        time.sleep(0.05)
        return picture(), data
    pictures = make(render)
    pictures.put('camera', 0.0)
    threads = [threading.Thread(target=pictures.get, args=('camera',)) for _ in range(5)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert len(count) == 1


def test_frame_rate_is_limited():
    pictures = make(live_view_fps=20.0)
    end, last, shown = time.monotonic() + 0.5, 0, 0
    while time.monotonic() < end:
        pictures.put('camera', 0.0)
        shot = pictures.get('camera', last, wait_s=0.005)
        if shot:
            last, shown = shot.number, shown + 1
    assert 5 <= shown <= 11


def test_receiving_never_waits_for_a_slow_browser():
    pictures = make(lambda _view, data: (time.sleep(0.5), (picture(), data))[1])
    pictures.put('camera', 0.0)
    thread = threading.Thread(target=pictures.get, args=('camera',))
    thread.start()
    time.sleep(0.1)
    started = time.monotonic()
    for _ in range(100):
        pictures.put('camera', 0.0)
    assert time.monotonic() - started < 0.2
    thread.join()


def test_nobody_watching_is_noticed():
    pictures = make(live_view_idle_s=0.1)
    assert not pictures.watched('camera')
    pictures.get('camera', wait_s=0.0)
    assert pictures.watched('camera') and not pictures.watched('lines')
    time.sleep(0.15)
    assert not pictures.watched('camera')
    pictures.put('camera', 0.0)
    pictures.get('camera')
    pictures.forget('camera')
    assert pictures.get('camera', wait_s=0.0) is None


def test_a_broken_picture_does_not_block_the_next():
    def render(_view, data):
        if data is None:
            raise ValueError('broken')
        return picture(), data
    pictures = make(render)
    pictures.put('camera', None)
    with pytest.raises(ValueError):
        pictures.get('camera')
    pictures.put('camera', 0.0)
    assert pictures.get('camera') is not None


def test_page_restarted_program_and_bad_requests(web):
    pictures = make()
    connection = web(pictures)
    assert b'<canvas' in ask(connection, '/')[1]
    pictures.put('camera', time.time() - 0.5)
    reply, body = ask(connection, '/frame?view=camera&after=99999')     # number from before a restart
    assert reply.status == 200 and body.startswith(b'\xff\xd8')
    assert 450 <= int(reply.headers['X-Age-Ms']) <= 2000
    assert ask(connection, '/frame?view=other')[0].status == 400
    assert ask(connection, '/frame?after=-1')[0].status == 400
    assert ask(connection, '/nothing')[0].status == 404
    assert b'Runs' in ask(connection, '/runs')[1]


def test_view_check_measures_the_new_page(web):
    pictures = make()
    connection = web(pictures)
    stop = threading.Event()

    def camera():
        while not stop.wait(0.05):
            pictures.put('camera', time.time() - 0.2)       # every picture is 0.2 s old on arrival
    threading.Thread(target=camera, daemon=True).start()
    times, ages, size, name = check.watch(f'http://127.0.0.1:{connection.port}', 1.0)
    stop.set()
    assert 'new page' in name and 10 <= len(times) <= 21 and size > 0
    assert 0.2 <= sorted(ages)[len(ages) // 2] < 0.3


def test_view_check_counts_only_new_pictures_of_the_old_page():
    class Old(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def do_GET(self):
            if self.path != '/stream.mjpg':
                self.send_error(404)
                return
            self.send_response(200)
            self.end_headers()
            try:
                for n in range(1000):       # the camera part changes with every 5th picture only
                    image = np.hstack((np.full((480, 640, 3), 40 * (n // 5 % 5), np.uint8),
                                       np.full((480, 480, 3), 9 * (n % 20), np.uint8)))
                    data = cv2.imencode('.jpg', image)[1].tobytes()
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                    time.sleep(0.02)
            except OSError:
                pass
    server = ThreadingHTTPServer(('127.0.0.1', 0), Old)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    times, ages, _size, name = check.watch(f'http://127.0.0.1:{server.server_port}', 1.0)
    server.shutdown()
    server.server_close()
    assert 'old page' in name and ages == [] and 4 <= len(times) <= 11


def test_settings_file_matches_the_code():
    import yaml
    path = TOOLS.parent / 'src/rover_contest/config/settings.yaml'
    names = set(yaml.safe_load(path.read_text(encoding='utf-8'))['live_view']['ros__parameters'])
    assert names == set(vars(page.ViewConfig()))
    assert page.read_config(path, ['live_view_fps:=4']).live_view_fps == 4.0
