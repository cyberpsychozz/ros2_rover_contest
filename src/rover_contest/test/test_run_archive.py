"""Downloading recordings: a real web server and real zip files in a temporary folder."""
import importlib.util
import io
import json
import os
import re
import threading
import urllib.error
import urllib.request
import zipfile
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / 'tools/run_archive.py'
spec = importlib.util.spec_from_file_location('run_archive', SCRIPT)
archive = importlib.util.module_from_spec(spec)
spec.loader.exec_module(archive)

PICTURE = os.urandom(300_000)


def make_run(runs, name, ended=1.7e9 + 100, age=60.0):
    run = runs / name
    (run / 'raw').mkdir(parents=True)
    (run / 'raw/00000.jpg').write_bytes(PICTURE)
    (run / 'telemetry.jsonl').write_text('{"t": 0.0}\n' * 1000)
    (run / 'meta.json').write_text(json.dumps({
        'run': name, 'started_unix': 1.7e9, 'ended_unix': ended, 'commit': 'abcdef1234', 'options': '--race <b>'}))
    stamp = archive.time.time() - age
    os.utime(run / 'telemetry.jsonl', (stamp, stamp))
    return run


@pytest.fixture
def site(tmp_path):
    runs = tmp_path / 'runs'
    runs.mkdir()
    server = ThreadingHTTPServer(('127.0.0.1', 0), archive.make_handler(runs))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def get(path):
        with urllib.request.urlopen(f'http://127.0.0.1:{server.server_port}{path}', timeout=10) as reply:
            return reply.headers, reply.read()
    get.runs = runs
    yield get
    server.shutdown()
    server.server_close()


def refused(get, path):
    with pytest.raises(urllib.error.HTTPError) as error:
        get(path)
    return error.value.code


def test_latest_run_arrives_complete(site):
    make_run(site.runs, 'run_20261228_120000')
    make_run(site.runs, 'run_20261228_120000_2')
    run = make_run(site.runs, 'run_20261228_120000_10')
    headers, body = site('/runs/latest.zip')
    assert headers['Content-Disposition'] == 'attachment; filename="run_20261228_120000_10.zip"'
    with zipfile.ZipFile(io.BytesIO(body)) as content:
        assert content.testzip() is None
        assert sorted(content.namelist()) == [f'{run.name}/{name}' for name in
                                              ('meta.json', 'raw/00000.jpg', 'telemetry.jsonl')]
        assert content.read(f'{run.name}/raw/00000.jpg') == PICTURE
    assert len(body) < len(PICTURE) + 5000                # the text files are compressed
    assert sorted(p.name for p in site.runs.iterdir()) == [
        'run_20261228_120000', 'run_20261228_120000_10', 'run_20261228_120000_2']      # nothing left behind


def test_list_links_every_run(site):
    assert b'No runs yet' in site('/runs')[1]
    for name in ('run_20261227_100000', 'run_20261228_120000'):
        make_run(site.runs, name)
    text = site('/runs')[1].decode()
    links = re.findall(r'href="([^"]+)"', text)
    assert links == ['/runs/latest.zip', '/runs/run_20261228_120000.zip', '/runs/run_20261227_100000.zip']
    assert '100 s' in text and 'abcdef1' in text and '&lt;b&gt;' in text and '<b>&' not in text
    for link in links:
        assert zipfile.is_zipfile(io.BytesIO(site(link)[1]))
    assert site('/')[1].decode() == text                  # any other address leads to the list


def test_nothing_is_sent_while_a_run_is_recorded(site):
    make_run(site.runs, 'run_20261227_100000')
    now = make_run(site.runs, 'run_20261228_120000', ended=None, age=1.0)
    assert b'being recorded' in site('/runs')[1]
    assert refused(site, '/runs/latest.zip') == refused(site, '/runs/run_20261227_100000.zip') == 409
    old = archive.time.time() - 60                        # the battery was pulled: the run never got an end
    os.utime(now / 'telemetry.jsonl', (old, old))
    assert zipfile.is_zipfile(io.BytesIO(site('/runs/latest.zip')[1])) and b'cut off' in site('/runs')[1]


def test_download_stops_when_the_robot_starts_driving(site):
    run = make_run(site.runs, 'run_20261228_120000')
    with pytest.raises(archive.Recording):
        archive.send_zip(run, io.BytesIO(), stop=lambda: True)


def test_only_runs_can_be_downloaded(site):
    make_run(site.runs, 'run_20261228_120000')
    (site.runs.parent / 'secret.zip').write_text('x')
    (site.runs / 'other').mkdir()
    for path in ('/runs/../secret.zip', '/runs/%2e%2e/secret.zip', '/runs/other.zip', '/runs/run_20261228_120001.zip',
                 '/runs/run_20261228_120000/meta.json'):
        assert refused(site, path) == 404


def test_robot_that_believes_it_is_1970(site):
    run = make_run(site.runs, 'run_19700101_000100')
    for path in run.rglob('*.json*'):
        os.utime(path, (60, 60))
    assert zipfile.is_zipfile(io.BytesIO(site('/runs/latest.zip')[1]))
