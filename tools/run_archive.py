"""Give the recordings of record_run.py to a browser: a list, and one zip file per run. No ROS here.

live_view.py serves it:  http://<robot>:8080/runs   and   http://<robot>:8080/runs/latest.zip
When the rover programs are stopped:  python3 tools/run_archive.py   serves the same pages.

The zip is made while it is sent, so it needs no room on the robot's disk. While a run is being
recorded nothing is sent: packing and Wi-Fi traffic must not slow down the driving.
Nothing here can change or delete a recording.
"""
import argparse
import http.server
import json
import re
import shutil
import time
import zipfile
from html import escape
from pathlib import Path

RUN_NAME = re.compile(r'run_\d{8}_\d{6}(_\d+)?')
LIVE_S = 5.0            # the recorder writes every second; older than this = it does not write any more


class Recording(Exception):
    """A run is being recorded now."""


def read_meta(run):
    try:
        return json.loads((run / 'meta.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def list_runs(runs_dir):
    """All runs, the newest first."""
    if not runs_dir.is_dir():
        return []
    runs = [p for p in runs_dir.iterdir() if RUN_NAME.fullmatch(p.name) and p.is_dir()]
    return sorted(runs, key=lambda p: (p.name[:19], int(p.name[20:] or 1)), reverse=True)


def is_recording(runs_dir):
    """Is the newest run still being written? A run that was cut off by the battery is not."""
    for run in list_runs(runs_dir)[:1]:
        try:
            age = time.time() - (run / 'telemetry.jsonl').stat().st_mtime
        except OSError:
            return False
        return read_meta(run).get('ended_unix') is None and age < LIVE_S
    return False


def send_zip(run, out, stop=lambda: False):
    """Write the run as a zip into out, which only needs write(). stop() is asked before every file."""
    # A robot without internet can believe it is 1970, which zip cannot store: strict_timestamps=False.
    with zipfile.ZipFile(out, 'w', strict_timestamps=False) as archive:
        for path in sorted(p for p in run.rglob('*') if p.is_file()):
            if stop():
                raise Recording
            # Pictures are compressed already; squeezing them again only costs time.
            method = zipfile.ZIP_STORED if path.suffix == '.jpg' else zipfile.ZIP_DEFLATED
            archive.write(path, f'{run.name}/{path.relative_to(run)}', method, compresslevel=1)


def page(runs_dir):
    """The list of runs as HTML."""
    head = ('<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">'
            '<title>Runs</title><style>body{font:16px sans-serif;margin:2em;background:#111;color:#ddd}'
            'a{color:#6cf}td,th{padding:.3em 1em .3em 0;text-align:left}</style><h1>Runs</h1>')
    if is_recording(runs_dir):
        return head + '<p>A run is being recorded now. Reload this page when the robot has stopped.</p>'
    rows, total = [], 0
    for run in list_runs(runs_dir):
        meta = read_meta(run)
        size = sum(p.stat().st_size for p in run.rglob('*') if p.is_file())
        total += size
        ended, started = meta.get('ended_unix'), meta.get('started_unix')
        length = f'{ended - started:.0f} s' if ended and started else '?'
        cells = (length, f'{size / 1e6:.0f} MB', meta.get('options') or '', (meta.get('commit') or '')[:7]
                 + (' + local changes' if meta.get('dirty') else ''), meta.get('end_reason') or 'cut off')
        rows.append(f'<tr><td><a href="/runs/{run.name}.zip">{run.name}</a></td>'
                    + ''.join(f'<td>{escape(str(cell))}</td>' for cell in cells) + '</tr>')
    if not rows:
        return head + '<p>No runs yet. Every drive is recorded by itself.</p>'
    free = shutil.disk_usage(runs_dir).free
    return (head + '<p><a href="/runs/latest.zip"><b>Download the latest run</b></a></p>'
            '<table><tr><th>Run<th>Length<th>Size<th>Started with<th>Commit<th>Ended</tr>' + ''.join(rows)
            + f'</table><p>All runs: {total / 1e9:.1f} GB. Free on the robot: {free / 1e9:.1f} GB.</p>')


class _Chunks:
    """HTTP chunked transfer: the length is not known before, but a broken download is noticed."""
    def __init__(self, out):
        self.out = out

    def write(self, data):
        if len(data):
            self.out.write(b'%x\r\n' % len(data) + bytes(data) + b'\r\n')
        return len(data)

    def flush(self):
        self.out.flush()


def handle(request, runs_dir):
    """Answer GET /runs... request is the BaseHTTPRequestHandler."""
    runs_dir = Path(runs_dir)
    name = request.path.split('?')[0].removeprefix('/runs').strip('/')
    if not name:
        body = page(runs_dir).encode('utf-8')
        request.send_response(200)
        request.send_header('Content-Type', 'text/html; charset=utf-8')
        request.send_header('Content-Length', str(len(body)))
        request.end_headers()
        request.wfile.write(body)
        return
    if is_recording(runs_dir):
        request.send_error(409, 'A run is being recorded now, try again when the robot has stopped')
        return
    # Compared with the list, so no path outside of the folder can be asked for.
    runs = list_runs(runs_dir)
    run = next((r for r in runs if name in (f'{r.name}.zip', 'latest.zip')), None)
    if run is None:
        request.send_error(404, 'No such run')
        return
    request.protocol_version = 'HTTP/1.1'       # chunks do not exist in 1.0
    request.close_connection = True
    request.send_response(200)
    request.send_header('Content-Type', 'application/zip')
    request.send_header('Content-Disposition', f'attachment; filename="{run.name}.zip"')
    request.send_header('Transfer-Encoding', 'chunked')
    request.send_header('Connection', 'close')
    request.end_headers()
    checked = time.monotonic()

    def driving():
        nonlocal checked
        if time.monotonic() - checked < 1.0:
            return False
        checked = time.monotonic()
        return is_recording(runs_dir)

    try:
        send_zip(run, _Chunks(request.wfile), driving)
        request.wfile.write(b'0\r\n\r\n')
    except (OSError, Recording):
        pass        # the last chunk is missing, so the browser reports a failed download


def make_handler(runs_dir):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, _fmt, *_args):
            return

        def do_GET(self):
            if self.path == '/runs' or self.path.startswith('/runs/'):
                handle(self, runs_dir)
            else:
                self.send_response(302)
                self.send_header('Location', '/runs')
                self.end_headers()

    return Handler


def main():
    parser = argparse.ArgumentParser(description='Offer the recorded runs for download, without ROS')
    parser.add_argument('runs_dir', nargs='?', default='~/runs')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = http.server.ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(Path(args.runs_dir).expanduser()))
    print(f'Open http://<robot>:{args.port}/runs in a browser. Ctrl-C to stop', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
