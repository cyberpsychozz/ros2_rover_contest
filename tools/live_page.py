"""Web side of live_view.py: always the newest picture, and how old it is. No ROS here.

The page asks for one picture, shows it, and only then asks for the next. So at most one picture is
on its way to each browser: a slow connection skips pictures, it cannot fall behind.

A picture is unpacked, drawn and compressed only if a browser is waiting for it, at most
live_view_fps times a second, and once for all browsers together.

How the age is measured, without comparing the clocks of robot and laptop:
  robot:   now - time stamp of the camera picture, both from the robot's clock     (X-Age-Ms)
  browser: time from asking to showing, minus the time the robot let it wait       (X-Held-Ms)
The sum also contains the way of the request to the robot, so it is never better than the truth.
"""
import http.server
import threading
import time
from dataclasses import dataclass, fields, replace
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import cv2 as cv
import yaml

import run_archive

VIEWS = ('camera', 'lines')
WAIT_S = 1.0            # no new picture for this long: tell the page so, it asks again


@dataclass(frozen=True)
class ViewConfig:
    """The values used on the robot are in config/settings.yaml, where each one is explained."""
    live_view_fps: float = 10.0
    live_view_jpeg_quality: int = 70
    live_view_idle_s: float = 3.0


def read_config(path: Path, given=()) -> ViewConfig:
    """Block live_view of the settings file. given: name:=value arguments, they win over the file."""
    content = yaml.safe_load(path.read_text(encoding='utf-8'))
    values = dict(content.get('live_view', {}).get('ros__parameters', {}))
    values.update((name, yaml.safe_load(value)) for name, _, value in (arg.partition(':=') for arg in given))
    known = {field.name: field.type for field in fields(ViewConfig)}
    return replace(ViewConfig(), **{name: known[name](value) for name, value in values.items() if name in known})


@dataclass(frozen=True)
class Shot:
    number: int
    jpeg: bytes
    taken: float        # when the camera took it, on this computer's time.time()


class Pictures:
    """Holds only the newest picture of each view. render(view, data) -> (BGR picture, time taken)."""

    def __init__(self, render, config: ViewConfig = ViewConfig()) -> None:
        self.render = render
        self.config = config
        self.changed = threading.Condition()
        self.count = 0
        self.newest: dict[str, tuple[int, object]] = {}
        self.shots: dict[str, Shot] = {}
        self.busy: set[str] = set()                 # views that some thread is compressing right now
        self.not_before: dict[str, float] = {}      # for live_view_fps
        self.asked: dict[str, float] = {}

    def put(self, view: str, data) -> None:
        """Called for every picture from ROS. Must stay cheap: only replaces the older one."""
        with self.changed:
            self.count += 1
            self.newest[view] = (self.count, data)
            self.changed.notify_all()

    def watched(self, view: str) -> bool:
        """Has a browser asked for this view lately?"""
        asked = self.asked.get(view)
        return asked is not None and time.monotonic() - asked < self.config.live_view_idle_s

    def forget(self, view: str) -> None:
        """Nobody is watching: do not greet the next browser with an old picture."""
        with self.changed:
            self.newest.pop(view, None)
            self.shots.pop(view, None)

    def get(self, view: str, after: int = 0, wait_s: float = WAIT_S) -> Shot | None:
        """The newest picture with a number above `after`, or None if none came in time."""
        end = time.monotonic() + wait_s
        with self.changed:
            if after > self.count:      # the page is older than this program
                after = 0
            while True:
                now = time.monotonic()
                self.asked[view] = now
                shot = self.shots.get(view)
                newer = view in self.newest and self.newest[view][0] > (shot.number if shot else 0)
                early = self.not_before.get(view, 0.0) - now
                # A finished picture is good only while no newer one may be made, else it could be seconds old.
                if shot and shot.number > after and (early > 0 or not newer):
                    return shot
                pause = end - now
                if newer and view not in self.busy:
                    if early <= 0:
                        break
                    pause = min(pause, early)
                if now >= end:
                    return None
                self.changed.wait(pause)
            number, data = self.newest[view]
            self.busy.add(view)
            self.not_before[view] = now + 1.0 / max(0.1, self.config.live_view_fps)
        shot = None
        try:
            picture, taken = self.render(view, data)
            ok, jpeg = cv.imencode('.jpg', picture, [cv.IMWRITE_JPEG_QUALITY, self.config.live_view_jpeg_quality])
            if ok:
                shot = Shot(number, jpeg.tobytes(), taken)
        finally:
            with self.changed:
                self.busy.discard(view)
                if shot:
                    self.shots[view] = shot
                self.changed.notify_all()
        return shot


PAGE = '''<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width"><title>Rover Live View</title><style>
body{margin:0;background:#111;color:#ddd;font:16px sans-serif;height:100vh;display:flex;flex-direction:column}
header{display:flex;gap:16px;padding:8px 12px;align-items:center;flex-wrap:wrap}
button{font:inherit;background:#222;color:#ddd;border:1px solid #444;padding:4px 12px}
button.on{background:#06c;color:#fff}a{color:#6cf;margin-left:auto}#age{font-variant-numeric:tabular-nums}
#age.old{color:#ff6b61}canvas{flex:1;min-height:0;width:100%;object-fit:contain}</style></head><body>
<header><button data-view="camera">Camera</button><button data-view="lines">Detected lines (slower)</button>
<span id="age">connecting</span><a href="/runs">Runs</a></header><canvas width="1120" height="480"></canvas><script>
const canvas = document.querySelector('canvas'), pen = canvas.getContext('2d'), label = document.getElementById('age');
let view = 'camera', number = 0, last = null, history = [], problem = '';
const now = () => performance.now(), age = () => last.age + now() - last.at;
function choose(name) {
  if (name !== view) { view = name; number = 0; last = null; history = []; }
  for (const b of document.querySelectorAll('button')) b.className = b.dataset.view === name ? 'on' : '';
}
for (const b of document.querySelectorAll('button')) b.onclick = () => choose(b.dataset.view);
choose(view);
async function loop() {
  for (;;) {
    if (document.hidden) { last = null; history = []; await new Promise(r => setTimeout(r, 300)); continue; }
    const asked = now(), wanted = view;
    try {
      const reply = await fetch(`/frame?view=${wanted}&after=${number}`,
                                {cache: 'no-store', signal: AbortSignal.timeout(4000)});
      problem = reply.status === 200 ? '' : 'no new picture from the robot';
      if (reply.status === 204) continue;
      if (!reply.ok) throw new Error(reply.status);
      const picture = await createImageBitmap(await reply.blob());
      if (wanted !== view) continue;
      canvas.width = picture.width; canvas.height = picture.height;
      pen.drawImage(picture, 0, 0); picture.close();
      const held = +reply.headers.get('X-Held-Ms'), t = now();
      const replaced = last ? age() : null;       // how old the previous picture was when it went away
      number = +reply.headers.get('X-Number');
      last = {age: +reply.headers.get('X-Age-Ms') + Math.max(0, t - asked - held), at: t};
      history.push({t, fresh: last.age, replaced});
      history = history.filter(h => t - h.t < 10000);
    } catch (error) { problem = 'no connection'; await new Promise(r => setTimeout(r, 300)); }
  }
}
setInterval(() => {
  if (!last) { label.textContent = problem || 'waiting for a picture'; label.className = ''; return; }
  const seconds = Math.max(1, (now() - history[0].t) / 1000);
  const worst = Math.max(age(), ...history.map(h => Math.max(h.fresh, h.replaced || 0)));
  label.textContent = `picture age ${(age() / 1000).toFixed(2)} s | worst in 10 s: ${(worst / 1000).toFixed(2)} s | `
    + `${((history.length - 1) / seconds).toFixed(1)} pictures/s ${problem && '| ' + problem}`;
  label.className = age() > 1000 ? 'old' : '';
}, 200);
loop();
</script></body></html>'''


def make_handler(pictures: Pictures, runs_dir: Path):
    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'       # keeps the connection, so not every picture opens a new one
        disable_nagle_algorithm = True      # send the end of a picture at once
        timeout = 30

        def log_message(self, _fmt, *_args):
            return

        def answer(self, kind: str, body: bytes, code: int = 200, headers=()) -> None:
            self.send_response(code)
            if body:
                self.send_header('Content-Type', kind)
            if code != 204:
                self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            for name, value in headers:
                self.send_header(name, str(value))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            asked = time.monotonic()
            url = urlsplit(self.path)
            query = parse_qs(url.query)
            try:
                if url.path == '/runs' or url.path.startswith('/runs/'):
                    self.close_connection = True
                    run_archive.handle(self, runs_dir)
                elif url.path in ('/', '/index.html'):
                    self.answer('text/html; charset=utf-8', PAGE.encode())
                elif url.path in ('/frame', '/snapshot'):
                    view = query.get('view', ['camera'])[0]
                    after = query.get('after', ['0'])[0]
                    if view not in VIEWS or not after.isdecimal():
                        self.send_error(400)
                        return
                    # The first picture after a pause needs a moment: live_view.py has to subscribe first.
                    shot = pictures.get(view, int(after), WAIT_S if url.path == '/frame' else 3.0)
                    if shot is None:
                        self.answer('', b'', 204)
                        return
                    self.answer('image/jpeg', shot.jpeg, headers=(
                        ('X-Number', shot.number),
                        ('X-Age-Ms', round((time.time() - shot.taken) * 1000)),
                        ('X-Held-Ms', round((time.monotonic() - asked) * 1000))))
                else:
                    self.send_error(404)
            except (ConnectionError, TimeoutError):
                self.close_connection = True

    return Handler


def serve(pictures: Pictures, runs_dir: Path, host: str, port: int) -> http.server.ThreadingHTTPServer:
    server = http.server.ThreadingHTTPServer((host, port), make_handler(pictures, runs_dir))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server
