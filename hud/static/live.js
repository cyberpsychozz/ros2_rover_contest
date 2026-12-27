'use strict';
// Shared by the viewer page (app.js) and the driving page (drive.js): connection, pictures, small helpers.
// Text from the robot is only ever put on a page with textContent, never as HTML.

const SIGNAL_S = 1.5;     // no state for this long = NO SIGNAL
const TOPIC_OLD_S = 1.5;  // one topic silent for this long = its values turn red
const $ = (id) => document.getElementById(id);
const clock = () => performance.now() / 1000;
const data = (s, topic) => (s && s[topic] && s[topic].data) || {};
const fresh = (s, topic) => Boolean(s && s[topic] && s[topic].age_s < TOPIC_OLD_S);
const isNumber = (v) => typeof v === 'number' && Number.isFinite(v);
const clamp = (v, low, high) => Math.max(low, Math.min(high, v));

function toOdom([x, y, degrees], [forward, left]) {
  const a = degrees * Math.PI / 180;
  return [x + forward * Math.cos(a) - left * Math.sin(a), y + forward * Math.sin(a) + left * Math.cos(a)];
}

// The only transform on the map: one fixed shift and rotation, from the start alignment.
function toTrack(align, [x, y]) {
  const a = (align.track[2] - align.odom[2]) * Math.PI / 180;
  const dx = x - align.odom[0], dy = y - align.odom[1];
  return [align.track[0] + dx * Math.cos(a) - dy * Math.sin(a), align.track[1] + dx * Math.sin(a) + dy * Math.cos(a)];
}

// ---------- connection ----------
class Live {
  constructor(onText, cameras) {
    Object.assign(this, { onText, cameras, ws: null, opened: 0, lastMessage: -1e9, fastest: null, relay: null, relayAt: 0 });
  }

  connect() {
    const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws');
    ws.binaryType = 'arraybuffer';
    this.ws = ws;
    this.opened = clock();
    this.fastest = null;
    ws.onopen = () => { if (ws === this.ws) this.cameras.reconnected(); };
    ws.onmessage = (event) => {
      if (ws !== this.ws) return;
      this.lastMessage = clock();
      if (typeof event.data !== 'string') { this.cameras.packet(event.data); return; }
      const message = JSON.parse(event.data);
      if (message.type === 'relay') { this.lag(message.relay_clock); this.relay = message; this.relayAt = clock(); }
      this.onText(message);
    };
  }

  check() {
    // Reconnect when the socket closed, or is "open" but silent (Wi-Fi gone, no close message).
    // The relay sends at least one message every 0.5 s.
    const tried = clock() - this.opened, silent = clock() - this.lastMessage;
    if ((this.ws.readyState >= WebSocket.CLOSING && tried > 1) || (tried > 4 && silent > 3)) {
      this.ws.close();
      this.connect();
    }
  }

  up() { return this.ws.readyState === WebSocket.OPEN && clock() - this.lastMessage < SIGNAL_S; }

  // Extra delay between relay and page. The fastest message of this connection counts as zero.
  lag(relayClock) {
    const offset = clock() - relayClock;
    this.fastest = this.fastest === null ? offset : Math.min(this.fastest, offset);
    return offset - this.fastest;
  }

  send(message) {
    // Never pile up old orders on a dead connection.
    if (this.ws.readyState !== WebSocket.OPEN || this.ws.bufferedAmount > 4000) return false;
    this.ws.send(JSON.stringify(message));
    return true;
  }
}

// ---------- pictures ----------
// Newest picture of both cameras. H.264 where the browser can decode it, otherwise JPEG.
class Cameras {
  constructor(net) {
    this.net = net;
    this.kinds = [];            // what the page shows: 'raw' and/or 'debug'
    this.h264 = null;           // null = the robot has not said yet
    this.broken = typeof VideoDecoder === 'undefined';
    this.asked = '';
    this.latest = {};           // kind -> {picture, time, n}
    this.decoders = {};
    this.count = 0;
  }

  show(kinds) { this.kinds = kinds; this.ask(); }

  robotVideo(status) {          // the "video" field of a state message
    const h264 = Boolean(status);
    if (h264 !== this.h264) { this.h264 = h264; this.ask(); }
  }

  reconnected() { this.asked = ''; this.ask(); }

  ask() {
    if (this.h264 === null) return;
    const streams = this.kinds.map((kind) => (this.h264 && !this.broken ? kind : kind + '_jpeg'));
    if (streams.join() !== this.asked && this.net.send({ cmd: 'watch', streams })) this.asked = streams.join();
  }

  packet(buffer) {
    const bytes = new Uint8Array(buffer), end = bytes.indexOf(10);
    const header = JSON.parse(new TextDecoder().decode(bytes.subarray(0, end)));
    const time = clock() - this.net.lag(header.relay_clock) - header.age_s;
    const body = bytes.subarray(end + 1);
    if (header.key === undefined) {
      createImageBitmap(new Blob([body], { type: 'image/jpeg' })).then((picture) => this.put(header.kind, picture, time), () => {});
    } else if (!this.broken) {
      this.decode(header, body, time);
    }
  }

  decode(header, body, time) {
    let d = this.decoders[header.kind];
    if (header.key && (!d || d.avcc !== header.avcc || d.decoder.state !== 'configured')) {
      if (d && d.decoder.state !== 'closed') d.decoder.close();
      d = { avcc: header.avcc, times: new Map(), n: 0, skip: false };
      this.decoders[header.kind] = d;
      d.decoder = new VideoDecoder({
        output: (frame) => {
          const taken = d.times.get(frame.timestamp);
          d.times.delete(frame.timestamp);
          this.put(header.kind, frame, taken);
        },
        error: () => { this.failed = (this.failed || 0) + 1; if (this.failed > 3) { this.broken = true; this.ask(); } },
      });
      try {
        d.decoder.configure({ codec: header.codec, codedWidth: header.w, codedHeight: header.h, optimizeForLatency: true,
          description: Uint8Array.from(atob(header.avcc), (c) => c.charCodeAt(0)) });
      } catch { this.broken = true; this.ask(); return; }
    }
    if (!d || d.decoder.state !== 'configured') return;
    if (d.decoder.decodeQueueSize > 8) d.skip = true;       // this phone is too slow: jump to the next keyframe
    if (header.key) d.skip = false;
    if (d.skip) return;
    d.n += 1;
    d.times.set(d.n, time);
    d.decoder.decode(new EncodedVideoChunk({ type: header.key ? 'key' : 'delta', timestamp: d.n, data: body }));
  }

  put(kind, picture, time) {
    const old = this.latest[kind];
    if (old) old.picture.close();       // frames are scarce, keep only one
    this.latest[kind] = { picture, time, n: ++this.count };
  }

  age(kind) { return this.latest[kind] ? clock() - this.latest[kind].time : Infinity; }

  forget() {
    for (const { picture } of Object.values(this.latest)) picture.close();
    this.latest = {};
  }

  // Paint the newest picture if this canvas does not show it yet.
  paint(canvas, kind) {
    const latest = this.latest[kind];
    if (!latest || canvas.shown === latest.n) return;
    canvas.shown = latest.n;
    const w = latest.picture.displayWidth || latest.picture.width, h = latest.picture.displayHeight || latest.picture.height;
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    canvas.getContext('2d').drawImage(latest.picture, 0, 0, w, h);
  }
}

// ---------- soundboard ----------
class Soundboard {
  constructor(box, net) { this.box = box; this.net = net; this.key = ''; }

  names(names) {
    if (names.join('\n') === this.key) return;
    this.key = names.join('\n');
    this.box.replaceChildren(...names.map((name, id) => {
      const button = document.createElement('button');
      button.type = 'button';
      button.textContent = name;
      button.style.setProperty('--hue', (id * 47) % 360);
      button.addEventListener('click', () => this.net.send({ cmd: 'sound', id }));
      return button;
    }));
    if (!names.length) this.box.textContent = 'No sounds on the robot yet.';
  }

  flash(id) {                   // somebody, somewhere, pressed it
    const button = this.box.children[id];
    if (!button) return;
    button.classList.remove('hit');
    void button.offsetWidth;    // restarts the animation
    button.classList.add('hit');
  }

  wait(seconds) {
    this.box.classList.add('waiting');
    clearTimeout(this.timer);
    this.timer = setTimeout(() => this.box.classList.remove('waiting'), Math.max(200, seconds * 1000));
  }
}
