'use strict';
// The utility page: every value the robot sends, graphs, map, lidar and the lane picture. Everybody with the passcode
// can look. Only the owner gets the buttons, and the relay ignores orders from everybody else anyway.
// Connection, pictures and helpers: live.js

const SEND_EVERY_MS = 66;     // drive orders, 15 a second
const POWER = 0.5;            // how far a held arrow button "pushes the slider"
const GAP_S = 1;              // states missing for longer than this = a gap in the lines
const SPAN_S = 30;            // graphs
const ROAD_M = 0.4;           // drawn width of the road
const BLUE = '#3987e5', ORANGE = '#d95926';
const FONT = '10px ui-monospace, "SF Mono", Menlo, Consolas, monospace';
const ui = $('ui');
const cameras = new Cameras(null);
const net = new Live(onText, cameras);
cameras.net = net;
let hello = null, state = null, stateTime = null, sounds = [], said = '', saidAt = -1e9;
let run = newRun(), seen = null, road = null;

function newRun() { return { attempt: null, trail: [], points: [], last: null }; }
function el(tag, text = '') { const e = document.createElement(tag); e.textContent = text; return e; }

// ---------- upright, or turned for a phone held sideways with rotation lock on ----------
let turn = Number(localStorage.getItem('utilTurn')) || 0;
function layout() {
  const { clientWidth: w, clientHeight: h } = document.documentElement, angle = w < h ? turn : 0;   // innerWidth grows with the content on phones
  Object.assign(ui.style, { width: (angle ? h : w) + 'px', height: (angle ? w : h) + 'px',
    transform: angle === 90 ? `translateX(${w}px) rotate(90deg)` : angle === -90 ? `translateY(${h}px) rotate(-90deg)` : '' });
  ui.classList.toggle('turned', angle !== 0);
  ui.classList.toggle('wide', (angle ? h : w) > 640);
  ui.classList.toggle('big', w > 1000 && h > 640);
  $('turn').hidden = w >= h;
  draw();
}
$('turn').addEventListener('click', () => { turn = turn === 0 ? 90 : turn === 90 ? -90 : 0; localStorage.setItem('utilTurn', turn); layout(); });

// Tap a title to see that panel alone, tap again to go back.
const panels = [...document.querySelectorAll('.panel')];
function only(panel) {
  for (const p of panels) { p.classList.toggle('shown', p === panel); p.firstElementChild.setAttribute('aria-expanded', String(p === panel)); }
  $('panels').classList.toggle('one', Boolean(panel));
  draw();
}
for (const p of panels) p.firstElementChild.addEventListener('click', () => only(p.classList.contains('shown') ? null : p));
window.addEventListener('keydown', (e) => { if (e.key === 'Escape') only(null); });
function side(id, text, old) {
  const bar = $(id).firstElementChild, span = bar.lastElementChild;
  if (span.textContent !== text) span.textContent = text;
  bar.classList.toggle('old', Boolean(old));
}

// ---------- log ----------
const lines = [];
function log(text) {
  lines.unshift(`${new Date().toTimeString().slice(0, 8)} ${text}`);
  lines.length = Math.min(lines.length, 200);
  $('log').replaceChildren(...lines.slice(0, 4).map((line) => el('li', line)));
}

// ---------- messages ----------
function onText(message) {
  if (message.type === 'hello') {
    if (!hello || hello.session !== message.session) { run = newRun(); state = null; stateTime = null; seen = null; cameras.forget(); }
    hello = message;
    road = buildRoad(message.track);
  } else if (message.type === 'history') {
    // Past states fill the trail and the graphs, but they are not a live signal.
    for (const old of message.states) if (!run.last || old.attempt !== run.attempt || old.t > run.last.t) ingest(old, null);
  } else if (message.type === 'state') {
    const delay = net.lag(message.relay_clock) + message.delay_s;
    stateTime = clock() - delay;
    cameras.robotVideo(message.video);
    state = message;
    ingest(message, delay);
    changes(message);
    table();
    draw();
  } else if (message.type === 'relay') owner(Boolean(message.owner));
  else if (message.type === 'sounds') sounds = message.names;
  else if (message.type === 'played') log('sound: ' + (sounds[message.id] ?? message.id));
  else if (message.type === 'note') say(message.text);
}
function say(text) { said = text; saidAt = clock(); log(text); }

function ingest(s, delay) {
  if (run.attempt !== s.attempt) { run = newRun(); run.attempt = s.attempt; }
  const odom = data(s, 'odom'), last = run.trail[run.trail.length - 1];
  if (isNumber(odom.x) && isNumber(odom.y) && fresh(s, 'odom') && (!last || last[0] !== odom.x || last[1] !== odom.y)) {
    run.trail.push([odom.x, odom.y, Boolean(run.last && s.t - run.last.t > GAP_S)]);     // true = nothing known before this point
  }
  run.points.push({ t: s.t, v: GRAPHS.map((graph) => graph.get(s, delay).map((v) => (isNumber(v) ? v : null))) });
  while (run.points[0].t < s.t - SPAN_S) run.points.shift();
  run.last = s;
}

// Everything that changed since the last state goes into the log.
let robotLogAt = 0;
function changes(s) {
  const c = s.control || {}, lane = data(s, 'lane');
  const now = { state: c.state, note: c.note, attempt: s.attempt, problems: show(data(s, 'mavlink').problems) };
  if (c.state !== 'manual') for (const key of ['checkpoint', 'checkpoint_fault', 'reason', 'light', 'gate', 'blocks_passed', 'parking']) now[key] = lane[key];
  for (const [key, value] of Object.entries(now)) {
    if (seen && key in seen && seen[key] !== value && value !== undefined) log(`${key}: ${show(seen[key])} -> ${show(value)}`);
  }
  seen = { ...seen, ...now };
  for (const entry of s.logs || []) if (entry.time > robotLogAt) { robotLogAt = entry.time; log(`${entry.level} ${entry.node}: ${entry.text}`); }
}

// ---------- table ----------
const UNITS = { x: 'm', y: 'm', yaw_deg: '°', v: 'm/s', w: 'rad/s', kbit: 'kbit/s', width: 'px', center_x: 'px', horizon: 'px' };
const DECIMALS = { m: 3, 'm/s': 3, 'rad/s': 3, s: 3, '°': 1 };    // always the same length, so the numbers stand still
const BAD = ['hb_ok', 'odom_ok', 'armed', 'valid', 'robot_connected', 'commands'];     // red when false
const unit = (key) => UNITS[key] ?? (/_s$/.test(key) ? 's' : /_m$/.test(key) ? 'm' : '');
function show(v) {
  if (v === null || v === undefined || v === '') return '-';
  if (typeof v === 'number') return Number.isInteger(v) ? String(v) : v.toFixed(Math.abs(v) >= 100 ? 1 : 3);
  if (typeof v === 'boolean') return v ? 'yes' : 'NO';
  if (Array.isArray(v)) return v.length ? v.map(show).join(' ') : 'none';
  return typeof v === 'object' ? JSON.stringify(v) : String(v);
}
function nearest(low, high) {      // metres to the closest lidar point between two angles; 0 = ahead, left = positive
  let best = Infinity;
  for (const [forward, left] of (state && state.scan && state.scan.pts) || []) {
    const a = Math.atan2(left, forward) * 180 / Math.PI;
    if (low <= high ? a >= low && a <= high : a >= low || a <= high) best = Math.min(best, Math.hypot(forward, left));
  }
  return best < Infinity ? best : null;
}
const GROUPS = [
  ['control', 'control', () => state.control],
  ['run', 'run', () => ({ source: hello && hello.source, attempt: state.attempt, ...state.meta, zeroed_by: state.align && state.align.taken_at, robot_time: new Date(state.robot_time * 1000).toTimeString().slice(0, 8) })],
  ['odom', '/odom'], ['cmd', '/cmd_vel'], ['mavlink', '/mavlink/status'],
  ['scan', '/scan', () => state.scan && { n: state.scan.n, points: state.scan.pts.length, front_m: nearest(-20, 20), left_m: nearest(60, 120), right_m: nearest(-120, -60), back_m: nearest(160, -160) }],
  ['link', 'link', () => { const { robot_connected, commands, owner: mine, driver, viewers, last_heard_s } = net.relay || {}; return { robot_connected, commands, owner: mine, driver, viewers, seq: state.seq, delay_s: state.delay_s, round_trip_s: state.round_trip_s, last_heard_s }; }],
  ['lane', '/lane/status'],
  ['video', 'video', () => ({ ...state.video, shown: kind, age_s: cameras.age(kind) < 1e6 ? cameras.age(kind) : null })],
  ['sound', 'sound', () => state.sound],
];
const boxes = {}, cells = {};
function row(group, key, value) {
  if (value && typeof value === 'object' && !Array.isArray(value)) {
    for (const [k, v] of Object.entries(value)) row(group, key === 'ages_s' ? `ages.${k}_s` : `${key}.${k}`, v);
    return;
  }
  const id = group + '.' + key;
  let cell = cells[id];
  if (!cell) { const p = el('p'), b = el('b'); p.append(el('span', key), b); boxes[group].box.append(p); cell = cells[id] = { p, b }; }
  const u = unit(key), n = typeof value === 'number';
  const text = (n && u in DECIMALS ? value.toFixed(DECIMALS[u]).replace(/^-(0\.?0*)$/, '$1') : show(value)) + (n && u ? (u === '°' ? '' : ' ') + u : '');
  if (cell.text !== text) cell.b.textContent = cell.b.title = cell.text = text;
  const wrong = (value === false && BAD.includes(key)) || ((key === 'problems' || key === 'missing') && value && value.length) || (key === 'checkpoint_fault' && value);
  cell.p.className = wrong ? 'bad' : key === 'enabled' && value ? 'good' : '';
}
function table() {
  for (const [group, title, get] of GROUPS) {
    if (!boxes[group]) {
      const h = el('h2'), age = el('span'), box = el('div');
      h.append(el('span', title), age); box.append(h); $('columns').append(box); boxes[group] = { box, h, age };
    }
    const part = get ? get() : state[group] && state[group].data;
    boxes[group].empty = !part;
    for (const [key, value] of Object.entries(part || {})) row(group, key, value);
  }
  side('p-data', `${Object.keys(cells).length} values`);
}
function ages(late) {             // `late`: how old the newest state itself is
  for (const [group, , get] of GROUPS) {
    const box = boxes[group];
    if (!box) continue;
    const part = state && state[group], timed = (!get || group === 'scan') && part;
    const age = timed ? part.age_s + late : 0;
    box.age.textContent = box.empty ? 'no data' : timed ? (age < 100 ? age.toFixed(2) : Math.round(age)) + ' s ago' : '';
    box.h.className = age > TOPIC_OLD_S || (box.empty && !get) ? 'old' : '';
  }
}

// ---------- drawing ----------
function paper(id) {               // sharp on every screen; null = hidden
  const c = $(id), ratio = Math.min(window.devicePixelRatio || 1, 2), w = c.clientWidth, h = c.clientHeight;
  if (!w || !h) return null;
  if (c.width !== Math.round(w * ratio) || c.height !== Math.round(h * ratio)) { c.width = Math.round(w * ratio); c.height = Math.round(h * ratio); }
  const g = c.getContext('2d');
  g.setTransform(ratio, 0, 0, ratio, 0, 0); g.clearRect(0, 0, w, h);
  g.font = FONT; g.lineJoin = 'round'; g.textAlign = 'left';
  return [g, w, h];
}
function line(g, points, color, width, close) {
  g.beginPath(); points.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y)));
  if (close) g.closePath();
  g.strokeStyle = color; g.lineWidth = width; g.stroke();
}
function arrow(g, [x, y], degrees, size) {     // degrees: 0 = right, 90 = up, like in ROS
  g.save(); g.translate(x, y); g.rotate(-degrees * Math.PI / 180); g.fillStyle = '#fff'; g.strokeStyle = '#000'; g.lineWidth = 2;
  g.beginPath(); g.moveTo(size, 0); g.lineTo(-size * .7, size * .7); g.lineTo(-size * .3, 0); g.lineTo(-size * .7, -size * .7); g.closePath(); g.stroke(); g.fill(); g.restore();
}
function world(w, h, points, margin, smallest) {     // metres -> pixels, y up, everything fits
  const xs = points.map((p) => p[0]), ys = points.map((p) => p[1]);
  const x0 = xs.reduce((a, b) => Math.min(a, b)), x1 = xs.reduce((a, b) => Math.max(a, b)), y0 = ys.reduce((a, b) => Math.min(a, b)), y1 = ys.reduce((a, b) => Math.max(a, b));
  const k = Math.min(w / Math.max(x1 - x0 + 2 * margin, smallest), h / Math.max(y1 - y0 + 2 * margin, smallest));
  return { k, px: ([x, y]) => [w / 2 + (x - (x0 + x1) / 2) * k, h / 2 - (y - (y0 + y1) / 2) * k] };
}
function drawTrail(g, points) {
  let part = [];
  points.forEach((p, i) => { if (run.trail[i][2]) { line(g, part, BLUE, 2); part = []; } part.push(p); });
  if (part.length) line(g, part, BLUE, 2);
}
const scanFresh = () => state && state.scan && state.scan.age_s < TOPIC_OLD_S;

function drawLidar() {             // the robot looks up, one ring every half metre
  const p = paper('lidar'); if (!p) return;
  const [g, w, h] = p, x = w / 2, y = h / 2, k = Math.min(w, h) / 2 / 2.1;
  g.fillStyle = '#1b1b1b'; g.beginPath(); g.moveTo(x, y); g.arc(x, y, 3 * k, -Math.PI * 11 / 18, -Math.PI * 7 / 18); g.fill();     // what front_m looks at
  g.strokeStyle = '#3a3a3a'; g.lineWidth = 1;
  for (const r of [.5, 1, 1.5, 2]) { g.beginPath(); g.arc(x, y, r * k, 0, 7); g.stroke(); }
  g.fillStyle = '#999'; if (Math.min(w, h) > 90) for (const r of [1, 2]) g.fillText(r + ' m', x + 3, y + r * k - 3);
  g.fillStyle = '#fff'; g.fillRect(x - .107 * k, y - .096 * k, .214 * k, .311 * k);
  if (!scanFresh()) return;
  g.fillStyle = '#ff8a3c'; const s = w > 260 ? 3 : 2;
  for (const [forward, left] of state.scan.pts) g.fillRect(x - left * k - s / 2, y - forward * k - s / 2, s, s);
}

// The road from track.yaml, a little rounded, with its lines: driving round the lap, white is on the right and yellow on the left.
function buildRoad(track) {
  if (!track || !track.route || track.route.length < 3) return null;
  const route = track.route, cum = [0];
  for (let i = 1; i < route.length; i++) cum.push(cum[i - 1] + Math.hypot(route[i][0] - route[i - 1][0], route[i][1] - route[i - 1][1]));
  const N = 260, at = (n) => {
    const want = ((n % N) + N) % N / N * cum[cum.length - 1];
    let i = 1; while (i < cum.length - 1 && cum[i] < want) i++;
    const u = (want - cum[i - 1]) / (cum[i] - cum[i - 1] || 1), a = route[i - 1], b = route[i];
    return [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u];
  };
  const middle = Array.from({ length: N }, (_, i) => { let x = 0, y = 0; for (let k = -2; k <= 2; k++) { const p = at(i + k); x += p[0] / 5; y += p[1] / 5; } return [x, y]; });
  const beside = (off) => middle.map(([x, y], i) => {
    const a = middle[(i + N - 1) % N], b = middle[(i + 1) % N], l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    return [x + (b[1] - a[1]) / l * off, y - (b[0] - a[0]) / l * off];
  });
  const marks = Object.entries({ start: track.spawn, brake: track.brake, gate: track.gate, finish: track.finish }).filter(([, p]) => p);
  if (track.parking) track.parking.bays.forEach((x, i) => marks.push([i ? '' : 'park', [x, track.parking.depth_y]]));
  return { middle, right: beside(ROAD_M * .43), left: beside(-ROAD_M * .43), blocks: track.blocks || [], marks };
}
function drawTrack() {
  const p = paper('track'); if (!p || !road) return;
  const [g, w, h] = p, align = state && state.align, trail = align ? run.trail.map((q) => toTrack(align, q)) : [];
  const { k, px } = world(w, h, [...road.middle, ...trail], .3, 1), large = w > 260;
  line(g, road.middle.map(px), '#3c3c3c', ROAD_M * k, true);
  line(g, road.left.map(px), '#ffc93a', large ? 2 : 1.2, true); line(g, road.right.map(px), '#fff', large ? 2 : 1.2, true);
  g.fillStyle = '#ff5a4d'; for (const b of road.blocks) { const [x, y] = px(b), s = .15 * k; g.fillRect(x - s / 2, y - s / 2, s, s); }
  drawTrail(g, trail.map(px));
  if (align && scanFresh() && state.scan.pose) {
    g.fillStyle = '#ff8a3c';
    for (const q of state.scan.pts) { const [x, y] = px(toTrack(align, toOdom(state.scan.pose, q))); g.fillRect(x - 1, y - 1, 2, 2); }
  }
  for (const [name, at] of road.marks) {
    const [x, y] = px(at);
    g.fillStyle = '#45d66b'; g.beginPath(); g.arc(x, y, large ? 4 : 2.5, 0, 7); g.fill();
    if (large && name) { const b = name.length * 6.1 + 6, left = x + (name === 'start' ? -6 - b : 6); g.fillStyle = '#000c'; g.fillRect(left, y - 7, b, 13); g.fillStyle = '#fff'; g.fillText(name, left + 3, y + 3); }
  }
  const odom = data(state, 'odom');
  if (align && isNumber(odom.x) && isNumber(odom.yaw_deg)) arrow(g, px(toTrack(align, [odom.x, odom.y])), odom.yaw_deg - align.odom[2] + align.track[2], large ? 11 : 7);
}
function drawOdom() {              // the same path without the track, in the robot's own coordinates
  const p = paper('odom'); if (!p) return;
  const [g, w, h] = p, { px } = world(w, h, [[-.5, -.5], [.5, .5], ...run.trail], .3, 2);
  const lines_ = []; for (let i = -20; i <= 20; i++) lines_.push(i);
  g.lineWidth = 1;
  for (const zero of [false, true]) {
    g.strokeStyle = zero ? '#666' : '#2c2c2c'; g.beginPath();
    for (const i of lines_) if ((i === 0) === zero) { const [x, y] = px([i, i]); g.moveTo(x, 0); g.lineTo(x, h); g.moveTo(0, y); g.lineTo(w, y); }
    g.stroke();
  }
  g.fillStyle = '#999'; g.fillText('grid 1 m', 4, h - 4);
  drawTrail(g, run.trail.map(px));
  const odom = data(state, 'odom');
  if (isNumber(odom.x) && isNumber(odom.yaw_deg)) arrow(g, px([odom.x, odom.y]), odom.yaw_deg, w > 260 ? 11 : 7);
}

// Graphs. Point at them (or drag a finger) to read older values.
const now_ = (s, topic, key) => (fresh(s, topic) ? data(s, topic)[key] : null);
const GRAPHS = [
  { name: 'speed m/s', get: (s) => [now_(s, 'odom', 'v'), now_(s, 'cmd', 'v')], low: -.1, high: .4, digits: 2 },
  { name: 'turn rad/s', get: (s) => [now_(s, 'odom', 'w'), now_(s, 'cmd', 'w')], low: -1, high: 1, digits: 2 },
  { name: 'lane error', get: (s) => [data(s, 'lane').valid ? now_(s, 'lane', 'error') : null], low: -.5, high: .5, digits: 2 },
  { name: 'front m', get: (s) => [s === state && scanFresh() ? nearest(-20, 20) : null], low: 0, high: 2, digits: 2 },
  { name: 'thrust', get: (s) => [now_(s, 'mavlink', 'thrust')], low: 0, high: .2, digits: 2 },
  { name: 'delay ms', get: (s, delay) => [delay === null ? null : delay * 1000], low: 0, high: 100, digits: 0 },
];
let pointer = null;
function drawGraphs() {
  const p = paper('graphs'), points = run.points; if (!p || !points.length) return;
  const [g, w, h] = p, cols = w / h > 5 && w > 700 ? 6 : w / h > 1.1 ? 3 : 1, cw = w / cols, ch = h / (GRAPHS.length / cols), end = points[points.length - 1].t, TOP = 14;
  let read = points[points.length - 1];
  if (pointer !== null) { const t = end - clamp(1 - (pointer % cw - 4) / (cw - 8), 0, 1) * SPAN_S; read = points.reduce((a, b) => (Math.abs(b.t - t) < Math.abs(a.t - t) ? b : a)); }
  GRAPHS.forEach((graph, n) => {
    const x = n % cols * cw + 4, y = Math.floor(n / cols) * ch, W = cw - 8, H = ch - TOP - 4;
    let { low, high } = graph;
    for (const q of points) for (const v of q.v[n]) if (v !== null) { low = Math.min(low, v); high = Math.max(high, v); }
    const X = (t) => x + W - (end - t) / SPAN_S * W, Y = (v) => y + TOP + (high - v) / (high - low) * H;
    g.lineWidth = 1; g.strokeStyle = '#333'; g.strokeRect(x + .5, y + TOP + .5, W - 1, H - 1);
    line(g, [[x, Y(0)], [x + W, Y(0)]], '#555', 1);
    const v = read.v[n][0], text = v === null ? '-' : v.toFixed(graph.digits), fits = g.measureText(graph.name + text).width + 8 < W;
    g.fillStyle = '#ccc'; g.fillText(fits ? graph.name : graph.name.split(' ')[0], x, y + 10);
    g.textAlign = 'right'; g.fillStyle = '#fff'; g.fillText(text, x + W, y + 10); g.textAlign = 'left';
    for (let k = read.v[n].length - 1; k >= 0; k--) {       // ordered below, measured on top
      let part = [], before = null;
      const flush = () => { if (part.length) line(g, part, k ? ORANGE : BLUE, ch > 70 ? 2 : 1.5); part = []; };
      for (const q of points) {
        if (q.v[n][k] === null || (before !== null && q.t - before > GAP_S)) flush();
        before = q.t;
        if (q.v[n][k] !== null) part.push([X(q.t), Y(q.v[n][k])]);
      }
      flush();
    }
    if (ch > 60) { g.fillStyle = '#999'; g.fillText(high.toFixed(graph.digits), x + 3, y + TOP + 11); g.fillText(low.toFixed(graph.digits), x + 3, y + TOP + H - 4); }
    if (pointer !== null) line(g, [[X(read.t), y + TOP], [X(read.t), y + TOP + H]], '#fff', 1);
  });
  $('when').textContent = pointer !== null ? `-${(end - read.t).toFixed(1)} s` : `${SPAN_S} s`;
}
{
  const key = (color, name) => { const i = el('i'); i.style.background = color; return [i, name]; }, when = el('em', `${SPAN_S} s`);
  when.id = 'when';
  $('p-graphs').firstElementChild.lastElementChild.append(...key(BLUE, 'measured'), ...key(ORANGE, 'ordered'), when);
}
for (const type of ['pointerdown', 'pointermove']) $('graphs').addEventListener(type, (e) => { pointer = e.offsetX; drawGraphs(); });
for (const type of ['pointerleave', 'pointercancel', 'pointerup']) $('graphs').addEventListener(type, (e) => { if (type !== 'pointerup' || e.pointerType !== 'mouse') { pointer = null; drawGraphs(); } });
function draw() { drawLidar(); drawTrack(); drawOdom(); drawGraphs(); }

// ---------- buttons, only for the owner ----------
const NAMES = { preparing: 'WAKING UP', idle: 'READY', problem: 'PROBLEM' };
const control = () => (state && state.control) || {};
const isManual = () => control().state === 'manual';
const driving = () => Boolean(isManual() && net.relay && net.relay.owner && net.relay.driver);
const sticks = { speed: 0, turn: 0 }, holding = new Map(), keys = new Set();
function owner(yes) { $('back').href = yes ? '/drive' : '/'; $('controls').hidden = !yes; ui.classList.toggle('viewer', !yes); }
function order(cmd) {
  const message = { cmd };
  // The same button tries again after a problem; then the mode stays.
  if (cmd === 'prepare') message.mode = (control().mode === 'race') === (control().state === 'problem') ? 'race' : 'practice';
  if (cmd === 'stop') letGo();
  send(message, '> ' + cmd.replace('manual_on', 'drive') + (message.mode ? ': ' + message.mode : ''));
  stayAwake();
}
function send(message, text) { if (net.send(message)) log(text); else say('no connection, not sent'); }
let lock = null;
async function stayAwake() {
  try { if (!lock || lock.released) lock = await navigator.wakeLock.request('screen'); } catch { /* not supported or not allowed */ }
}
for (const button of document.querySelectorAll('[data-cmd]')) button.addEventListener('click', () => order(button.dataset.cmd));
$('stop').addEventListener('pointerdown', (e) => { if (!e.button) { $('stop').classList.add('down'); order('stop'); } });
for (const type of ['pointerup', 'pointercancel', 'pointerleave']) $('stop').addEventListener(type, () => $('stop').classList.remove('down'));
$('stop').addEventListener('keydown', (e) => { if (e.key === 'Enter') order('stop'); });
// Only the sound of an engine. The motors do not care.
$('engine').addEventListener('click', () => { const on = !((state && state.sound) || {}).engine_on; send({ cmd: 'engine', on }, '> engine: ' + (on ? 'on' : 'off')); });
$('quiet').addEventListener('click', () => { quiet(net); log('> quiet'); });
$('audio').addEventListener('click', () => { quietUntil = 0; const on = !((state && state.sound) || {}).on; send({ cmd: 'audio', on }, '> audio: ' + (on ? 'on' : 'off')); });

// Hold to drive; two buttons at a time work too. Laptop: arrow keys or WASD, space = stop.
const KEYS = { ArrowUp: [1, 0], KeyW: [1, 0], ArrowDown: [-1, 0], KeyS: [-1, 0], ArrowLeft: [0, -1], KeyA: [0, -1], ArrowRight: [0, 1], KeyD: [0, 1] };
function steer() {
  let speed = 0, sideways = 0;
  for (const [a, b] of [...holding.values(), ...[...keys].map((code) => KEYS[code])]) { speed += a; sideways += b; }
  sticks.speed = clamp(speed, -1, 1) * POWER; sticks.turn = clamp(sideways, -1, 1) * POWER;
}
function letGo() { for (const b of holding.keys()) b.classList.remove('down'); holding.clear(); keys.clear(); steer(); }
const holds = [...document.querySelectorAll('[data-hold]')];
for (const button of holds) {
  const way = button.dataset.hold.split(',').map(Number);
  button.addEventListener('pointerdown', (e) => { if (e.button) return; button.setPointerCapture(e.pointerId); holding.set(button, way); button.classList.add('down'); steer(); });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) button.addEventListener(type, () => { if (holding.delete(button)) { button.classList.remove('down'); steer(); } });
}
document.addEventListener('contextmenu', (e) => { if (e.target.closest('#controls')) e.preventDefault(); });      // a long press is driving
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space' && net.relay && net.relay.owner && ['starting', 'running', 'manual'].includes(control().state)) { e.preventDefault(); if (!e.repeat) order('stop'); return; }
  if (KEYS[e.code] && driving()) { e.preventDefault(); keys.add(e.code); steer(); }
});
window.addEventListener('keyup', (e) => { if (keys.delete(e.code)) steer(); });
window.addEventListener('blur', letGo);
document.addEventListener('visibilitychange', () => { if (document.hidden) letGo(); });
setInterval(() => { if (driving() && !document.hidden) net.send({ cmd: 'drive', speed: sticks.speed, turn: sticks.turn, t: clock() }); }, SEND_EVERY_MS);

$('copy').addEventListener('click', async () => {
  const text = JSON.stringify({ state, relay: net.relay, log: lines }, null, 1);
  try { await navigator.clipboard.writeText(text); log(`copied, ${text.length} characters`); } catch { log('copy failed'); }
});

// ---------- main loop ----------
let kind = 'debug', wasDriving = false;
function tick() {
  net.check();
  quietTick(net);
  const late = stateTime === null ? Infinity : clock() - stateTime, live = net.up() && late < SIGNAL_S;
  const now = control(), lane = data(state, 'lane'), manual = isManual(), mine = driving(), sound = (state && state.sound) || {};
  // The race code draws the lanes, and it is off while a person drives: that picture would stand still.
  if ((manual ? 'raw' : 'debug') !== kind) { kind = manual ? 'raw' : 'debug'; cameras.show([kind]); $('p-lane').firstElementChild.firstElementChild.textContent = manual ? 'camera' : 'lane camera'; }
  if (mine !== wasDriving) { wasDriving = mine; letGo(); }

  ui.classList.toggle('lost', !live);
  const moving = ['starting', 'running', 'manual'].includes(now.state), replay = hello && hello.source !== 'robot';
  $('state').textContent = !live ? 'NO SIGNAL' : now.state ? NAMES[now.state] || now.state.toUpperCase() : replay ? 'RECORDING' : 'LIVE';
  $('state').className = !live || now.state === 'problem' ? 'bad' : manual ? 'me' : moving ? 'go' : '';
  $('note').textContent = !live ? (net.up() ? 'the robot is not sending' : 'no connection to the server')
    : clock() - saidAt < 4 ? said
      : manual ? (mine ? `${POWER * 100}% power, hold to move, STOP ends` : 'a person is driving')
        : [now.note, moving || !now.state ? [lane.checkpoint, lane.reason].filter(Boolean).join(' / ') : (now.missing || []).join(', ')].filter(Boolean).join(' · ');

  ages(late === Infinity ? 0 : late);
  const metres = (v) => (isNumber(v) ? v.toFixed(2) : '-'), age = cameras.age(kind), odom = data(state, 'odom');
  side('p-lane', age < 100 ? age.toFixed(2) + ' s' : 'no picture', live && age > TOPIC_OLD_S);
  side('p-lidar', `front ${metres(nearest(-20, 20))}`, live && !scanFresh());
  side('p-track', manual ? '' : lane.checkpoint || '');
  side('p-odom', `${metres(odom.x)} ${metres(odom.y)}`, live && !fresh(state, 'odom'));

  for (const b of holds) b.hidden = !mine;
  for (const cmd of ['zero', 'start', 'manual_on', 'prepare']) {
    const b = document.querySelector(`[data-cmd=${cmd}]`), takeOver = cmd === 'manual_on' && manual;      // another page of the owner has the sliders
    b.hidden = mine;
    b.disabled = !live || now.busy || (!takeOver && (!['idle', 'zeroed', 'problem'].includes(now.state) || (now.state === 'problem' && cmd !== 'prepare')));
    if (cmd === 'manual_on') b.textContent = takeOver ? 'TAKE OVER' : 'DRIVE';
    if (cmd === 'prepare') b.textContent = now.state === 'problem' ? 'TRY AGAIN' : now.mode === 'practice' ? 'LIGHT: IGNORE' : 'LIGHT: WAIT';
  }
  for (const [id, name, on] of [['engine', 'ENGINE', sound.on && sound.engine_on], ['audio', 'AUDIO', sound.on]]) { $(id).textContent = `${name}: ${on ? 'ON' : 'OFF'}`; $(id).classList.toggle('on', Boolean(on)); }
  $('audio').disabled = !live || sound.on === undefined;
  $('quiet').disabled = !live || !sound.on;
  $('engine').disabled = !live || !sound.on || sound.engine_on === undefined;
}
function paint() { cameras.paint($('cam'), kind); requestAnimationFrame(paint); }

owner(false);
window.addEventListener('resize', layout);
layout();
cameras.show([kind]);
net.connect();
setInterval(tick, 100);
paint();
