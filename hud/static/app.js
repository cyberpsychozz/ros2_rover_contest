'use strict';
// Reads messages from the relay and draws them. It never sends anything.
// Text from the robot is only ever put on the page with textContent, never as HTML.

const SIGNAL_S = 1.5;     // no state for this long = NO SIGNAL
const TOPIC_OLD_S = 1.5;  // one topic silent for this long = its values turn red
const CHART_S = 20;
const GAP_S = 1;          // states missing for longer than this = a gap in the trail and graphs
const $ = (id) => document.getElementById(id);
const clock = () => performance.now() / 1000;

const net = { ws: null, opened: 0, lastMessage: -1e9, fastest: null, relay: null, relayAt: 0 };
let hello = null;
let state = null;         // newest state message
let stateTime = null;     // when it left the robot, on this page's clock
let pictures = {};        // raw/debug -> {time, url}
let shownUrl = null;
let run = newRun();
let dirty = true;

function newRun() {
  return { attempt: null, trail: [], events: [], samples: [], walls: [], wallsDrawn: 0, scanN: null,
           prev: null, stageStart: null, moving: false };
}

// ---------- connection ----------
function connect() {
  const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws');
  ws.binaryType = 'arraybuffer';
  net.ws = ws;
  net.opened = clock();
  net.fastest = null;
  ws.onmessage = (event) => {
    if (ws !== net.ws) return;
    net.lastMessage = clock();
    if (typeof event.data === 'string') onText(JSON.parse(event.data));
    else onPicture(event.data);
  };
}

function checkConnection() {
  // Reconnect when the socket closed, or is "open" but silent (Wi-Fi gone, no close message).
  // The relay sends at least one message every 0.5 s.
  const tried = clock() - net.opened;
  const silent = clock() - net.lastMessage;
  const closed = net.ws.readyState >= WebSocket.CLOSING;
  if ((closed && tried > 1) || (tried > 4 && silent > 3)) {
    net.ws.close();
    connect();
  }
}

// Extra delay between relay and page. The fastest message of this connection counts as zero.
function lag(relayClock) {
  const offset = clock() - relayClock;
  net.fastest = net.fastest === null ? offset : Math.min(net.fastest, offset);
  return offset - net.fastest;
}

function onText(message) {
  if (message.type === 'relay') {
    lag(message.relay_clock);
    net.relay = message;
    net.relayAt = clock();
  } else if (message.type === 'hello') {
    if (!hello || hello.session !== message.session) { run = newRun(); state = null; stateTime = null; pictures = {}; }
    hello = message;
  } else if (message.type === 'history') {
    // Past states: they draw the trail but do not count as a live signal.
    // After a reconnect, add only what this page has not seen yet.
    for (const old of message.states) {
      if (!run.prev || old.attempt !== run.attempt || old.t > run.prev.t) { ingest(old); state = old; }
    }
  } else if (message.type === 'state') {
    stateTime = clock() - lag(message.relay_clock) - message.delay_s;
    state = message;
    ingest(message);
  }
  dirty = true;
}

function onPicture(buffer) {
  const bytes = new Uint8Array(buffer);
  const end = bytes.indexOf(10);
  const header = JSON.parse(new TextDecoder().decode(bytes.subarray(0, end)));
  const old = pictures[header.kind];
  if (old && old.url !== shownUrl) URL.revokeObjectURL(old.url);
  pictures[header.kind] = {
    time: clock() - lag(header.relay_clock) - header.age_s,
    url: URL.createObjectURL(new Blob([bytes.subarray(end + 1)], { type: 'image/jpeg' })),
  };
}

// ---------- values ----------
const data = (s, topic) => (s && s[topic] && s[topic].data) || {};
const fresh = (s, topic) => Boolean(s && s[topic] && s[topic].age_s < TOPIC_OLD_S);
const isNumber = (v) => typeof v === 'number' && Number.isFinite(v);
const missing = () => (hello && hello.source === 'replay' ? 'not recorded' : '-');
const num = (v, digits, unit = '') => (isNumber(v) ? v.toFixed(digits) + unit : null);
const text = (v) => (v === undefined || v === null || v === '' ? null : String(v));
const yes = (v) => (typeof v === 'boolean' ? (v ? 'yes' : 'no') : null);

// Everything one state adds to the trail, the markers and the graphs.
function ingest(s) {
  if (run.attempt !== s.attempt) { run = newRun(); run.attempt = s.attempt; }
  const odom = data(s, 'odom'), cmd = data(s, 'cmd'), lane = data(s, 'lane'), mav = data(s, 'mavlink');
  const prev = run.prev;
  const here = isNumber(odom.x) && isNumber(odom.y) ? [odom.x, odom.y] : null;
  const last = run.trail[run.trail.length - 1];
  if (here && fresh(s, 'odom') && (!last || last[0] !== here[0] || last[1] !== here[1])) {
    // Third value: true when states are missing before this point, so no line is invented there.
    run.trail.push([...here, Boolean(prev && s.t - prev.t > GAP_S)]);
  }

  const mark = (kind, label) => { if (here) run.events.push({ kind, label, at: here }); };
  if (prev) {
    const oldLane = data(prev, 'lane'), oldMav = data(prev, 'mavlink');
    if (lane.checkpoint !== oldLane.checkpoint && lane.checkpoint) {
      mark('stage', lane.checkpoint);
      run.stageStart = isNumber(lane.odom_distance_m) ? lane.odom_distance_m : null;
    }
    if (lane.blocks_passed > oldLane.blocks_passed) mark('block', 'block ' + lane.blocks_passed);
    if (lane.checkpoint_fault && lane.checkpoint_fault !== oldLane.checkpoint_fault) mark('fault', lane.checkpoint_fault);
    if (oldMav.enabled === true && mav.enabled === false) mark('stop', 'control off');
    const problems = mav.problems || [];
    if (problems.length && !(oldMav.problems || []).length) mark('fault', problems[0]);
  }
  const moving = Math.abs(cmd.v) > 0.005 || Math.abs(cmd.w) > 0.005;
  if (run.moving && !moving && mav.enabled) mark('stop', lane.reason || 'stop');
  run.moving = moving;

  if (s.scan && s.scan.n !== run.scanN) {
    run.scanN = s.scan.n;
    if (s.scan.pose) for (let i = 0; i < s.scan.pts.length; i += 3) run.walls.push(toOdom(s.scan.pose, s.scan.pts[i]));
    if (run.walls.length > 60000) { run.walls.splice(0, 15000); run.wallsDrawn = 0; mapView = null; }
  }

  const value = (topic, v) => (fresh(s, topic) && isNumber(v) ? v : null);
  run.samples.push({ t: s.t, speed: value('odom', odom.v), speedCmd: value('cmd', cmd.v), turn: value('odom', odom.w),
                     turnCmd: value('cmd', cmd.w), error: value('lane', lane.error), gap: value('lane', lane.gap_target) });
  while (run.samples.length && run.samples[0].t < s.t - CHART_S) run.samples.shift();
  run.prev = s;
}

function sinceStage(lane) {
  if (!isNumber(lane.odom_distance_m)) return null;
  if (run.stageStart === null) return 'start not seen';
  return num(lane.odom_distance_m - run.stageStart, 2, ' m');
}

// ---------- text panels ----------
// rows: [label, topic it came from (or null), text or null]
function rows(id, list, stateAge) {
  const box = $(id);
  while (box.children.length < list.length) {
    const row = document.createElement('div');
    row.append(document.createElement(id === 'hud' ? 'small' : 'span'), document.createElement('b'));
    box.append(row);
  }
  list.forEach(([label, topic, value], i) => {
    const row = box.children[i];
    const entry = topic && state ? state[topic] : null;
    const old = entry && entry.age_s + stateAge > TOPIC_OLD_S;
    row.className = value === null ? 'none' : old ? 'old' : '';
    row.children[0].textContent = label + (old ? ` (${(entry.age_s + stateAge).toFixed(0)} s old)` : '');
    row.children[1].textContent = value === null ? missing() : value;
  });
}

function controlText(mav) {
  if (mav.armed === undefined) return null;
  if (!mav.armed) return 'disarmed';
  return mav.enabled ? 'armed, control ON' : 'armed, control off';
}

function drawText(stateAge, realAge) {
  const odom = data(state, 'odom'), cmd = data(state, 'cmd'), lane = data(state, 'lane'), mav = data(state, 'mavlink');
  const ages = lane.ages_s || {}, meta = (state && state.meta) || {};
  rows('hud', [
    ['Speed (odom)', 'odom', num(odom.v, 2, ' m/s')],
    ['Turn rate', 'odom', num(odom.w, 2, ' rad/s')],
    ['Motors', 'mavlink', controlText(mav)],
    ['Blocks counted', 'lane', isNumber(lane.blocks_passed) ? `${lane.blocks_passed} of 3` : null],
    ['Commanded speed', 'cmd', num(cmd.v, 2, ' m/s')],
    ['Commanded turn', 'cmd', num(cmd.w, 2, ' rad/s')],
    ['Stage', 'lane', text(lane.checkpoint)],
    ['Reason', 'lane', lane.reason === '' ? 'lane following' : text(lane.reason)],
  ], stateAge);
  rows('mapNumbers', [
    ['x', 'odom', num(odom.x, 3, ' m')], ['y', 'odom', num(odom.y, 3, ' m')],
    ['Heading', 'odom', num(odom.yaw_deg, 1, '°')], ['Speed', 'odom', num(odom.v, 3, ' m/s')],
    ['Turn rate', 'odom', num(odom.w, 3, ' rad/s')], ['Since stage began', 'lane', sinceStage(lane)],
    ['Distance (robot)', 'lane', num(lane.odom_distance_m, 2, ' m')], ['odom_scale', 'mavlink', text(mav.odom_scale)],
  ], stateAge);
  rows('lane', [
    ['Lane found', 'lane', yes(lane.valid)], ['Lane error', 'lane', num(lane.error, 3)],
    ['Gap beside block', 'lane', num(lane.gap_target, 2, ' m')], ['Lane centre', 'lane', num(lane.center_x, 0, ' px')],
    ['Picture rows used', 'lane', text(lane.rows)], ['Rows with both edges', 'lane', text(lane.both)],
    ['Brake zone', 'lane', text(lane.brake_state)], ['Yellow share', 'lane', num(lane.brake_frac, 3)],
  ], stateAge);
  rows('course', [
    ['Stage', 'lane', text(lane.checkpoint)],
    ['Fault', 'lane', lane.checkpoint_fault === '' ? 'none' : text(lane.checkpoint_fault)],
    ['Blocks counted', 'lane', text(lane.blocks_passed)], ['Traffic light', 'lane', text(lane.light)],
    ['Green frames', 'lane', text(lane.green_frames)], ['Bays found', 'lane', text(lane.bays_found)],
    ['Parking bay', 'lane', lane.parking_bay === null ? 'none yet' : text(lane.parking_bay)],
    ['Lidar points in the bays', 'lane', text(lane.bay_points)], ['Gate', 'lane', text(lane.gate)],
  ], stateAge);
  rows('driving', [
    ['Speed: commanded', 'cmd', num(cmd.v, 3, ' m/s')], ['Speed: measured', 'odom', num(odom.v, 3, ' m/s')],
    ['Turn: commanded', 'cmd', num(cmd.w, 3, ' rad/s')], ['Turn: measured', 'odom', num(odom.w, 3, ' rad/s')],
    ['Mode', 'mavlink', isNumber(mav.mode) ? mav.mode + (mav.mode === 15 ? ' (Guided)' : '') : null],
    ['Pixhawk heartbeat', 'mavlink', yes(mav.hb_ok)], ['Odometry ok', 'mavlink', yes(mav.odom_ok)],
  ], stateAge);
  const age = (topic) => (state && state[topic] ? num(state[topic].age_s + realAge, 1, ' s') : null);
  const picture = (kind) => (pictures[kind] ? num(clock() - pictures[kind].time, 1, ' s') : null);
  rows('ages', [
    ['Camera (robot says)', 'lane', num(ages.camera, 3, ' s')], ['Lidar (robot says)', 'lane', num(ages.scan, 3, ' s')],
    ['Odometry (robot says)', 'lane', num(ages.odom, 3, ' s')],
    ['Camera picture here', null, picture('raw')], ['Annotated picture here', null, picture('debug')],
    ['/odom here', null, age('odom')], ['/cmd_vel here', null, age('cmd')], ['/lane/status here', null, age('lane')],
    ['/mavlink/status here', null, age('mavlink')], ['/scan here', null, age('scan')],
    ['Robot to relay and back', null, state ? num(state.round_trip_s, 3, ' s') : null],
  ], stateAge);
  const dirtyText = typeof meta.dirty === 'boolean' ? (meta.dirty ? 'yes, uncommitted changes' : 'no') : null;
  rows('runInfo', [
    ['Source', null, hello ? hello.source : null], ['Run', null, text(meta.run)], ['Commit', null, text(meta.commit)],
    ['Branch', null, text(meta.branch)], ['Dirty', null, dirtyText], ['Attempt', null, state ? text(state.attempt) : null],
    ['Robot time', null, state && hello && hello.source === 'robot' ? new Date(state.robot_time * 1000).toLocaleTimeString() : null],
  ], stateAge);
  $('run').textContent = meta.run ? `${meta.run} · commit ${meta.commit ? String(meta.commit).slice(0, 9) : 'not recorded'}` : 'run not recorded';

  const align = state && state.align;
  $('align').textContent = align
    ? `Fixed start alignment, taken when ${align.taken_at}: odom (${align.odom.map((v) => v.toFixed(2)).join(', ')}°) = `
      + `track (${align.track.map((v) => v.toFixed(2)).join(', ')}°). Assumes the robot stood at the start.`
    : 'No start alignment yet.';
  drawMotors(mav.servo);
  drawWarnings(mav, lane);
}

function drawMotors(servo) {
  const box = $('motors');
  box.replaceChildren();
  (servo || []).forEach((value, i) => {
    if (!isNumber(value) || value === 0) return;  // 0 = channel not used
    const row = document.createElement('div');
    row.className = 'motor' + (value >= 1890 ? ' max' : '');
    const name = document.createElement('span'), track = document.createElement('i'), bar = document.createElement('i');
    const label = document.createElement('b');
    name.textContent = 'out ' + (i + 1);
    label.textContent = value;
    bar.style.width = Math.max(0, Math.min(100, (value - 1100) / 8)) + '%';
    track.append(bar);
    row.append(name, track, label);
    box.append(row);
  });
  if (!box.children.length) box.textContent = 'Motor outputs: ' + missing();
}

function drawWarnings(mav, lane) {
  const box = $('warnings');
  box.replaceChildren();
  const add = (cls, line) => { const p = document.createElement('p'); p.className = cls; p.textContent = line; box.append(p); };
  (mav.problems || []).forEach((p) => add('bad', 'Pixhawk: ' + p));
  if (lane.checkpoint_fault) add('bad', 'Course: ' + lane.checkpoint_fault);
  const logs = state && state.logs;
  (logs || []).slice().reverse().forEach((l) => add('', `${new Date(l.time * 1000).toLocaleTimeString()} ${l.level} ${l.node}: ${l.text}`));
  if (!logs) add('dim', 'Log messages: ' + (hello && hello.source === 'replay' ? 'not recorded' : 'none yet'));
}

// ---------- drawing ----------
function canvas(id) {
  const c = $(id), ratio = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  if (!w || !h) return null;  // hidden
  if (c.width !== Math.round(w * ratio) || c.height !== Math.round(h * ratio)) {
    c.width = Math.round(w * ratio); c.height = Math.round(h * ratio);
  }
  const g = c.getContext('2d');
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, w, h);
  g.font = '11px system-ui, sans-serif';
  return { g, w, h };
}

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

let mapView = null;                                   // which part of the world is visible
const wallLayer = document.createElement('canvas');   // old lidar points, painted once each

function fitMap(points, w, h) {
  // Start with the track; grow in 1 m steps when the raw position goes further out.
  const box = mapView ? mapView.box.slice() : [Infinity, Infinity, -Infinity, -Infinity];
  for (const [x, y] of points) {
    if (x < box[0]) box[0] = Math.floor(x - 0.3);
    if (y < box[1]) box[1] = Math.floor(y - 0.3);
    if (x > box[2]) box[2] = Math.ceil(x + 0.3);
    if (y > box[3]) box[3] = Math.ceil(y + 0.3);
  }
  const key = [...box, w, h, window.devicePixelRatio].join();
  if (!mapView || mapView.key !== key) {
    const scale = Math.min(w / (box[2] - box[0]), h / (box[3] - box[1]));
    const left = (w - scale * (box[2] - box[0])) / 2, top = (h - scale * (box[3] - box[1])) / 2;
    mapView = { box, key, scale, px: ([x, y]) => [left + (x - box[0]) * scale, top + (box[3] - y) * scale] };
    run.wallsDrawn = 0;
  }
  return mapView;
}

function line(g, points, color, width, close = false) {
  g.beginPath();
  points.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y)));
  if (close) g.closePath();
  g.strokeStyle = color; g.lineWidth = width; g.lineJoin = 'round'; g.stroke();
}

function drawTrack(g, px, track) {
  if (!track || !track.route) return;
  line(g, track.route.map(px), '#3b4651', 9, true);
  line(g, track.route.map(px), '#74818e', 1, true);
  const mark = (p, label, color, below = false) => {
    if (!p) return;
    const [x, y] = px(p);
    g.fillStyle = color; g.fillRect(x - 3, y - 3, 6, 6);
    g.fillText(label, x + 6, y + (below ? 26 : -6));
  };
  mark(track.spawn, 'start', '#93a0ad'); mark(track.brake, 'brake', '#93a0ad');
  mark(track.gate, 'gate', '#93a0ad'); mark(track.finish, 'finish', '#93a0ad', true);
  (track.blocks || []).forEach((p, i) => mark(p, i ? '' : 'blocks', '#8c7450'));
  const parking = track.parking;
  if (parking) parking.bays.forEach((x, i) => mark([x, parking.depth_y], i ? '' : 'parking', '#5f86b8'));
}

const EVENT_COLORS = { stage: '#c39bff', block: '#ffb03b', stop: '#ffffff', fault: '#ff6b61' };

function drawMap() {
  const c = canvas('map');
  if (!c || !hello) return;
  const { g, w, h } = c, track = hello.track || {}, align = state && state.align;
  const trail = align ? run.trail.map((p) => toTrack(align, p)) : [];
  const { px, scale } = fitMap([...(track.route || [[0, 0], [1, 1]]), ...trail], w, h);
  // 1 m grid
  for (let x = mapView.box[0]; x <= mapView.box[2]; x++) line(g, [px([x, mapView.box[1]]), px([x, mapView.box[3]])], '#1e252b', 1);
  for (let y = mapView.box[1]; y <= mapView.box[3]; y++) line(g, [px([mapView.box[0], y]), px([mapView.box[2], y])], '#1e252b', 1);
  g.fillStyle = '#93a0ad';
  g.fillText('grid: 1 m', 4, h - 5);
  if (align) drawWalls(g, px, align, w, h);
  drawTrack(g, px, track);
  if (!align) return;

  let part = [];
  trail.forEach((p, i) => {
    if (run.trail[i][2]) { line(g, part, '#4cc3ff', 2); part = []; }
    part.push(px(p));
  });
  line(g, part, '#4cc3ff', 2);
  for (const event of run.events) {
    const [x, y] = px(toTrack(align, event.at));
    g.fillStyle = EVENT_COLORS[event.kind];
    g.beginPath(); g.arc(x, y, 4.5, 0, 7); g.fill();
    if (event.kind === 'stage' || event.kind === 'fault') g.fillText(event.label, x + 7, y + 14);
  }
  const odom = data(state, 'odom');
  if (state.scan && state.scan.pose && state.scan.age_s < TOPIC_OLD_S) {
    g.fillStyle = '#7dffb8';
    for (const p of state.scan.pts) { const [x, y] = px(toTrack(align, toOdom(state.scan.pose, p))); g.fillRect(x - 1, y - 1, 2, 2); }
  }
  if (isNumber(odom.x) && isNumber(odom.yaw_deg)) {
    const pose = [odom.x, odom.y, odom.yaw_deg], size = Math.max(0.18, 9 / scale);
    const shape = [[size, 0], [-size * 0.7, size * 0.6], [-size * 0.7, -size * 0.6]].map((p) => px(toTrack(align, toOdom(pose, p))));
    line(g, shape, '#0e1114', 5, true);
    g.fillStyle = fresh(state, 'odom') ? '#4cc3ff' : '#ff6b61'; g.fill();
  }
}

function drawWalls(g, px, align, w, h) {
  const ratio = window.devicePixelRatio || 1;
  const layer = wallLayer.getContext('2d');
  if (run.wallsDrawn === 0) { wallLayer.width = w * ratio; wallLayer.height = h * ratio; layer.scale(ratio, ratio); layer.fillStyle = '#4d8068'; }
  for (; run.wallsDrawn < run.walls.length; run.wallsDrawn++) {
    const [x, y] = px(toTrack(align, run.walls[run.wallsDrawn]));
    layer.fillRect(x, y, 1, 1);
  }
  if (run.walls.length) g.drawImage(wallLayer, 0, 0, w, h);
}

function drawLidar() {
  const c = canvas('lidar');
  if (!c) return;
  const { g, w, h } = c, scale = w / 3.2, cx = w / 2, cy = h * 0.55;
  const px = ([forward, left]) => [cx - left * scale, cy - forward * scale];
  g.strokeStyle = '#2a323a'; g.fillStyle = '#93a0ad'; g.lineWidth = 1;
  for (const r of [0.5, 1, 1.5]) { g.beginPath(); g.arc(cx, cy, r * scale, 0, 7); g.stroke(); g.fillText(r + ' m', cx + 3, cy - r * scale + 12); }
  // Robot outline, same numbers as tools/live_view.py
  line(g, [[0.096, 0.107], [0.096, -0.107], [-0.215, -0.107], [-0.215, 0.107]].map(px), '#e4e9ee', 1.5, true);
  const scan = state && state.scan;
  if (!scan || scan.age_s > TOPIC_OLD_S) { g.fillStyle = '#ff6b61'; g.fillText(scan ? 'old lidar data hidden' : 'no lidar data', 6, 14); return; }
  g.fillStyle = '#7dffb8';
  for (const p of scan.pts) { const [x, y] = px(p); g.fillRect(x - 1, y - 1, 2.5, 2.5); }
}

function drawChart(id, title, series, minimum) {
  const c = canvas(id);
  if (!c) return;
  const { g, w, h } = c, top = 16, end = state ? state.t : 0;
  let limit = minimum;
  for (const s of run.samples) for (const [key] of series) if (s[key] !== null) limit = Math.max(limit, Math.abs(s[key]));
  const px = (t, v) => [w - (end - t) / CHART_S * w, top + (h - top) / 2 * (1 - v / limit)];
  line(g, [px(end - CHART_S, 0), px(end, 0)], '#39424c', 1);
  let x = 0;
  g.fillStyle = '#93a0ad'; g.fillText(title, x, 11); x += g.measureText(title).width + 10;
  for (const [key, name, color] of series) {
    g.fillStyle = color; g.fillText(name, x, 11); x += g.measureText(name).width + 10;
    let part = [], before = null;
    for (const s of run.samples) {
      if (before !== null && s.t - before > GAP_S) { line(g, part, color, 1.5); part = []; }
      before = s.t;
      if (s[key] === null) { if (part.length) line(g, part, color, 1.5); part = []; } else part.push(px(s.t, s[key]));
    }
    if (part.length) line(g, part, color, 1.5);
  }
  g.fillStyle = '#93a0ad'; g.textAlign = 'right'; g.fillText('±' + limit.toFixed(2), w, 11); g.textAlign = 'left';
}

// ---------- signal, picture, main loop ----------
function drawSignal(stateAge) {
  const relayUp = net.ws.readyState === WebSocket.OPEN && clock() - net.lastMessage < SIGNAL_S;
  const live = relayUp && stateAge < SIGNAL_S;
  // Last seen: from this page if it saw the robot, otherwise what the relay remembers.
  let seen = stateTime === null ? null : stateAge;
  if (seen === null && net.relay && net.relay.last_heard_s !== null) seen = net.relay.last_heard_s + clock() - net.relayAt;
  const ago = seen === null ? 'robot not seen yet' : `last seen ${seen.toFixed(0)} s ago`;
  const why = relayUp ? 'relay is up, robot is not sending' : 'relay not reachable';
  $('signal').className = 'chip ' + (live ? 'live' : 'lost');
  $('noSignal').hidden = live;
  $('noSignalWhy').textContent = `${ago} (${why})`;
  document.body.classList.toggle('stale', !live);
  const replay = Boolean(hello && hello.source !== 'robot');
  $('signal').textContent = !live ? 'NO SIGNAL' : replay ? 'PLAYING' : 'LIVE';
  $('source').hidden = !replay;
  $('source').className = 'chip replay';
  $('source').textContent = 'RECORDING';
  return live;
}

function drawPicture(debug, live) {
  const wanted = debug ? 'debug' : 'raw';
  // If the wanted picture is not arriving, show the other one and say so.
  const other = debug ? 'raw' : 'debug';
  const age = (kind) => (pictures[kind] ? clock() - pictures[kind].time : Infinity);
  const kind = age(wanted) > TOPIC_OLD_S && age(other) < TOPIC_OLD_S ? other : wanted;
  const picture = pictures[kind];
  $('frame').hidden = !picture;
  if (picture && picture.url !== shownUrl) {
    const old = shownUrl;
    shownUrl = picture.url;
    $('frame').src = picture.url;
    if (old && !Object.values(pictures).some((p) => p.url === old)) URL.revokeObjectURL(old);
  }
  let note = '';
  if (!picture) note = 'no picture yet';
  else if (live && age(kind) > TOPIC_OLD_S) note = `OLD PICTURE, ${age(kind).toFixed(0)} s`;
  else if (kind !== wanted) note = debug ? 'annotated picture missing, showing camera' : 'camera picture missing, showing annotated';
  $('pictureNote').textContent = note;
  $('pictureNote').hidden = !note;
}

function tick() {
  checkConnection();
  const stateAge = stateTime === null ? Infinity : clock() - stateTime;
  const live = drawSignal(stateAge);
  const debug = $('debug').checked;
  drawPicture(debug, live);
  drawText(live ? stateAge : 0, stateAge);  // without a signal the whole page is greyed out instead
  if (!dirty) return;
  dirty = false;
  drawMap();
  if (debug) {
    drawLidar();
    drawChart('chartSpeed', 'speed, m/s', [['speedCmd', 'commanded', '#ffb03b'], ['speed', 'measured', '#4cc3ff']], 0.2);
    drawChart('chartTurn', 'turn, rad/s', [['turnCmd', 'commanded', '#ffb03b'], ['turn', 'measured', '#4cc3ff']], 0.5);
    drawChart('chartLane', 'lane', [['error', 'lane error', '#c39bff'], ['gap', 'gap beside block, m', '#4fc98a']], 1);
  }
}

$('debug').checked = localStorage.getItem('debug') === '1';
function applyDebug() {
  localStorage.setItem('debug', $('debug').checked ? '1' : '0');
  $('main').classList.toggle('debugOn', $('debug').checked);
  dirty = true;
}
$('debug').addEventListener('change', applyDebug);
window.addEventListener('resize', () => { dirty = true; });
applyDebug();
connect();
setInterval(tick, 100);
