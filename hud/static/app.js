'use strict';
// The live page (index.html, for everybody) and the driving page (drive.html, for the owner). Same look, same code:
// the class on <html> says which one it is. Connection, pictures and small helpers are in live.js.

const DRIVER = document.documentElement.classList.contains('is-driver');
const SEND_EVERY_MS = 66;     // slider positions, 15 a second
const BOARD_MAX_S = 15;       // the robot cuts longer sounds off (hud_board_max_s)
// Picture on the key = static/keys/<file>.webp, sound = ~/hud/sounds/board/<file>.mp3 on the robot. The number is its length.
const SOUNDS = [
  ['boom', 'BOOM', 1.25],
  ['fahhh', 'FAHHH', 1.93],
  ['fart', 'FART', 0.34],
  ['wow', 'WOW', 4.18],
  ['rizz', 'RIZZ', 1.93],
  ['honk', 'HONK', 1.04],
  ['goofy', 'GOOFY HORN', 3.06],
  ['clown', 'CLOWN', 0.6],
  ['quack', 'QUACK', 1.09],
  ['dolphin', 'DOLPHIN', 3.25],
  ['whoop', 'WHOOP WHOOP', 2.8],
  ['walkin', "I'M WALKIN'", 3.17],
  ['speed', 'I AM SPEED', 3.88],
  ['max', 'DU DU DU', 6.75],
  ['mikey', 'NO MIKEY', 3.88],
  ['sus', 'SUS', 4.57],
  ['clash', 'CLASH', 5.29],
  ['dynasty', 'ДИНАСТИЯ', 2.38],
  ['sanya', 'САНЯ ДАВАЙ', 60.2],
];
const LEVELS = { master: 'ALL', engine: 'ENGINE', songs: 'MUSIC', driver: 'DRIVER', board: 'DECK' };
const ui = $('ui'), root = document.documentElement;
const query = (selector) => document.querySelector(selector);
function el(tag, className = '', html = '') {
  const e = document.createElement(tag);
  if (className) e.className = className;
  if (html) e.innerHTML = html;          // only ever our own strings, never text from the robot
  return e;
}
const art = (id) => `<img class="art" src="/keys/${id}.webp" alt="" draggable="false">`;
// outline of a star, for the crowd meter
const star = (cx, cy, n, r1, r2) => 'M' + Array.from({ length: n * 2 }, (_, i) => {
  const a = i * Math.PI / n, r = i % 2 ? r2 : r1;
  return `${(cx + Math.sin(a) * r).toFixed(1)} ${(cy - Math.cos(a) * r).toFixed(1)}`;
}).join('L') + 'Z';
function canvas(c) {                      // sharp on every screen
  const ratio = Math.min(window.devicePixelRatio || 1, 2), w = c.clientWidth, h = c.clientHeight;
  if (c.width !== Math.round(w * ratio) || c.height !== Math.round(h * ratio)) { c.width = Math.round(w * ratio); c.height = Math.round(h * ratio); }
  const g = c.getContext('2d');
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, w, h);
  return [g, w, h];
}
// Buttons react when the finger lands, not when it leaves: a soundboard has to feel instant.
function press(element, down) {
  element.style.touchAction = 'none';
  element.addEventListener('pointerdown', (e) => { if (e.button || element.disabled) return; element.classList.add('down'); down(); });
  for (const type of ['pointerup', 'pointercancel', 'pointerleave']) element.addEventListener(type, () => element.classList.remove('down'));
  element.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); e.stopPropagation(); if (!e.repeat) down(); } });
}
document.addEventListener('contextmenu', (e) => e.preventDefault());
document.addEventListener('gesturestart', (e) => e.preventDefault());

const cameras = new Cameras(null);
const net = new Live(onText, cameras);
cameras.net = net;
let hello = null, state = null, stateTime = null, run = null, lost = true, letGo = () => {};
const control = () => (state && state.control) || {};
// What the page shows right now. Numbers glide from one state message to the next, see glide().
const S = { mode: '', moving: false, stage: 0, s: 0, v: 0, w: 0, push: 0, dist: 0, blocks: 0, engine: false, parked: false, at: { x: 0, y: 0, tx: 1, ty: 0 } };

// ---------- the driver holds the phone sideways with rotation lock on, so the page turns itself ----------
let turned = 0, rem = 10;
function layout() {
  rem = parseFloat(getComputedStyle(root).fontSize);
  if (!DRIVER) return;
  const w = innerWidth, h = innerHeight, flipped = localStorage.getItem('flip') === '1';
  turned = w >= h ? 0 : flipped ? -90 : 90;
  Object.assign(ui.style, { width: Math.max(w, h) + 'px', height: Math.min(w, h) + 'px',
    transform: turned === 90 ? `translateX(${w}px) rotate(90deg)` : turned === -90 ? `translateY(${h}px) rotate(-90deg)` : '' });
  ui.classList.toggle('cw', turned === 90); ui.classList.toggle('ccw', turned === -90);
  $('flip').hidden = turned === 0;
}
// a point on the glass -> a point on the turned page
const toUi = (x, y) => {
  if (turned === 90) return [y, innerWidth - x];
  if (turned === -90) return [innerHeight - y, x];
  const box = ui.getBoundingClientRect();
  return [x - box.left, y - box.top];
};
addEventListener('resize', layout);
$('flip').addEventListener('click', () => { localStorage.setItem('flip', localStorage.getItem('flip') === '1' ? '0' : '1'); layout(); });
layout();

// follows one finger on one element, in page coordinates, so both thumbs work at once
function follow(element, { start = () => {}, move = () => {}, end = () => {} }) {
  let finger = null;
  element.style.touchAction = 'none';
  element.addEventListener('pointerdown', (e) => {
    if (finger !== null || e.button) return;
    finger = e.pointerId; element.setPointerCapture(finger);
    start(...toUi(e.clientX, e.clientY)); e.preventDefault();
  });
  element.addEventListener('pointermove', (e) => { if (e.pointerId === finger) move(...toUi(e.clientX, e.clientY)); });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) element.addEventListener(type, (e) => { if (e.pointerId === finger) { finger = null; end(); } });
}

// ---------- picture ----------
let view = localStorage.getItem('view') === 'debug' ? 'debug' : 'raw', shown = '';
let pan = 0, look = 0, lookFrom = 0, looking = false;
function showPicture() {
  // The race code draws the lanes, and it is off while a human drives: that picture would stand still.
  const kind = S.mode === 'manual' ? 'raw' : view;
  if (kind === shown) return;
  shown = kind; cameras.show([kind]);
  $('cam').className = kind;
  query('[data-tool=view] span').textContent = kind === 'raw' ? 'CAMERA' : 'LANES';
}
query('[data-tool=view]').setAttribute('aria-label', 'Change the picture');
query('[data-tool=view]').addEventListener('click', () => { view = view === 'raw' ? 'debug' : 'raw'; localStorage.setItem('view', view); showPicture(); });
if (!DRIVER) follow($('cam'), { start: (x) => { lookFrom = x + look * 3; looking = true; }, move: (x) => { look = clamp((lookFrom - x) / 3, -50, 50); }, end: () => { looking = false; } });

// ---------- sound deck ----------
const deck = $('deck'), keys = [];        // keys: { file, label, length, key, id: number on the robot or -1, from: started playing }
let names = null, waitUntil = 0;
// A key is a clear cap standing on its base; pressing it pushes the cap down. The base glows in the picture's colours.
function addKey(file, label) {
  const key = el(label ? 'button' : 'div', 'k', `<i class="base"${file ? ` style="background-image:url(/keys/${file}.webp)"` : ''}></i><i class="cap"><i class="lcd">${file ? art(file) : ''}<u></u></i></i>`);
  if (label) key.setAttribute('aria-label', label); else key.classList.add('blank');
  $('keys').append(key);
  return key;
}
function buildDeck() {
  $('keys').replaceChildren(); keys.length = 0;
  const list = SOUNDS.map(([file, label, length]) => ({ file, label, length: Math.min(length, BOARD_MAX_S), id: (names || []).indexOf(file) }));
  // One slot is free: a sound that has no picture gets it, with its name.
  const extra = (names || []).findIndex((name) => !SOUNDS.some(([file]) => file === name));
  if (extra >= 0) list.push({ file: '', label: names[extra], length: 3, id: extra });
  list.forEach((item, i) => {
    const key = item.key = addKey(item.file, item.label);
    if (!item.file) { const name = el('span', 'name'); name.textContent = item.label; key.querySelector('.lcd').prepend(name); }
    key.style.setProperty('--tilt', i % 2 ? 1 : -1);
    key.classList.toggle('off', item.id < 0);
    item.from = null;
    keys.push(item);
    press(key, () => play(item));
  });
  if (DRIVER) press(addKey('stop', 'QUIET'), () => { if (soundOn()) quiet(net); });
  if (extra < 0) addKey();
}
const soundOn = () => Boolean(((state && state.sound) || {}).on);
// A press that cannot make a sound says so, in big letters. null = it can.
function whySilent(item) {
  const sound = (state && state.sound) || {};
  if (lost) return ['NO SIGNAL', 'the robot is not connected'];
  if (sound.on === undefined) return ['NO SOUND', 'the sound program on the robot is not running'];
  if (!names || !names.length) return ['NO SOUND', 'there are no sound files on the robot'];
  if (!sound.on && !quietUntil) return ['AUDIO IS OFF', DRIVER ? 'tap AUDIO next to the dials' : 'the driver has to switch it on'];
  if (item.id < 0) return ['NO SOUND', `${item.label} is not on the robot`];
  if (sound.master === 0 || sound.board === 0) return ['VOLUME IS ZERO', DRIVER ? 'turn up ALL and DECK' : 'the driver turned it down'];
  return null;
}
function play(item) {
  const why = whySilent(item);
  if (why) { banner(...why); return; }
  if (clock() < waitUntil) return;        // the title of the deck counts down
  if (navigator.vibrate) navigator.vibrate(12);
  net.send({ cmd: 'sound', id: item.id });
}
buildDeck();
if (DRIVER) { $('horn').innerHTML = art('honk'); press($('horn'), () => play(keys.find((k) => k.file === 'honk'))); }

function openDeck(open) { ui.classList.toggle('deck', open); $('tab').setAttribute('aria-expanded', String(open)); deck.style.removeProperty('--y'); if (open) letGo(); }
let grab = 0, slid = 0;
follow($('tab'), {
  start: (x, y) => { grab = y; slid = 0; },
  move: (x, y) => {
    slid = y - grab;
    const share = slid / deck.offsetHeight * 100;
    if (Math.abs(slid) > 4) { deck.classList.add('dragging'); deck.style.setProperty('--y', clamp((ui.classList.contains('deck') ? 0 : 100) + share, 0, 100) + '%'); }
  },
  end: () => { deck.classList.remove('dragging'); const open = ui.classList.contains('deck'); openDeck(Math.abs(slid) < 8 ? !open : Math.abs(slid) > 40 ? slid < 0 : open); },
});
$('tab').addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); openDeck(!ui.classList.contains('deck')); } });

// ---------- crowd: every sound makes it wilder ----------
let wild = 0, toastUntil = 0;
$('stars').innerHTML = `<svg viewBox="0 0 24 24"><path d="${star(12, 12.500, 5, 11, 4.700)}"/></svg>`.repeat(5);
function played(id) {                     // somebody, somewhere, pressed it
  const item = keys.find((k) => k.id === id);
  if (!item) return;
  item.from = clock();
  wild = Math.min(5.900, Math.floor(wild + 1) + 0.900);
  $('toast').firstElementChild.innerHTML = item.file ? art(item.file) : ''; query('#toast b').textContent = item.label;
  toastUntil = clock() + 2.200;
}
function drawKeys(now) {
  for (const item of keys) {
    if (item.from === null) continue;
    const at = (now - item.from) / item.length, on = at < 1 && soundOn();
    item.key.classList.toggle('playing', on);
    item.key.style.setProperty('--at', on ? (1 - at).toFixed(3) : 0);
    item.key.style.setProperty('--lit', on ? (0.350 + 0.250 * Math.sin(now * 19)).toFixed(2) : 0);
    if (!on) item.from = null;
  }
}

// ---------- missions ----------
const MISSIONS = [
  ['GREEN LIGHT', () => 'Wait for the <em class="g">green light</em>.'],
  ['SPRINT', () => 'Go flat out, then stop in the <em class="y">yellow zone</em>.'],
  ['ROADBLOCKS', (s) => `Get around the <em class="o">blocks</em>. ${s.blocks}/3`],
  ['PARKING', () => 'Find a free <em class="bl">parking spot</em>.'],
  ['TOLLBOOTH', () => 'Wait until the <em class="rd">barrier</em> opens.'],
  ['FINAL STRETCH', () => 'Get to the <em class="y">finish line</em>.'],
];
let bannerUntil = 0;
function banner(title, line = '', kind = '', seconds = 1.700) {
  const box = $('banner');
  box.className = kind; void box.offsetWidth; box.className = 'on ' + kind;
  box.firstChild.textContent = title; box.lastChild.textContent = line;
  bannerUntil = clock() + seconds;
}

// ---------- map: a tilted ground plane, the robot always drives up ----------
const M = 1 / 0.0465;                 // map units in a metre
const toMap = ([x, y]) => [(x + 2.350) * M, (1.920 - y) * M];
let road = [], length = 1, marks = [], blocks = [], bays = [], pose = null;
const ICONS = [
  '<rect x="7" y="1.500" width="10" height="21" rx="3"/><circle cx="12" cy="6.500" r="1.800"/><circle cx="12" cy="12" r="1.800"/><circle class="f" cx="12" cy="17.500" r="2.100"/>',
  '<circle cx="12" cy="12" r="7"/><path d="M12 8v5M12 15.500v.3M3.500 5.500a11 11 0 0 0 0 13M20.500 5.500a11 11 0 0 1 0 13"/>',
  '<path class="f" d="M10.200 2.500h3.600l1.300 4.500H8.900zM8.200 9.500h7.600l1.200 4.500H7zM6.300 16.500h11.400l1 3H22v2H2v-2h3.300z"/>',
  '<rect x="2.500" y="2.500" width="19" height="19" rx="3"/><path d="M9 18V6.500h4.200a3.600 3.600 0 0 1 0 7.200H9" stroke-width="2.600"/>',
  '<path class="f" d="M2 12h5v9.500H2zM7.500 11.700L22 5.500v3.600L7.500 15.300z"/>',
  '<path d="M4 2v20" stroke-width="2.200"/><path class="f" fill-rule="evenodd" d="M5 3h16v12H5zM9 3v4H5v4h4v4h4v-4h4v4h4v-4h-4V7h4V3h-4v4h-4V3zM9 7h4v4H9z"/>',
];
const blips = ICONS.map((icon, i) => {
  const image = new Image();
  image.src = URL.createObjectURL(new Blob([`<svg xmlns="http://www.w3.org/2000/svg" width="48" height="48" viewBox="0 0 24 24" fill="none" stroke="#14150f" stroke-width="2.200" stroke-linecap="round" stroke-linejoin="round" color="#14150f"><style>.f{fill:#14150f;stroke-width:.8}</style>${icon}</svg>`], { type: 'image/svg+xml' }));
  return { image, color: ['#6fe07c', '#ffd23c', '#ffa14a', '#74b7ff', '#ff6f61', '#ffffff'][i] };
});
const roadAt = (s) => road[Math.floor((((s % 1) + 1) % 1) * road.length)];
// The road from track.yaml, a little rounded. `s` is the way round the lap, 0..1; the finish is just past the start.
function buildRoad(track) {
  if (!track || !track.route || track.route.length < 4) return;
  const route = [...track.route.slice(0, -1), track.route[0]].map(toMap), cum = [0], N = 520;
  for (let i = 1; i < route.length; i++) cum.push(cum[i - 1] + Math.hypot(route[i][0] - route[i - 1][0], route[i][1] - route[i - 1][1]));
  length = cum[cum.length - 1];
  const at = (n) => {
    const want = ((n % N) + N) % N / N * length;
    let i = 1; while (i < cum.length - 1 && cum[i] < want) i++;
    const u = (want - cum[i - 1]) / (cum[i] - cum[i - 1] || 1), a = route[i - 1], b = route[i];
    return [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u];
  };
  const middle = Array.from({ length: N }, (_, i) => { let x = 0, y = 0; for (let k = -5; k <= 5; k++) { const p = at(i + k); x += p[0] / 11; y += p[1] / 11; } return [x, y]; });
  road = middle.map(([x, y], i) => { const a = middle[(i + N - 1) % N], b = middle[(i + 1) % N], l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1; return { x, y, tx: (b[0] - a[0]) / l, ty: (b[1] - a[1]) / l }; });
  const s = (p) => nearest(toMap(p), 0, 0.999, null), p = track.parking;
  blocks = (track.blocks || []).map(s);
  marks = [0.015, s(track.brake), blocks[Math.floor(blocks.length / 2)] ?? 0.5, p ? s([p.bays[0], p.road_y]) : 0.6, s(track.gate), 1 + s(track.finish)];
  bays = p ? p.bays.map((x) => { const [mx, near] = toMap([x, p.road_y]), far = toMap([x, p.depth_y + 0.150])[1]; return [mx, near, far]; }) : [];
  query('#lap .track').replaceChildren(el('i'), ...marks.slice(1, 5).map((at_) => { const u = el('u'); u.style.left = at_ * 100 + '%'; return u; }));
}
// The closest point of the road between two places. Jumping far from the last place costs extra, so it does not hop to the road next door.
function nearest([x, y], low, high, last) {
  let best = low, cost = Infinity;
  for (let i = Math.floor(low * road.length); i <= high * road.length; i++) {
    const s = i / road.length, p = roadAt(s);
    const c = Math.hypot(p.x - x, p.y - y) + (last === null ? 0 : 0.300 * Math.max(0, Math.abs(s - last) * length - 9));
    if (c < cost) { cost = c; best = s; }
  }
  return best;
}
function drawMap(dt, big) {
  if (!road.length) return;
  const [g, w, h] = canvas($('map')), here = S.at;
  if (!pose || Math.hypot(here.x - pose.x, here.y - pose.y) > 25) pose = { ...here };     // far away: jump, do not fly there
  const k = Math.min(1, dt * 5);
  for (const key of ['x', 'y', 'tx', 'ty']) pose[key] += (here[key] - pose[key]) * k;
  const len = Math.hypot(pose.tx, pose.ty) || 1, cx = pose.tx / len, cy = pose.ty / len;

  // camera behind and above the robot
  const carX = w * (0.500 - big * 0.110), carY = h * (0.760 - big * 0.070), hy = -h * (0.300 - big * 0.150), B = 34;
  const F = (big ? 5.800 + (w / 390) : w / 52) * B, H = (carY - hy) / (F / B), NEAR = 7;
  const local = ([x, y]) => { const dx = x - pose.x, dy = y - pose.y; return [dx * cx + dy * cy + B, -dx * cy + dy * cx]; };
  const px = ([d, r]) => [carX + r * F / d, hy + H * F / d];
  function shape(points, fill, open) {        // cuts away what is behind the camera
    const p = points.map(local), out = [];
    for (let i = 0; i < p.length; i++) {
      const a = p[i], b = p[(i + 1) % p.length];
      if (a[0] >= NEAR) out.push(px(a));
      if (!(open && i === p.length - 1) && (a[0] >= NEAR) !== (b[0] >= NEAR)) { const u = (NEAR - a[0]) / (b[0] - a[0]); out.push(px([NEAR, a[1] + (b[1] - a[1]) * u])); }
    }
    if (out.length < 2) return;
    g.beginPath(); out.forEach((q, i) => (i ? g.lineTo(...q) : g.moveTo(...q)));
    if (open) { g.strokeStyle = fill; g.stroke(); } else { g.fillStyle = fill; g.fill(); }
  }
  function strip(from, count, half, fill, side = 0) {
    g.fillStyle = fill; g.beginPath();
    for (let i = 0; i < count; i++) {
      const a = road[(from + i) % road.length], b = road[(from + i + 1) % road.length];
      const q = [[a, -1], [b, -1], [b, 1], [a, 1]].map(([p, s]) => local([p.x - p.ty * (side + s * half), p.y + p.tx * (side + s * half)]));
      if (q.some((c) => c[0] < NEAR)) continue;
      // a little longer than needed, so no gaps show between the pieces
      const c = q.map(px); g.moveTo(...c[0]); g.lineTo(...c[1]); g.lineTo(...c[2]); g.lineTo(...c[3]); g.closePath();
    }
    g.fill(); g.strokeStyle = fill; g.lineWidth = 0.800; g.stroke();
  }
  g.fillStyle = '#2b3a3f'; g.fillRect(0, 0, w, h);
  shape([[-16, -14], [112, -14], [112, 96], [-16, 96]], '#4c5145');
  g.lineWidth = 1;
  for (let i = -16; i <= 112; i += M / 2) shape([[i, -14], [i, 96]], 'rgba(255,255,255,.05)', true);
  for (let i = -14; i <= 96; i += M / 2) shape([[-16, i], [112, i]], 'rgba(255,255,255,.05)', true);
  const N = road.length, at = Math.floor(S.s * N);
  strip(0, N, 5.300, '#1c1e19'); strip(0, N, 4.300, '#8b8d80');
  strip(0, N, 0.350, '#ffc93a', -3.700); strip(0, N, 0.350, '#f4f1e2', 3.700);   // like the real track: yellow left, white right
  for (const [x, near, far] of bays) shape([[x - 4.300, near], [x + 4.300, near], [x + 4.300, far], [x - 4.300, far]], '#5f7f9c');
  // the route to the next checkpoint; a human drives wherever they like
  const next = S.mode === 'manual' ? -1 : marks.findIndex((s, i) => i >= S.stage && s > S.s + 0.004);
  if (next >= 0 && !S.parked) strip(at, Math.max(1, Math.floor(marks[next] * N) - at), 1.150, '#a25bff');
  for (const s of blocks) { const p = roadAt(s), side = 1.500, c = [p.x - p.ty * side, p.y + p.tx * side]; shape([[c[0] - 1.700, c[1] - 1.700], [c[0] + 1.700, c[1] - 1.700], [c[0] + 1.700, c[1] + 1.700], [c[0] - 1.700, c[1] + 1.700]], '#ff7a2b'); }
  // lidar
  const scan = !lost && state && state.scan && state.scan.age_s < TOPIC_OLD_S ? state.scan.pts : [];
  g.fillStyle = 'rgba(255,122,43,.9)';
  for (const [forward, left] of scan) { const d = forward * M + B; if (d > NEAR) { const [x, y] = px([d, -left * M]); g.fillRect(x - 1.200, y - 1.200, 2.400, 2.400); } }
  // checkpoints: the next one sticks to the edge when it is out of the picture
  const r0 = big ? 1.350 * rem : 1.050 * rem;
  marks.map((s, i) => ({ i, at: local([roadAt(s).x, roadAt(s).y]) })).sort((a, b) => b.at[0] - a.at[0]).forEach(({ i, at: p }) => {
    let [x, y] = px([Math.max(p[0], NEAR), p[1]]);
    const m = r0 * 1.300, top = big ? h * 0.260 : m, bottom = h - m - (big ? 6 * rem : 0), inside = p[0] >= NEAR && x > m && x < w - m && y > top && y < bottom;
    if (!inside && i !== next) return;
    x = clamp(x, m, w - m); y = clamp(y, top, bottom);
    const r = r0 * (i === next ? 1.150 : 0.850);
    g.globalAlpha = i < S.stage ? 0.450 : 1;
    g.beginPath(); g.arc(x, y, r, 0, 7); g.fillStyle = blips[i].color; g.fill(); g.lineWidth = 2; g.strokeStyle = '#14150f'; g.stroke();
    if (blips[i].image.complete) g.drawImage(blips[i].image, x - r * 0.640, y - r * 0.640, r * 1.280, r * 1.280);
    g.globalAlpha = 1;
  });
  // the robot
  const z = (big ? 1.700 : 1.150) * rem;
  g.beginPath(); g.moveTo(carX, carY - z); g.lineTo(carX + z * 0.720, carY + z * 0.720); g.lineTo(carX, carY + z * 0.340); g.lineTo(carX - z * 0.720, carY + z * 0.720); g.closePath();
  g.lineJoin = 'round'; g.lineWidth = z * 0.260; g.strokeStyle = '#14150f'; g.stroke(); g.fillStyle = '#fff'; g.fill();
  if (big > 0.01) {                    // the far end melts into the picture above
    g.globalCompositeOperation = 'destination-in';
    const fade = g.createLinearGradient(0, h * 0.020, 0, h * 0.190); fade.addColorStop(0, `rgba(0,0,0,${1 - big})`); fade.addColorStop(1, '#000');
    g.fillStyle = fade; g.fillRect(0, 0, w, h); g.globalCompositeOperation = 'source-over';
  }
}

// ---------- rev counter ----------
let needle = 0, needleSpeed = 0;
function drawTach(dt, now) {
  const [g, w] = canvas($('tach')), c = w / 2, r = w * 0.470, from = Math.PI * 0.750, span = Math.PI * 1.400;
  let goal = lost ? 0 : clamp(S.push * 0.780 + Math.abs(S.v) * 0.700, 0, 1);
  if (S.engine) goal = Math.max(goal, 0.110 + Math.sin(now * 23) * 0.006);
  needleSpeed += ((goal - needle) * 130 - needleSpeed * 13) * dt; needle = clamp(needle + needleSpeed * dt, -0.010, 1.030);
  const on = (a, k) => [c + Math.cos(a) * r * k, c + Math.sin(a) * r * k], text = (s, x, y, size, color, align = 'center') => { g.font = `italic 900 ${size}px "Sofia Sans Extra Condensed", "Arial Narrow", sans-serif`; g.textAlign = align; g.textBaseline = 'alphabetic'; g.fillStyle = color; g.fillText(s, x, y); };
  const face = g.createRadialGradient(c, c, r * 0.200, c, c, r); face.addColorStop(0, 'rgba(12,13,9,.82)'); face.addColorStop(0.920, 'rgba(12,13,9,.66)'); face.addColorStop(1, 'rgba(12,13,9,.2)');
  g.fillStyle = face; g.beginPath(); g.arc(c, c, r, 0, 7); g.fill();
  // red zone, then the sweep behind the needle
  g.lineWidth = r * 0.150; g.strokeStyle = 'rgba(230,38,28,.85)'; g.beginPath(); g.arc(c, c, r * 0.900, from + span * 0.812, from + span); g.stroke();
  if (needle > 0.010) { const sweep = g.createConicGradient(from, c, c), end = clamp(needle, 0.010, 1) * span / Math.PI / 2; sweep.addColorStop(0, 'rgba(255,156,26,0)'); sweep.addColorStop(end, 'rgba(255,156,26,.75)'); sweep.addColorStop(Math.min(1, end + 0.001), 'rgba(255,156,26,0)'); g.fillStyle = sweep; g.beginPath(); g.arc(c, c, r * 0.970, from, from + span * needle); g.arc(c, c, r * 0.600, from + span * needle, from, true); g.fill(); }
  for (let i = 0; i <= 32; i++) {
    const a = from + span * i / 32, major = i % 4 === 0;
    g.strokeStyle = i > 26 ? '#fff' : '#f6f3e4'; g.globalAlpha = major ? 1 : 0.650; g.lineWidth = major ? r * 0.046 : r * 0.020;
    g.beginPath(); g.moveTo(...on(a, 0.970)); g.lineTo(...on(a, major ? 0.830 : 0.895)); g.stroke(); g.globalAlpha = 1;
    if (major) { const [x, y] = on(a, 0.680); text(String(i / 4), x, y + r * 0.075, r * 0.225, i > 26 ? '#ff6a5c' : '#f6f3e4'); }
  }
  const a = from + span * needle, tip = on(a, 0.940), side = [Math.cos(a + Math.PI / 2) * r * 0.040, Math.sin(a + Math.PI / 2) * r * 0.040];
  g.fillStyle = '#ff5a1c'; g.beginPath(); g.moveTo(c + side[0], c + side[1]); g.lineTo(...tip); g.lineTo(c - side[0], c - side[1]); g.fill();
  g.fillStyle = '#23251d'; g.beginPath(); g.arc(c, c, r * 0.115, 0, 7); g.fill(); g.strokeStyle = '#f6f3e4'; g.lineWidth = r * 0.020; g.stroke();
  const v = lost ? 0 : Math.round(Math.abs(S.v) * 100), gear = lost || !S.moving || v < 1 ? 'N' : S.v < 0 ? 'R' : String(clamp(Math.ceil(v / 10), 1, 4));
  const base = c + r * 0.640, right = c + r * 0.480, digits = String(v).padStart(2, '0');
  text(digits, right, base, r * 0.660, '#fff', 'right'); text('CM/S', c + r * 0.500, c + r * 0.880, r * 0.200, '#f6f3e4', 'right');
  text(gear, c - r * 0.290, c + r * 0.500, r * 0.360, '#ff9c1a');
}

// ---------- messages from the robot ----------
const STAGE = { wait_green: 0, start_and_brake: 1, blocks: 2, seek_parking: 3, gate_approach: 4, gate_wait: 4, finish: 5, done: 6 };
const stageOf = (checkpoint) => (/^parking/.test(checkpoint) ? 3 : STAGE[checkpoint] ?? null);
const newRun = (attempt) => ({ attempt, s: null, fix: [0, 0], goAt: null, doneAt: null, t: 0, driven: 0, last: null });
const START = { x: 0, y: 0, tx: 1, ty: 0 };
let from = null, to = null, glideAt = 0, glideS = 0.200;      // positions and speeds of the last two messages

function onText(message) {
  if (message.type === 'hello') {
    if (!hello || hello.session !== message.session) { run = null; state = null; stateTime = null; from = to = pose = null; before = null; cameras.forget(); }
    hello = message;
    buildRoad(message.track);
    if (road.length) Object.assign(START, roadAt(0));
  } else if (message.type === 'history') {      // what happened before this page was opened: place on the lap and lap time
    for (const old of message.states) if (!run || old.attempt !== run.attempt || old.t > run.t) locate(old);
  } else if (message.type === 'state') {
    const now = clock();
    stateTime = now - net.lag(message.relay_clock) - message.delay_s;
    state = message;
    cameras.robotVideo(message.video);
    const next = locate(message);
    from = to ? mix(from, to, clamp((now - glideAt) / glideS, 0, 1)) : next; to = next;      // go on from what is on the screen
    glideS = clamp(now - glideAt, 0.100, 0.400); glideAt = now;
  } else if (message.type === 'sounds') { names = message.names.map((name) => String(name)); buildDeck(); }
  else if (message.type === 'played') played(message.id);
  else if (message.type === 'wait') waitUntil = clock() + message.seconds;
  else if (message.type === 'note') { banner('NOT NOW', message.text); }
}

// Where the robot is. Its own position drifts by up to half a metre in a lap, so on autopilot the map puts it on the road,
// like a car navigation: at the closest point that fits the checkpoint. In the parking bay and by hand it is not on the road;
// there its own position counts, with the last known shift.
function locate(s) {
  if (!run || run.attempt !== s.attempt) run = newRun(s.attempt);
  const odom = data(s, 'odom'), lane = data(s, 'lane'), mav = data(s, 'mavlink'), c = s.control || {};
  const manual = c.state === 'manual', enabled = c.state ? c.state === 'running' : Boolean(mav.enabled);
  const stage = manual ? null : stageOf(lane.checkpoint), parked = !manual && /^parking/.test(lane.checkpoint);
  if (run.last !== null && isNumber(odom.x)) { const step = Math.hypot(odom.x - run.last[0], odom.y - run.last[1]); if (step < 1) run.driven += step; }
  if (isNumber(odom.x)) run.last = [odom.x, odom.y];
  run.t = s.t;
  if (enabled && stage > 0 && run.goAt === null) run.goAt = s.t;      // the light went green (or did not matter)
  if (stage === 6 && run.doneAt === null) run.doneAt = s.t;
  if (manual && run.goAt === null) run.goAt = s.t;

  const at = { ...START };
  if (s.align && isNumber(odom.x) && isNumber(odom.yaw_deg) && road.length) {
    const raw = toMap(toTrack(s.align, [odom.x, odom.y])), a = (odom.yaw_deg - s.align.odom[2] + s.align.track[2]) * Math.PI / 180;
    const here = [raw[0] + run.fix[0], raw[1] + run.fix[1]];
    Object.assign(at, { x: here[0], y: here[1], tx: Math.cos(a), ty: -Math.sin(a) });
    if (enabled && stage !== null && !parked) {
      const end = marks[5], [low, high] = [[0, marks[0]], [0, marks[1] + 0.010], [marks[1] - 0.005, marks[3]], [marks[2], marks[4]], [marks[3] - 0.010, marks[4] + 0.005], [marks[4] - 0.005, end], [end, end + 0.030]][stage];
      run.s = nearest(raw, low, high, run.s);
      const p = roadAt(run.s);
      Object.assign(at, p); run.fix = [p.x - raw[0], p.y - raw[1]];
    }
  }
  const cmd = data(s, 'cmd');
  return { ...at, s: run.s ?? 0, v: isNumber(odom.v) ? odom.v : 0, w: isNumber(cmd.w) ? cmd.w : 0,
    push: (manual || enabled) && isNumber(mav.thrust) ? Math.abs(mav.thrust) : 0, dist: !manual && isNumber(lane.odom_distance_m) ? lane.odom_distance_m : run.driven };
}
function mix(a, b, u) { const out = {}; for (const key of Object.keys(b)) out[key] = a[key] + (b[key] - a[key]) * u; return out; }
function glide(now) {                     // 5 messages a second become a smooth movement
  if (!to) { Object.assign(S.at, START); return; }
  const { x, y, tx, ty, ...rest } = mix(from, to, clamp((now - glideAt) / glideS, 0, 1));
  Object.assign(S, rest); S.at = { x, y, tx, ty };
}

// ---------- driver ----------
const sticks = { speed: 0, turn: 0 };
const mine = () => Boolean(S.mode === 'manual' && net.relay && net.relay.driver);
let dials = {};
function order(cmd, more = {}) {
  if (cmd === 'stop') letGo();
  if (!net.send({ cmd, ...more })) banner('NOT SENT', 'no connection to the server');
  stayAwake();
}
let lock = null;
async function stayAwake() {
  try { if (!lock || lock.released) lock = await navigator.wakeLock.request('screen'); } catch { /* not supported or not allowed */ }
}
if (DRIVER) {
  const other = () => (control().mode === 'practice' ? 'race' : 'practice');
  press($('stop'), () => order('stop'));
  press($('zero'), () => order('zero'));
  // After a problem the same button tries again.
  press($('start'), () => (S.mode === 'problem' ? order('prepare', { mode: control().mode }) : order('start')));
  press($('manual'), () => order('manual_on'));
  query('[data-tool=light]').addEventListener('click', () => order('prepare', { mode: other() }));
  query('[data-tool=engine]').addEventListener('click', () => order('engine', { on: !S.engine }));     // only the sound of one

  // The stick appears under the thumb, wherever it lands on that half.
  const thumb = (zone, stick, name, axis) => {
    let origin = [0, 0];
    const set = (v) => { sticks[name] = v; stick.style.setProperty('--p', v.toFixed(3)); };
    follow(zone, {
      start: (x, y) => { origin = [x, y]; stick.classList.add('held'); stick.style.left = x + 'px'; stick.style.top = y + 'px'; set(0); },
      move: (x, y) => { if (mine()) set(clamp((axis === 'x' ? x - origin[0] : origin[1] - y) / (5 * rem), -1, 1)); },
      end: () => { stick.classList.remove('held'); stick.style.left = stick.style.top = ''; set(0); },
    });
    return set;
  };
  const speed = thumb($('zoneL'), $('stickL'), 'speed', 'y'), turn = thumb($('zoneR'), $('stickR'), 'turn', 'x');
  letGo = () => { speed(0); turn(0); };
  // Laptop: arrow keys or WASD, space = stop.
  const KEYS = { ArrowUp: 'up', KeyW: 'up', ArrowDown: 'down', KeyS: 'down', ArrowLeft: 'left', KeyA: 'left', ArrowRight: 'right', KeyD: 'right' }, held = new Set();
  const fromKeys = () => { speed((held.has('up') ? 1 : 0) - (held.has('down') ? 1 : 0)); turn((held.has('right') ? 0.800 : 0) - (held.has('left') ? 0.800 : 0)); };
  window.addEventListener('keydown', (e) => {
    if (e.code === 'Space' && S.moving) { e.preventDefault(); if (!e.repeat) order('stop'); return; }
    if (!KEYS[e.code] || !mine()) return;
    e.preventDefault(); held.add(KEYS[e.code]); fromKeys();
  });
  window.addEventListener('keyup', (e) => { if (held.delete(KEYS[e.code])) fromKeys(); });
  const release = () => { held.clear(); letGo(); };
  window.addEventListener('blur', release);
  document.addEventListener('visibilitychange', () => { if (document.hidden) release(); else stayAwake(); });
  setInterval(() => { if (mine() && !document.hidden) net.send({ cmd: 'drive', speed: sticks.speed, turn: sticks.turn, t: clock() }); }, SEND_EVERY_MS);

  for (const [name, label] of Object.entries(LEVELS)) {
    const box = el('div', '', `<div class="dial" role="slider" tabindex="0" aria-label="${label} volume" aria-valuemin="0" aria-valuemax="100"></div><span>${label}</span>`), dial = box.firstChild;
    const item = dials[name] = { value: 0, touched: -1e9, sent: 0 };
    let start = [0, 0, 0];
    item.show = (v) => { item.value = clamp(v, 0, 1); dial.style.setProperty('--v', item.value.toFixed(3)); dial.setAttribute('aria-valuenow', Math.round(item.value * 100)); };
    const set = (v, force) => { item.show(v); item.touched = clock(); if (force || clock() - item.sent > 0.100) { item.sent = clock(); net.send({ cmd: 'audio', [name]: item.value }); } };
    follow(dial, { start: (x, y) => { start = [x, y, item.value]; }, move: (x, y) => set(start[2] + (x - start[0] + start[1] - y) / (13 * rem)), end: () => set(item.value, true) });
    dial.addEventListener('wheel', (e) => { set(item.value - e.deltaY / 800, true); e.preventDefault(); }, { passive: false });
    dial.addEventListener('keydown', (e) => { const by = { ArrowUp: 0.050, ArrowRight: 0.050, ArrowDown: -0.050, ArrowLeft: -0.050 }[e.key]; if (by && !mine()) { set(item.value + by, true); e.preventDefault(); } });
    item.show(0); $('dials').append(box);
  }
  const power = el('button', '', '<i><svg viewBox="0 0 24 24"><path d="M12 3v9M7 6.500a8 8 0 1 0 10 0"/></svg></i><span>AUDIO</span>');
  power.id = 'power'; power.addEventListener('click', () => { quietUntil = 0; order('audio', { on: !soundOn() }); }); $('dials').append(power);
}

// ---------- ten times a second: connection, words, buttons ----------
const NAMES = { preparing: 'WAKING UP', idle: 'READY', zeroed: 'ZEROED', starting: 'STARTING', running: 'AUTOPILOT', manual: DRIVER ? 'YOU DRIVE' : 'HUMAN', problem: 'PROBLEM' };
const opened = clock();
let before = null, sawLost = false;
const text = (node, words) => { if (node.textContent !== words) node.textContent = words; };
function news() {              // what changed since the last look deserves a big title
  const old = before, note = control().note || '';
  before = { mode: S.mode, stage: S.stage, attempt: state.attempt };
  if (!old) return;
  if (S.mode === 'zeroed' && old.attempt !== before.attempt) { banner('ZEROED', 'back to the start line'); return; }
  if (old.mode === S.mode && old.stage === S.stage) return;
  if (S.mode === 'running') {
    if (S.stage === 6 && old.mode === 'running') banner('LAP COMPLETE', 'respect +', 'pass', 3);
    else if (S.stage < 6) banner(MISSIONS[S.stage][0]);
  } else if (S.mode === old.mode) return;
  else if (S.mode === 'manual') banner(DRIVER ? 'FREE ROAM' : 'HUMAN DRIVER', DRIVER ? 'left thumb: speed, right thumb: turn' : '');
  else if (S.mode === 'problem') banner('WASTED', note, 'busted', 3);
  else if (['starting', 'running', 'manual'].includes(old.mode) && S.mode !== 'starting' && old.stage !== 6) {
    if (/motors went off|not started|did not start/.test(note)) banner('WASTED', note, 'busted', 3);
    else if (note === 'stopped') banner('BUSTED', DRIVER ? 'motors off' : 'the driver hit stop', 'busted');
  }
}
function tick() {
  net.check(); quietTick(net);
  const now = clock(), c = control(), lane = data(state, 'lane'), mav = data(state, 'mavlink'), sound = (state && state.sound) || {};
  const live = net.up() && stateTime !== null && now - stateTime < SIGNAL_S, early = !live && !sawLost && now - opened < 3;
  lost = !live;
  S.mode = c.state || (state ? (mav.enabled ? 'running' : 'idle') : '');
  S.moving = ['starting', 'running', 'manual'].includes(S.mode);
  S.stage = stageOf(lane.checkpoint) ?? 0; S.parked = /^parking/.test(lane.checkpoint); S.blocks = lane.blocks_passed || 0;
  S.engine = Boolean(sound.on && sound.engine_on);
  const manual = S.mode === 'manual', open = ui.classList.contains('deck'), elsewhere = DRIVER && manual && !mine();
  if (ui.classList.contains('manual') !== (DRIVER && manual) || (lost && !ui.classList.contains('lost'))) letGo();
  for (const [name, on] of Object.entries({ moving: S.moving, manual: DRIVER && manual, lost: lost && !early, muted: !soundOn(), up: DRIVER && (manual || open), elsewhere, waiting: now < waitUntil })) ui.classList.toggle(name, Boolean(on));
  showPicture();

  if (live) { sawLost = false; if ($('banner').dataset.lost) { delete $('banner').dataset.lost; bannerUntil = 0; } news(); }
  else if (!early) {
    sawLost = true;
    if (!$('banner').dataset.lost) { banner('NO SIGNAL', '', '', 1e9); $('banner').dataset.lost = '1'; }
    const seen = stateTime !== null ? now - stateTime : net.relay && isNumber(net.relay.last_heard_s) ? net.relay.last_heard_s + now - net.relayAt : null;
    text($('banner').lastElementChild, !net.up() ? 'no connection to the server' : seen === null ? 'the robot is switched off' : seen < 90 ? `last seen ${Math.round(seen)} s ago` : `last seen ${Math.round(seen / 60)} min ago`);
  }
  if (now > bannerUntil) $('banner').classList.remove('on');

  const mode = $('mode'), age = cameras.age(shown), replay = hello && hello.source !== 'robot';
  text(mode, early ? 'CONNECTING' : lost ? 'NO SIGNAL' : NAMES[S.mode] || S.mode.toUpperCase());
  mode.className = early ? '' : lost || S.mode === 'problem' ? 'bad' : manual ? 'me' : S.moving ? 'run' : '';
  const old = age > TOPIC_OLD_S ? (age > 3600 ? 'no picture' : `old picture, ${Math.round(age)} s`) : '';
  text($('note'), lost ? '' : elsewhere ? 'another page has the sliders'
    : DRIVER && !S.moving ? [c.note, (c.missing || []).join(', ')].filter(Boolean).join(' · ') || (c.mode === 'practice' ? 'starts at once, ignores the light' : 'starts at the green light')
      : old || (replay ? 'recording' : ''));
  const mission = MISSIONS[S.stage], words = lost || manual || !state ? '' : S.mode === 'running' ? (mission ? mission[1](S) : '') : DRIVER || S.mode === 'starting' ? '' : S.mode === 'preparing' ? 'The robot is waking up.' : 'Waiting for the driver.';
  if ($('objective').dataset.words !== words) { $('objective').dataset.words = words; $('objective').innerHTML = words; }
  text(query('#link b'), lost ? '-' : isNumber(state.round_trip_s) ? Math.round(state.round_trip_s * 1000) + ' ms' : '-');
  text(query('#eyes b'), net.relay ? String(net.relay.viewers) : '-');
  text($('dist'), S.dist.toFixed(1) + ' m');
  const t = run && run.goAt !== null ? Math.max(0, Math.floor((run.doneAt ?? run.t) - run.goAt)) : 0;
  text($('time'), `${Math.floor(t / 60)}:${String(t % 60).padStart(2, '0')}`);
  text(query('#tab span'), lost ? 'SOUND DECK' : sound.on === undefined ? 'NO SOUND PROGRAM' : !names || !names.length ? 'NO SOUNDS LOADED' : !sound.on && !quietUntil ? 'AUDIO IS OFF' : now < waitUntil ? `WAIT ${Math.ceil(waitUntil - now)} s` : 'SOUND DECK');
  query('[data-tool=view]').disabled = manual;
  query('[data-tool=drive]').hidden = !(net.relay && net.relay.owner);
  if (!DRIVER) return;

  const ready = live && !c.busy && ['idle', 'zeroed'].includes(S.mode);
  $('zero').disabled = !ready; $('start').disabled = !(ready || (live && !c.busy && S.mode === 'problem')); $('manual').disabled = !(ready || (live && elsewhere));
  text($('start').firstChild, S.mode === 'problem' ? 'TRY AGAIN' : 'START RUN'); text($('manual').firstChild, elsewhere ? 'TAKE SLIDERS' : 'DRIVE');
  const light = query('[data-tool=light]'), engine = query('[data-tool=engine]'), waits = c.mode !== 'practice';
  light.disabled = !ready; light.classList.toggle('on', waits); text(light.lastElementChild, waits ? 'WAIT FOR GREEN' : 'IGNORE THE LIGHT');
  engine.disabled = !live || !sound.on || sound.engine_on === undefined; engine.classList.toggle('on', S.engine); text(engine.lastElementChild, S.engine ? 'KILL ENGINE' : 'START ENGINE');
  $('power').classList.toggle('on', soundOn()); $('power').disabled = !live || sound.on === undefined;
  for (const [name, item] of Object.entries(dials)) if (isNumber(sound[name]) && now - item.touched > 1) item.show(sound[name]);
}

// ---------- every frame ----------
let big = DRIVER ? 0 : 1, painted = clock();
function paint() {
  requestAnimationFrame(paint);
  cameras.paint($('picture'), shown);
  const now = clock(), dt = Math.min(0.100, now - painted);
  if (dt < 0.012) return;                 // 120 Hz screens: every other frame is enough
  painted = now;
  glide(now);
  const open = ui.classList.contains('deck');
  wild = Math.max(0, wild - dt * 0.220);
  [...$('stars').children].forEach((s, i) => s.classList.toggle('on', i < Math.floor(wild)));
  $('stars').classList.toggle('flash', wild % 1 < 0.350 && wild >= 1);
  $('toast').classList.toggle('on', now < toastUntil);
  // the picture leans into the corners; classmates can also drag it to look around
  if (!looking) look += -look * Math.min(1, dt * 2);
  pan += ((lost ? 0 : clamp(-S.w / 0.850, -1, 1) * (DRIVER ? 3.600 : 24)) - pan) * Math.min(1, dt * 3);
  if (DRIVER) $('picture').style.transform = `translateX(${(-pan).toFixed(2)}%)`;
  $('picture').style.objectPosition = DRIVER ? '50% 62%' : `${clamp(50 + pan + look, 0, 100).toFixed(1)}% 50%`;
  big += ((DRIVER || open ? 0 : 1) - big) * Math.min(1, dt * 9);
  drawMap(dt, big < 0.010 ? 0 : big);
  drawTach(dt, now);
  $('lap').style.setProperty('--at', clamp(S.mode === 'manual' ? 0 : S.s, 0, 1).toFixed(4));
  drawKeys(now);
}

// Loaded last and by itself, so the page never waits for it. Without it the text is a little wider.
const fonts = el('link');
fonts.rel = 'stylesheet';
fonts.href = 'https://fonts.googleapis.com/css2?family=Sofia+Sans+Extra+Condensed:ital,wght@0,700;1,700;1,800;1,900&family=Sofia+Sans+Semi+Condensed:wght@600;700;800&display=swap';
document.head.append(fonts);

showPicture();
net.connect();
setInterval(tick, 100);
paint();
