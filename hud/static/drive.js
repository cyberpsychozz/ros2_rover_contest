'use strict';
// The owner's page: start and stop runs, drive by hand, sound levels. Pictures and connection: live.js

const SEND_EVERY_MS = 66;     // slider positions, 15 a second
const LEVELS = { master: 'MASTER', engine: 'MOTOR', songs: 'SONGS', driver: 'DRIVER', board: 'BOARD' };
const NAMES = { preparing: 'WAKING UP', idle: 'READY', zeroed: 'ZEROED', starting: 'STARTING', running: 'RUNNING', manual: 'YOU DRIVE', problem: 'PROBLEM' };
const ui = $('ui');
const cameras = new Cameras(null);
const net = new Live(onText, cameras);
cameras.net = net;
const board = new Soundboard($('board'), net);
let hello = null, state = null, stateTime = null, said = '', saidAt = -1e9;

// ---------- landscape ----------
// With rotation lock on, the browser still thinks the phone is upright. Then the page turns itself.
let turned = 0;               // degrees
function layout() {
  const w = window.innerWidth, h = window.innerHeight, flipped = localStorage.getItem('flip') === '1';
  turned = w >= h ? 0 : flipped ? -90 : 90;
  ui.style.width = Math.max(w, h) + 'px';
  ui.style.height = Math.min(w, h) + 'px';
  ui.style.transform = turned === 90 ? `translateX(${w}px) rotate(90deg)` : turned === -90 ? `translateY(${h}px) rotate(-90deg)` : '';
  ui.classList.toggle('cw', turned === 90);
  ui.classList.toggle('ccw', turned === -90);
  $('flip').hidden = turned === 0;
}
// A point on the glass -> a point on the turned page.
function toUi(x, y) {
  if (turned === 90) return [y, window.innerWidth - x];
  if (turned === -90) return [window.innerHeight - y, x];
  return [x, y];
}
function uiBox(element) {
  const r = element.getBoundingClientRect(), a = toUi(r.left, r.top), b = toUi(r.right, r.bottom);
  return { x: Math.min(a[0], b[0]), y: Math.min(a[1], b[1]), w: Math.abs(a[0] - b[0]), h: Math.abs(a[1] - b[1]) };
}
window.addEventListener('resize', layout);
$('flip').addEventListener('click', () => { localStorage.setItem('flip', localStorage.getItem('flip') === '1' ? '0' : '1'); layout(); });

// Follows one finger on one element, so both thumbs work at the same time.
function follow(element, move, end = () => {}) {
  let finger = null;
  element.addEventListener('pointerdown', (e) => {
    if (finger !== null) return;
    finger = e.pointerId;
    element.setPointerCapture(finger);
    move(...toUi(e.clientX, e.clientY));
    e.preventDefault();
  });
  element.addEventListener('pointermove', (e) => { if (e.pointerId === finger) move(...toUi(e.clientX, e.clientY)); });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    element.addEventListener(type, (e) => { if (e.pointerId === finger) { finger = null; end(); } });
  }
}

// ---------- the two sliders ----------
const sticks = { speed: 0, turn: 0 };
const keys = new Set();
function setStick(element, value) {
  const name = element.dataset.stick, box = [element.offsetWidth, element.offsetHeight], knob = element.querySelector('b');
  sticks[name] = value;
  const way = (name === 'speed' ? box[1] : box[0]) / 2 - 38;
  knob.style.transform = name === 'speed' ? `translateY(${-value * way}px)` : `translateX(${value * way}px)`;
  element.setAttribute('aria-valuenow', Math.round(value * 100));
  element.setAttribute('aria-valuetext', name === 'speed'
    ? (value === 0 ? 'standing' : `${Math.abs(Math.round(value * 100))}% ${value > 0 ? 'forward' : 'back'}`)
    : (value === 0 ? 'straight' : `${Math.abs(Math.round(value * 100))}% ${value > 0 ? 'right' : 'left'}`));
}
for (const element of [$('speed'), $('turn')]) {
  const vertical = element.id === 'speed';
  follow(element, (x, y) => {
    const box = uiBox(element), way = (vertical ? box.h : box.w) / 2 - 38;
    const off = vertical ? box.y + box.h / 2 - y : x - box.x - box.w / 2;
    element.classList.add('held');
    setStick(element, clamp(off / way, -1, 1));
  }, () => { element.classList.remove('held'); setStick(element, 0); });     // springs back
}
function letGo() {
  keys.clear();
  setStick($('speed'), 0);
  setStick($('turn'), 0);
}

// Laptop: arrow keys or WASD, space = stop.
const KEYS = { ArrowUp: 'up', KeyW: 'up', ArrowDown: 'down', KeyS: 'down', ArrowLeft: 'left', KeyA: 'left', ArrowRight: 'right', KeyD: 'right' };
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space' && ui.classList.contains('moving')) { e.preventDefault(); order('stop'); return; }
  if (!KEYS[e.code] || !isManual()) return;
  e.preventDefault();
  keys.add(KEYS[e.code]);
  fromKeys();
});
window.addEventListener('keyup', (e) => { if (KEYS[e.code] && keys.delete(KEYS[e.code])) fromKeys(); });
function fromKeys() {
  setStick($('speed'), (keys.has('up') ? 1 : 0) - (keys.has('down') ? 1 : 0));
  setStick($('turn'), (keys.has('right') ? 0.8 : 0) - (keys.has('left') ? 0.8 : 0));
}
window.addEventListener('blur', letGo);
document.addEventListener('visibilitychange', () => { if (document.hidden) letGo(); else stayAwake(); });

const control = () => (state && state.control) || {};
const isManual = () => control().state === 'manual';
setInterval(() => {
  if (isManual() && net.relay && net.relay.driver && !document.hidden) net.send({ cmd: 'drive', speed: sticks.speed, turn: sticks.turn, t: clock() });
}, SEND_EVERY_MS);

// ---------- orders ----------
function order(cmd) {
  const message = { cmd };
  // The same button tries again after a problem; then the mode stays.
  if (cmd === 'prepare') message.mode = (control().mode === 'race') === (control().state === 'problem') ? 'race' : 'practice';
  if (cmd === 'stop') letGo();
  if (!net.send(message)) say('no connection, not sent');
  stayAwake();
}
for (const button of document.querySelectorAll('[data-cmd]')) button.addEventListener('click', () => order(button.dataset.cmd));
function say(text) { said = text; saidAt = clock(); }

let lock = null;
async function stayAwake() {
  try { if (!lock || lock.released) lock = await navigator.wakeLock.request('screen'); } catch { /* not supported or not allowed */ }
}

// ---------- picture ----------
// The race code draws the lanes, and it is off while you drive: that picture would stand still.
const shown = () => (isManual() ? 'raw' : view);
let view = localStorage.getItem('driveView') === 'debug' ? 'debug' : 'raw';
$('view').addEventListener('click', () => { view = view === 'raw' ? 'debug' : 'raw'; localStorage.setItem('driveView', view); cameras.show([shown()]); });

// ---------- sound ----------
$('openSound').addEventListener('click', () => {
  $('sound').hidden = !$('sound').hidden;
  $('openSound').setAttribute('aria-expanded', String(!$('sound').hidden));
  ui.classList.toggle('soundOpen', !$('sound').hidden);     // STOP moves out of the way
});
// Only the sound of an engine. The motors do not care.
$('engine').addEventListener('click', () => net.send({ cmd: 'engine', on: !((state && state.sound) || {}).engine_on }));
$('audioOn').addEventListener('click', () => net.send({ cmd: 'audio', on: !((state && state.sound) || {}).on }));
const bars = {};
for (const [name, label] of Object.entries(LEVELS)) {
  const row = document.createElement('div'), bar = document.createElement('div'), text = document.createElement('span');
  row.className = 'level'; bar.className = 'bar'; text.textContent = label;
  bar.append(document.createElement('i'), document.createElement('b'));
  row.append(text, bar);
  $('levels').insertBefore(row, $('song'));
  bar.tabIndex = 0;
  for (const [key, value] of Object.entries({ role: 'slider', 'aria-label': label + ' volume', 'aria-valuemin': 0, 'aria-valuemax': 100 })) bar.setAttribute(key, value);
  const item = bars[name] = { bar, touched: -1e9, sent: 0, value: 0 };
  const set = (value, force) => {
    item.touched = clock();
    drawLevel(item, clamp(value, 0, 1));
    if (force || clock() - item.sent > 0.1) { item.sent = clock(); net.send({ cmd: 'audio', [name]: item.value }); }
  };
  follow(bar, (x) => { const box = uiBox(bar); set((x - box.x) / box.w); }, () => set(item.value, true));
  bar.addEventListener('keydown', (e) => {
    const step = { ArrowLeft: -0.05, ArrowDown: -0.05, ArrowRight: 0.05, ArrowUp: 0.05 }[e.key];
    if (step && !isManual()) { e.preventDefault(); set(item.value + step, true); }
  });
}
function drawLevel(item, value) {
  item.value = value;
  item.bar.children[0].style.width = item.bar.children[1].style.left = value * 100 + '%';
  item.bar.setAttribute('aria-valuenow', Math.round(value * 100));
}

// ---------- messages ----------
function onText(message) {
  if (message.type === 'hello') {
    if (!hello || hello.session !== message.session) { state = null; stateTime = null; cameras.forget(); }
    hello = message;
  } else if (message.type === 'state') {
    stateTime = clock() - net.lag(message.relay_clock) - message.delay_s;
    state = message;
    cameras.robotVideo(message.video);
  } else if (message.type === 'sounds') board.names(message.names);
  else if (message.type === 'played') board.flash(message.id);
  else if (message.type === 'wait') board.wait(message.seconds);
  else if (message.type === 'note') say(message.text);
}

function tick() {
  net.check();
  const live = net.up() && stateTime !== null && clock() - stateTime < SIGNAL_S, now = control();
  const moving = ['starting', 'running', 'manual'].includes(now.state);
  ui.classList.toggle('lost', !live);
  ui.classList.toggle('moving', moving);
  if (ui.classList.contains('manual') !== isManual()) { ui.classList.toggle('manual', isManual()); letGo(); cameras.show([shown()]); }
  $('state').textContent = !live ? 'NO SIGNAL' : NAMES[now.state] || 'NO CONTROL';
  $('state').className = !live || now.state === 'problem' ? 'bad' : moving ? 'on' : '';
  const missing = (now.missing || []).join(', ');
  const elsewhere = isManual() && net.relay && !net.relay.driver;
  $('note').textContent = !live ? (net.up() ? 'the robot is not sending' : 'no connection to the server')
    : clock() - saidAt < 4 ? said : elsewhere ? 'another page has the sliders, tap DRIVE to take them'
      : [now.note, now.state === 'manual' ? '' : missing].filter(Boolean).join(' · ');
  for (const button of $('actions').children) button.disabled = !live || now.busy || (now.state === 'problem' && button.dataset.cmd !== 'prepare');
  $('mode').textContent = now.state === 'problem' ? 'TRY AGAIN' : now.mode === 'practice' ? 'GREEN LIGHT: IGNORE' : 'GREEN LIGHT: WAIT';
  // Taking the sliders over from another page of the owner.
  $('release').textContent = elsewhere ? 'TAKE SLIDERS' : 'END DRIVE';
  $('release').dataset.cmd = elsewhere ? 'manual_on' : 'manual_off';

  const trip = state && state.round_trip_s, age = cameras.age(shown());
  $('link').textContent = live && isNumber(trip) ? Math.round(trip * 1000) + ' ms' : '-';
  $('link').className = trip > 0.4 ? 'slow' : '';
  $('video').textContent = age < 10 ? Math.round(age * 1000) + ' ms' : '-';
  $('video').className = age > 0.5 ? 'slow' : '';
  $('watching').textContent = net.relay ? net.relay.viewers : '-';
  $('view').textContent = shown() === 'raw' ? 'CAM' : 'LANES';
  $('view').disabled = isManual();

  const sound = (state && state.sound) || {};
  $('audioOn').textContent = sound.on ? 'AUDIO ON' : 'AUDIO OFF';
  $('audioOn').setAttribute('aria-pressed', String(Boolean(sound.on)));
  $('engine').hidden = sound.engine_on === undefined;
  $('engine').disabled = !live || !sound.on;
  $('engine').textContent = sound.engine_on ? 'KILL ENGINE' : 'START ENGINE';
  $('engine').setAttribute('aria-pressed', String(Boolean(sound.on && sound.engine_on)));
  $('song').textContent = sound.on === undefined ? 'The sound program is not running.' : sound.song ? 'Playing: ' + sound.song : '';
  for (const [name, item] of Object.entries(bars)) {
    if (isNumber(sound[name]) && clock() - item.touched > 1) drawLevel(item, sound[name]);
  }
}

function paint() {
  cameras.paint($('cam'), shown());
  const w = ui.clientWidth, h = ui.clientHeight, r = clamp(h * 0.17, 44, 80);
  // While driving, the lower corners belong to the thumbs.
  const spots = isManual() ? { gaugeX: w * 0.5, gaugeY: h - r * 1.25, mapX: w - r * 1.6, mapY: 56 + r } : { gaugeX: w - r * 1.6, gaugeY: h - r * 1.5, mapX: r * 1.6, mapY: h - r * 1.4 };
  nfsHud($('nfsHud'), state, hello, { ...spots, stage: false, scale: r / 11 / clamp(Math.min(w / 100, h / 60), 2.6, 9) });
  requestAnimationFrame(paint);
}

layout();
letGo();
cameras.show([view]);
net.connect();
setInterval(tick, 100);
paint();
