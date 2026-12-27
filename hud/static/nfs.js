'use strict';
// A HUD in the style of a 2005 street racing game, drawn over the picture. Every number on it is real.

const NFS = { ink: '#e9f2b0', glow: '#c9dd55', hot: '#ff8a1f', dark: 'rgba(12,14,6,.55)' };
let nfsNeedle = 0;

function nfsHud(canvas, state, hello, options = {}) {
  const ratio = window.devicePixelRatio || 1, w = canvas.clientWidth, h = canvas.clientHeight;
  if (!w || !h) return;
  if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
    canvas.width = Math.round(w * ratio); canvas.height = Math.round(h * ratio);
  }
  const g = canvas.getContext('2d');
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, w, h);
  if (!state) return;
  const unit = clamp(Math.min(w / 100, h / 60), 2.6, 9) * (options.scale || 1);
  const odom = data(state, 'odom'), mav = data(state, 'mavlink'), lane = data(state, 'lane'), cmd = data(state, 'cmd');
  if (options.gauge !== false) nfsGauge(g, options.gaugeX || w - 13.5 * unit, options.gaugeY || h - 13 * unit, 11 * unit, odom, mav, cmd);
  if (options.map !== false) nfsMap(g, options.mapX || 11 * unit, options.mapY || h - 11 * unit, 9 * unit, state, hello);
  if (options.stage !== false) nfsStage(g, w, unit, lane, mav);
}

function nfsText(g, text, x, y, size, color = NFS.ink, align = 'center', weight = 800) {
  g.font = `italic ${weight} ${size}px "Arial Narrow", "Avenir Next Condensed", "Roboto Condensed", Arial, sans-serif`;
  g.textAlign = align; g.textBaseline = 'middle';
  g.lineJoin = 'round'; g.lineWidth = size * 0.16; g.strokeStyle = 'rgba(12,14,6,.8)'; g.strokeText(text, x, y);
  g.shadowColor = color; g.shadowBlur = size * 0.12;
  g.fillStyle = color; g.fillText(text, x, y);
  g.shadowBlur = 0;
}

// Needle: how hard the motors work. Big number: measured speed in cm/s.
function nfsGauge(g, x, y, r, odom, mav, cmd) {
  const from = Math.PI * 0.75, span = Math.PI * 1.35;
  const push = mav.enabled && isNumber(mav.thrust) ? clamp(Math.abs(mav.thrust), 0, 1) : 0;
  nfsNeedle += (push - nfsNeedle) * 0.2;
  g.fillStyle = NFS.dark; g.beginPath(); g.arc(x, y, r * 1.06, 0, 7); g.fill();
  g.lineCap = 'butt';
  for (let i = 0; i <= 40; i++) {
    const at = i / 40, a = from + span * at, big = i % 5 === 0;
    g.strokeStyle = at > 0.8 ? NFS.hot : NFS.ink; g.globalAlpha = big ? 1 : 0.55; g.lineWidth = big ? r * 0.045 : r * 0.02;
    g.beginPath(); g.moveTo(x + Math.cos(a) * r * (big ? 0.84 : 0.9), y + Math.sin(a) * r * (big ? 0.84 : 0.9));
    g.lineTo(x + Math.cos(a) * r, y + Math.sin(a) * r); g.stroke(); g.globalAlpha = 1;
    if (big) nfsText(g, String(i / 5), x + Math.cos(a) * r * 0.7, y + Math.sin(a) * r * 0.7, r * 0.15, at > 0.8 ? NFS.hot : NFS.ink);
  }
  g.strokeStyle = NFS.glow; g.lineWidth = r * 0.07; g.globalAlpha = 0.8;
  g.beginPath(); g.arc(x, y, r * 0.955, from, from + span * nfsNeedle); g.stroke(); g.globalAlpha = 1;
  const a = from + span * nfsNeedle;
  g.strokeStyle = NFS.hot; g.lineWidth = r * 0.045; g.shadowColor = NFS.hot; g.shadowBlur = r * 0.15;
  g.beginPath(); g.moveTo(x, y); g.lineTo(x + Math.cos(a) * r * 0.8, y + Math.sin(a) * r * 0.8); g.stroke(); g.shadowBlur = 0;
  g.fillStyle = '#222610'; g.beginPath(); g.arc(x, y, r * 0.09, 0, 7); g.fill();
  const speed = Math.round(Math.abs(odom.v || 0) * 100);
  nfsText(g, String(speed).padStart(3, '0'), x + r * 0.2, y + r * 0.47, r * 0.46);
  nfsText(g, 'CM/S', x + r * 0.2, y + r * 0.78, r * 0.15, NFS.glow);
  const gear = !mav.enabled ? 'N' : cmd.v < -0.005 ? 'R' : cmd.v > 0.005 ? String(clamp(Math.ceil(cmd.v / 0.11), 1, 4)) : 'N';
  nfsText(g, gear, x - r * 0.42, y + r * 0.52, r * 0.4, gear === 'R' ? NFS.hot : NFS.glow);
}

// The track turned so that the robot always drives upwards.
function nfsMap(g, x, y, r, state, hello) {
  const odom = data(state, 'odom'), align = state.align, route = hello && hello.track && hello.track.route;
  g.save();
  g.beginPath(); g.arc(x, y, r, 0, 7); g.fillStyle = NFS.dark; g.fill(); g.clip();
  if (align && route && isNumber(odom.x)) {
    const here = toTrack(align, [odom.x, odom.y]), heading = (odom.yaw_deg + align.track[2] - align.odom[2]) * Math.PI / 180;
    const scale = r / 1.5, cos = Math.cos(Math.PI / 2 - heading), sin = Math.sin(Math.PI / 2 - heading);
    const px = ([a, b]) => {
      const dx = (a - here[0]) * scale, dy = (b - here[1]) * scale;
      return [x + dx * cos - dy * sin, y - (dx * sin + dy * cos)];
    };
    for (const [color, width] of [['rgba(0,0,0,.6)', 0.3], [NFS.ink, 0.2], ['#59622c', 0.13]]) {
      g.strokeStyle = color; g.lineWidth = width * scale; g.lineJoin = 'round';
      g.beginPath(); route.forEach((p, i) => (i ? g.lineTo(...px(p)) : g.moveTo(...px(p)))); g.closePath(); g.stroke();
    }
    if (state.scan && state.scan.age_s < TOPIC_OLD_S) {
      g.fillStyle = NFS.hot;
      for (const [forward, left] of state.scan.pts) g.fillRect(x - left * scale - 1, y - forward * scale - 1, 2, 2);
    }
  }
  g.fillStyle = NFS.hot; g.shadowColor = NFS.hot; g.shadowBlur = 6;
  g.beginPath(); g.moveTo(x, y - r * 0.14); g.lineTo(x + r * 0.1, y + r * 0.1); g.lineTo(x, y + r * 0.04); g.lineTo(x - r * 0.1, y + r * 0.1); g.fill();
  g.restore();
  g.strokeStyle = NFS.ink; g.lineWidth = Math.max(1.5, r * 0.04); g.beginPath(); g.arc(x, y, r, 0, 7); g.stroke();
}

const NFS_STAGES = { wait_green: 'WAIT FOR GREEN', start_and_brake: 'SPRINT', blocks: 'ROADBLOCKS', seek_parking: 'FIND PARKING',
  gate_approach: 'TOLLBOOTH', gate_wait: 'TOLLBOOTH', finish: 'FINAL STRETCH', done: 'FINISHED' };

function nfsStage(g, w, unit, lane, mav) {
  const name = lane.checkpoint || '';
  const title = !mav.enabled ? 'IN THE GARAGE' : name.startsWith('parking') ? 'PARKING' : NFS_STAGES[name] || 'FREE ROAM';
  nfsText(g, title, w - 3 * unit, 5 * unit, 4 * unit, NFS.ink, 'right');
  if (!mav.enabled) return;
  if (isNumber(lane.odom_distance_m)) nfsText(g, lane.odom_distance_m.toFixed(1) + ' M', w - 3 * unit, 9.2 * unit, 3 * unit, NFS.glow, 'right');
  if (isNumber(lane.blocks_passed)) nfsText(g, `BLOCKS ${lane.blocks_passed}/3`, w - 3 * unit, 12.8 * unit, 2.6 * unit, NFS.glow, 'right');
}
