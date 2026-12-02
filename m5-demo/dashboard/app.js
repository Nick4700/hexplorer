// M5 dashboard (S2). Talks only to the bridge (WebSocket 8765) and shows what the robot reports (protocol rule 7).
// Sends cmd_remote, params and mode. Parameter ranges come from config/ and geometry from geometry.yaml, both via
// the bridge's config message; nothing about the robot is typed in here.
import uPlot from 'uplot';
import { Twin } from './twin.js';
import { MjpegView } from './video.js';

const $ = id => document.getElementById(id);
const qs = new URLSearchParams(location.search);
const WS_URL = qs.get('ws') || `ws://${location.hostname || '127.0.0.1'}:8765`;
const DEG = 180 / Math.PI;
const LEG_COLORS = ['#4f8cff', '#e5a93b', '#3fbf7f', '#c46be0', '#3fc4cf', '#e57a4f'];

let ws = null, cfg = null, status = null, tel = null;
let mode = 'remote', armed = false, stopped = false, selLeg = 2;  // wire index 2 = L2 (middle left)
const twinTimes = [];

// ------------------------------------------------------------------ WebSocket
function connect() {
  ws = new WebSocket(WS_URL);
  ws.onmessage = ev => {
    const m = JSON.parse(ev.data);
    if (m.topic === 'telemetry') onTelemetry(m.data);
    else if (m.topic === 'status') onStatus(m.data);
    else if (m.topic === 'config') onConfig(m.data);
  };
  ws.onclose = () => { setStat('st-link', 'bad', 'Bridge offline'); setTimeout(connect, 1000); };
}
function send(topic, data) { if (ws && ws.readyState === 1) ws.send(JSON.stringify({ topic, data })); }

// ------------------------------------------------------------------ config -> controls
const PARAMS = [
  { key: 'step_height', label: 'Step height', mm: true },
  { key: 'step_length', label: 'Step length', mm: true },
  { key: 'speed', label: 'Speed', unit: ' cycles/s' },
  { key: 'body_height', label: 'Body height', mm: true, signed: true },
];
const fmt = (p, v) => p.mm ? `${p.signed && v > 0 ? '+' : ''}${(v * 1000).toFixed(0)} mm` : `${v.toFixed(2)}${p.unit || ''}`;

function onConfig(c) {
  cfg = c;
  const box = $('sliders'); box.innerHTML = '';
  for (const p of PARAMS) {
    const r = c.gait_params[p.key];
    const step = p.mm ? 0.001 : 0.05;
    const div = document.createElement('div'); div.className = 'param';
    div.innerHTML = `<label>${p.label}<b id="v-${p.key}"></b></label>
      <input type="range" id="s-${p.key}" min="${r.min}" max="${r.max}" step="${step}" value="${c.params[p.key]}">`;
    box.appendChild(div);
    const s = div.querySelector('input');
    const show = () => { $('v-' + p.key).textContent = fmt(p, +s.value); };
    s.oninput = () => { show(); send('params', { [p.key]: +s.value }); };
    show();
  }
  setGait(c.params.gait, false);
  const sel = $('leg-sel'); sel.innerHTML = '';
  c.leg_labels.forEach((l, i) => { const o = document.createElement('option'); o.value = i; o.textContent = l; sel.appendChild(o); });
  sel.value = selLeg; sel.onchange = () => { selLeg = +sel.value; clearBufs(); };
  if (twin.sensors.length === 0) twin.setSensors(c.geometry.sensors.tof.units);
  twin.standingHeight = c.geometry.standing_height;
  $('twin-sub').textContent = `geometry ${c.geometry.geometry_version} · commanded angles`;
  const cam = qs.get('cam') || c.cam_stream;
  if (!$('cam-url').value) { $('cam-url').value = cam; video.start(cam); }
}

function setGait(g, sendIt = true) {
  document.querySelectorAll('#gait-seg button').forEach(b => b.classList.toggle('on', b.dataset.gait === g));
  if (sendIt) send('params', { gait: g });
}
document.querySelectorAll('#gait-seg button').forEach(b => b.onclick = () => setGait(b.dataset.gait));

// ------------------------------------------------------------------ mode, arm, stop, actions
function setMode(m) { mode = m; send('mode', { mode: m }); renderControls(); }
function setArmed(a) { armed = a; send('mode', { armed: a }); renderControls(); }
function renderControls() {
  document.querySelectorAll('#mode-seg button').forEach(b => b.classList.toggle('on', b.dataset.mode === mode));
  document.querySelectorAll('#pad button').forEach(b => b.disabled = mode !== 'remote');
  $('pad-mid').textContent = mode === 'remote' ? 'drive' : 'auto';
  $('drive-hint').textContent = mode === 'remote' ? 'Keys W A S D · Space = stop' : 'Behavior program drives (cmd_auto)';
  $('btn-arm').textContent = stopped && armed ? 'Clear stop' : armed ? 'Armed' : 'Arm';
  $('btn-arm').classList.toggle('armed', armed && !stopped);
}
document.querySelectorAll('#mode-seg button').forEach(b => b.onclick = () => setMode(b.dataset.mode));
$('btn-arm').onclick = () => setArmed(stopped ? false : !armed);  // disarming clears a stop
function estop() { send('estop', {}); }
$('btn-estop').onclick = estop;
document.querySelectorAll('[data-action]').forEach(b => b.onclick = () => send('mode', { action: b.dataset.action }));

// ------------------------------------------------------------------ driving: buttons, keyboard, gamepad
const MAX_V = 0.1, MAX_W = 0.6;   // requests; the robot caps them to what the gait can do with the live parameters
const keys = new Set();
let padBtn = null, gp = { v: 0, w: 0, active: false }, gpPrev = [];
document.querySelectorAll('#pad button').forEach(b => {
  const up = () => { if (padBtn) padBtn.classList.remove('held'); padBtn = null; };
  b.addEventListener('pointerdown', e => { e.preventDefault(); padBtn = b; b.classList.add('held'); });
  b.addEventListener('pointerup', up); b.addEventListener('pointerleave', up);
});
addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT' && e.target.type !== 'range') return;
  if (e.code === 'Space') { e.preventDefault(); estop(); return; }
  keys.add(e.code);
});
addEventListener('keyup', e => keys.delete(e.code));
addEventListener('blur', () => keys.clear());

function pollGamepad() {
  const p = [...(navigator.getGamepads ? navigator.getGamepads() : [])].find(x => x && x.connected);
  gp.active = !!p;
  if (!p) return;
  const dz = x => Math.abs(x) < 0.12 ? 0 : x;
  gp.v = -dz(p.axes[1] || 0); gp.w = -dz(p.axes[2] !== undefined ? p.axes[2] : p.axes[0] || 0);
  const pressed = p.buttons.map(b => b.pressed), edge = i => pressed[i] && !gpPrev[i];
  if (edge(1)) estop();                                          // B / circle: stop
  if (edge(0)) setArmed(!armed);                                 // A / cross: arm
  if (edge(3)) setMode(mode === 'remote' ? 'autonomous' : 'remote');  // Y / triangle: mode
  gpPrev = pressed;
}

setInterval(() => {   // cmd_remote at 20 Hz; the bridge uses it only in remote mode
  pollGamepad();
  let v = 0, w = 0;
  if (keys.has('KeyW') || keys.has('ArrowUp')) v += 1;
  if (keys.has('KeyS') || keys.has('ArrowDown')) v -= 1;
  if (keys.has('KeyA') || keys.has('ArrowLeft')) w += 1;
  if (keys.has('KeyD') || keys.has('ArrowRight')) w -= 1;
  if (padBtn) { v = +padBtn.dataset.v; w = +padBtn.dataset.w; }
  if (gp.active && (gp.v || gp.w)) { v = gp.v; w = gp.w; }
  if (mode === 'remote') send('cmd_remote', { v_forward: v * MAX_V, yaw_rate: w * MAX_W, v_sideways: 0 });
}, 50);

// ------------------------------------------------------------------ header + details
function setStat(id, cls, text) { const el = $(id); el.className = 'stat ' + cls; el.lastElementChild.textContent = text; }

function onStatus(s) {
  status = s;
  const linkTxt = { up: `Connected · ${s.telemetry_hz.toFixed(0)} Hz`, waiting: 'Waiting for robot', down: 'Link lost' }[s.link];
  setStat('st-link', s.link === 'up' ? 'ok' : s.link === 'waiting' ? 'warn' : 'bad', linkTxt);
  if (s.mode !== mode || s.armed !== armed) { mode = s.mode; armed = s.armed; renderControls(); }
}

const STATE_TEXT = { boot: 'booting', idle: 'idle', armed: 'armed · standing', active: 'walking', fault: 'fault', estop: 'stopped' };
const FAULT_TEXT = { comm_lost: 'Communication lost: the robot stopped itself (watchdog).',
  estop: 'Stopped by STOP. Click “Clear stop”, then Arm to continue.',
  battery_cutoff: 'Battery cut-off.', battery_warning: 'Battery low.',
  joint_limit: 'A leg pose is outside the joint limits.', ik_unreachable: 'A foot target is out of reach.' };
// The robot reports faults at 50 Hz; a flag seen for one packet would make the text blink. Each flag stays shown
// for HOLD_MS after it was last reported.
const HOLD_MS = 1500, faultSeen = {};
let liftZ = [];   // foot heights of the last 2 s, to show how high the robot really lifts

function renderHeader(t) {
  const st = t.state_name, el = $('state'), now = performance.now();
  if ((st === 'estop') !== stopped) { stopped = st === 'estop'; renderControls(); }
  const cls = st === 'estop' || st === 'fault' ? 'bad' : st === 'active' ? 'ok' : st === 'armed' ? 'warn' : '';
  el.className = 'state ' + cls;
  $('state-text').textContent = (STATE_TEXT[st] || st) + (st === 'active' || st === 'armed' ? ` · ${mode}` : '');
  const bcls = ['ok', 'warn', 'bad'][t.battery_state] || '';
  setStat('st-bat', bcls, `Battery ${t.bus_voltage.toFixed(1)} V`);
  t.fault_names.forEach(f => faultSeen[f] = now);
  for (const f of ['estop', 'comm_lost']) if (!t.fault_names.includes(f)) delete faultSeen[f];  // these clear at once
  const active = Object.keys(faultSeen).filter(f => now - faultSeen[f] < HOLD_MS);
  // real alarms get the banner; "limited" (the robot made a step smaller) is a note next to the sliders
  const msgs = active.filter(f => FAULT_TEXT[f]).map(f => FAULT_TEXT[f]);
  const al = $('alert');
  if (msgs.length) {
    al.textContent = msgs.join('  ');
    al.className = 'alert' + (active.some(f => ['comm_lost', 'estop', 'battery_cutoff'].includes(f)) ? '' : ' warn');
  } else al.className = 'alert hidden';
  liftZ.push([now, Math.max(...t.foot_pos.filter((_, i) => i % 3 === 2))]);
  while (liftZ.length && now - liftZ[0][0] > 2000) liftZ.shift();
  const limited = active.includes('limited');
  if (limited) {
    const z = liftZ.map(a => a[1]), lift = (Math.max(...z) - Math.min(...z)) * 1000;
    $('limit-warn').textContent = `Too much for the legs at this body height: the robot makes the steps smaller ` +
      `(lifts about ${lift.toFixed(0)} mm). Lower the step height or length, or raise the body.`;
  }
  $('limit-warn').classList.toggle('hidden', !limited);
}

function renderDetails() {
  if (!status) return;
  const ok = (c) => `<span class="${c ? 'ok' : 'no'}">${c ? '✓' : '✗'}</span>`;
  const hz = twinTimes.length;
  const rows = [
    ['Telemetry', `${status.telemetry_hz.toFixed(0)} Hz`],
    ['Commands', `${status.command_hz.toFixed(0)} Hz`],
    ['Latency', status.latency_ms == null ? '–' : `${status.latency_ms.toFixed(0)} ms`],
    ['3D twin', `${hz} Hz ${ok(hz >= 5)}`],
    ['Command source', status.active_source === 'remote' ? 'dashboard' : 'behavior'],
    ['Recording', status.recording ? `● ${status.recorded_packets} packets` : 'off'],
  ];
  $('details').innerHTML = rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');
}

// ------------------------------------------------------------------ telemetry -> buffers
const N = 250;  // 10 s at the 25 Hz UI rate
const tBuf = [], jBuf = [[], [], []], rpBuf = [[], []], pwBuf = [[], []], feetBuf = [], gaitBuf = [];
function clearBufs() { [tBuf, ...jBuf, ...rpBuf, ...pwBuf].forEach(a => a.length = 0); feetBuf.length = 0; }

function onTelemetry(t) {
  tel = t;
  const now = performance.now();
  twinTimes.push(now); while (twinTimes.length && now - twinTimes[0] > 1000) twinTimes.shift();
  if (cfg) twin.update(t, cfg.joint_names);
  const ts = t.t_ms / 1000;
  if (tBuf.length && ts < tBuf[tBuf.length - 1]) clearBufs();  // robot restarted or replay looped
  tBuf.push(ts);
  for (let j = 0; j < 3; j++) jBuf[j].push(t.q_cmd[3 * selLeg + j] * DEG);
  rpBuf[0].push(t.roll * DEG); rpBuf[1].push(t.pitch * DEG);
  pwBuf[0].push(t.bus_voltage); pwBuf[1].push(t.current);
  if (tBuf.length > N) [tBuf, ...jBuf, ...rpBuf, ...pwBuf].forEach(a => a.shift());
  feetBuf.push(t.foot_pos.slice()); if (feetBuf.length > 75) feetBuf.shift();
  gaitBuf.push({ phase: t.gait_phase, swing: t.swing_mask }); if (gaitBuf.length > 125) gaitBuf.shift();
  renderHeader(t);
}

// ------------------------------------------------------------------ plots
const AXIS = { stroke: '#7d8799', grid: { stroke: '#1d2230' }, ticks: { show: false }, font: '11px sans-serif' };
function legend(el, series) { el.innerHTML = series.map(s => `<span><i style="background:${s.stroke}"></i>${s.label}</span>`).join(''); }
function mkPlot(el, lgEl, series, extra = {}) {
  legend(lgEl, series);
  const opts = {
    width: el.clientWidth || 300, height: el.clientHeight || 120, legend: { show: false }, cursor: { show: false },
    scales: { x: { time: false }, ...(extra.scales || {}) },
    axes: [{ ...AXIS, size: 22, values: (u, v) => v.map(x => x.toFixed(0) + 's') }, { ...AXIS, size: 36 },
           ...(extra.y2 ? [{ ...AXIS, scale: 'y2', side: 1, grid: { show: false }, size: 34 }] : [])],
    series: [{}, ...series.map(s => ({ ...s, width: 1.6, points: { show: false } }))],
  };
  const u = new uPlot(opts, [[], ...series.map(() => [])], el);
  new ResizeObserver(() => u.setSize({ width: el.clientWidth, height: el.clientHeight })).observe(el);
  return u;
}
const jointPlot = mkPlot($('pl-joints'), $('lg-joints'),
  [{ label: 'coxa', stroke: '#4f8cff' }, { label: 'femur', stroke: '#3fbf7f' }, { label: 'tibia', stroke: '#e5a93b' }]);
const rpPlot = mkPlot($('pl-rp'), $('lg-rp'), [{ label: 'roll', stroke: '#c46be0' }, { label: 'pitch', stroke: '#3fc4cf' }]);
const pwPlot = mkPlot($('pl-power'), $('lg-pw'),
  [{ label: 'V', stroke: '#e5a93b', scale: 'y' }, { label: 'A', stroke: '#e5484d', scale: 'y2' }],
  { scales: { y2: { auto: true } }, y2: true });

function fitCanvas(c) {
  const r = c.getBoundingClientRect(), dpr = devicePixelRatio || 1;
  const w = Math.max(1, Math.round(r.width * dpr)), h = Math.max(1, Math.round(r.height * dpr));
  if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
  const ctx = c.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, r.width, r.height);
  ctx.font = '11px sans-serif';
  return [ctx, r.width, r.height];
}

function drawFeet() {
  // top view of all feet: body frame x forward = up on screen, y left = left on screen
  let [ctx, W, H] = fitCanvas($('cv-top'));
  if (!cfg) return;
  const tp = cfg.geometry.body.top_plate, [x0, x1] = tp.extent_x, [y0, y1] = tp.extent_y;
  const span = 1.5 * Math.max(x1 - x0, y1 - y0);  // body plus the reach of the feet
  const s = Math.min(W, H) / span, cx = W / 2, cy = H / 2;
  const P = (x, y) => [cx - y * s, cy - x * s];
  const [ax, ay] = P(x1, y1), [bx, by] = P(x0, y0);
  ctx.strokeStyle = '#2d3546'; ctx.lineWidth = 1; ctx.strokeRect(ax, ay, bx - ax, by - ay);
  for (let leg = 0; leg < 6; leg++) {
    ctx.strokeStyle = LEG_COLORS[leg]; ctx.lineWidth = 1.5; ctx.beginPath();
    feetBuf.forEach((f, i) => { const [x, y] = P(f[3 * leg], f[3 * leg + 1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
    ctx.stroke();
    const f = feetBuf[feetBuf.length - 1];
    if (f) { const [x, y] = P(f[3 * leg], f[3 * leg + 1]); ctx.fillStyle = LEG_COLORS[leg];
      ctx.beginPath(); ctx.arc(x, y, (tel && tel.swing_mask & (1 << leg)) ? 2.5 : 4, 0, 7); ctx.fill(); }
  }
  ctx.fillStyle = '#7d8799'; ctx.fillText('front ↑', 6, 13);
  // side view of the selected leg: x forward to the right, z up
  [ctx, W, H] = fitCanvas($('cv-side'));
  ctx.fillStyle = '#7d8799'; ctx.fillText(cfg.leg_labels[selLeg], 6, 13);
  if (!feetBuf.length) return;
  const xs = feetBuf.map(f => f[3 * selLeg]), zs = feetBuf.map(f => f[3 * selLeg + 2]);
  const mx = (Math.min(...xs) + Math.max(...xs)) / 2, zmin = Math.min(...zs);
  const VIEW_W = 0.06, VIEW_H = 0.035;  // plot window in metres (zoom only, not geometry)
  const k = Math.min((W - 12) / VIEW_W, (H - 36) / VIEW_H), base = H - 22;
  const Q = (x, z) => [W / 2 + (x - mx) * k, base - (z - zmin) * k];
  ctx.strokeStyle = '#2d3546'; ctx.beginPath(); ctx.moveTo(0, base); ctx.lineTo(W, base); ctx.stroke();
  ctx.strokeStyle = LEG_COLORS[selLeg]; ctx.lineWidth = 2; ctx.beginPath();
  xs.forEach((x, i) => { const [a, b] = Q(x, zs[i]); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); }); ctx.stroke();
  const [a, b] = Q(xs[xs.length - 1], zs[zs.length - 1]);
  ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(a, b, 3.5, 0, 7); ctx.fill();
  ctx.fillStyle = '#7d8799'; ctx.fillText(`lift ${((Math.max(...zs) - zmin) * 1000).toFixed(0)} mm`, 6, H - 6);
}

function drawGait() {
  const [ctx, W, H] = fitCanvas($('cv-gait'));
  const n = gaitBuf.length; if (!n || !cfg) return;
  const left = 54, phH = Math.max(14, H * 0.18), rowH = (H - phH - 6) / 6, dx = (W - left) / 125;
  ctx.strokeStyle = '#4f8cff'; ctx.lineWidth = 1.5; ctx.beginPath();
  gaitBuf.forEach((g, i) => { const x = left + i * dx, y = phH - g.phase * (phH - 2);
    if (i && g.phase < gaitBuf[i - 1].phase) ctx.moveTo(x, y); else i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  ctx.stroke();
  ctx.fillStyle = '#7d8799'; ctx.fillText('phase', 0, phH - 2);
  for (let leg = 0; leg < 6; leg++) {
    const y = phH + 6 + leg * rowH;
    ctx.fillStyle = '#7d8799'; ctx.fillText(cfg.leg_labels[leg], 0, y + rowH * 0.72);
    ctx.fillStyle = LEG_COLORS[leg];
    gaitBuf.forEach((g, i) => { if (!(g.swing & (1 << leg))) ctx.fillRect(left + i * dx, y + 1, dx + 0.6, rowH - 3); });
  }
}

setInterval(() => {   // redraw at 10 Hz
  renderDetails();
  if (!tBuf.length) return;
  jointPlot.setData([tBuf.slice(), ...jBuf.map(a => a.slice())]);
  rpPlot.setData([tBuf.slice(), ...rpBuf.map(a => a.slice())]);
  pwPlot.setData([tBuf.slice(), ...pwBuf.map(a => a.slice())]);
  drawFeet(); drawGait();
}, 100);

// ------------------------------------------------------------------ twin + video
const twin = new Twin($('twin'), qs.get('urdf') || '../../geometry/models/hexplorer.urdf');
twin.onError = e => { $('twin-sub').textContent = 'URDF failed to load: ' + e; };
$('chk-tof').onchange = e => twin.showTof = e.target.checked;
const video = new MjpegView($('video'), $('vid-stats'), $('vid-info'));
$('cam-go').onclick = () => video.start($('cam-url').value.trim());

renderControls();
connect();
