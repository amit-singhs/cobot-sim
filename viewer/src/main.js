import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { EffectComposer } from 'three/addons/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/addons/postprocessing/RenderPass.js';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import {
  sampleAt, fkTcp, trapS, tToPose, matToRotvec, downOrientation, COLOR_PRESETS, BODY_PRESETS, JOINT_NAMES, ROBOT_MODEL,
} from '../../core/src/index.js';
import { createMaterials } from './materials.js';
import { RobotModel } from './robotModel.js';
import { buildEnvironment, BACKDROPS } from './environment.js';
import { SceneObjects } from './objects.js';
import { SimLink } from './api.js';

/* ----------------------------------------------------------- config */
const params = new URLSearchParams(location.search);
const cfg = await fetch('/viewer-config.json').then((r) => r.json()).catch(() => ({ api: '/api/cobot-sim/v1', mode: 'local' }));
const API = params.get('api') || cfg.api || '/api/cobot-sim/v1';
const link = new SimLink(API);

/* --------------------------------------------------------- renderer */
const canvas = document.getElementById('scene');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 0.95;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(32, window.innerWidth / window.innerHeight, 0.02, 40);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.minDistance = 0.25;
controls.maxDistance = 5;
controls.maxPolarAngle = Math.PI * 0.495;

const mats = createMaterials();
const env = buildEnvironment(renderer, scene, mats);
const robot = new RobotModel(mats);
env.world.add(robot.root);
const objects = new SceneObjects(env.world);

/* planned path of queued motions */
const pathMat = new THREE.LineDashedMaterial({ color: 0x0e9aa7, dashSize: 0.012, gapSize: 0.008, transparent: true, opacity: 0.9, depthTest: true });
const pathLine = new THREE.Line(new THREE.BufferGeometry(), pathMat);
pathLine.frustumCulled = false;
env.world.add(pathLine);
const targetMarker = new THREE.Mesh(new THREE.SphereGeometry(0.006, 20, 12), new THREE.MeshBasicMaterial({ color: 0x0e9aa7 }));
targetMarker.visible = false;
env.world.add(targetMarker);
let showPath = true;

/* post-processing */
const size = new THREE.Vector2(window.innerWidth, window.innerHeight);
const rt = new THREE.WebGLRenderTarget(size.x * renderer.getPixelRatio(), size.y * renderer.getPixelRatio(), { type: THREE.HalfFloatType, samples: 4 });
const composer = new EffectComposer(renderer, rt);
composer.addPass(new RenderPass(scene, camera));
composer.addPass(new OutputPass());

/* ------------------------------------------------------------ views */
// robot frame (x, y, z) -> three (x, z, -y)
const V = (x, y, z) => new THREE.Vector3(x, z, -y);
const VIEWS = {
  hero: { pos: V(0.3, -2.05, 0.95), target: V(-0.3, 0.08, 0.36) },
  front: { pos: V(-0.3, -2.0, 0.62), target: V(-0.3, 0.05, 0.4) },
  side: { pos: V(-1.75, 0.05, 0.5), target: V(-0.25, 0.05, 0.22) },
  top: { pos: V(-0.3, 0.02, 1.9), target: V(-0.3, 0.03, 0) },
  // straight-on view of the arm plane (base at 0°) — the camera position to use for mimic tracking
  tracking: { pos: V(-0.3, -2.0, 0.42), target: V(-0.3, 0, 0.42) },
  tool: { pos: null, target: null },
};
let view = 'hero';
let camAnim = null;
function setView(name) {
  view = name;
  document.querySelectorAll('[data-view]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.view === name)));
  if (name === 'tool') return;
  const v = VIEWS[name];
  camAnim = { t: 0, fromPos: camera.position.clone(), fromTgt: controls.target.clone(), toPos: v.pos.clone(), toTgt: v.target.clone() };
}
camera.position.copy(VIEWS.hero.pos);
controls.target.copy(VIEWS.hero.target);
controls.addEventListener('start', () => { camAnim = null; if (view !== 'tool') view = 'free'; });

/* ------------------------------------------------------------- panel */
const $ = (id) => document.getElementById(id);
const fmt = (v, d = 1) => (Math.abs(v) < 0.5 * Math.pow(10, -d) ? 0 : v).toFixed(d);
let lastState = null;
let toastTimer = null;
function toast(msg, isError) {
  const el = $('toast');
  el.textContent = msg;
  el.className = 'toast show' + (isError ? ' error' : '');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { el.className = 'toast'; }, isError ? 6000 : 2400);
}
async function run(name, args, okMsg) {
  try {
    const r = await link.tool(name, args);
    if (r && r.warning) toast(r.warning, true);
    else if (okMsg) toast(okMsg);
    return r;
  } catch (e) {
    toast(e.message, true);
    return null;
  }
}

// joints
const jointLabels = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'];
const jointRows = [];
const jointsEl = $('joints');
jointLabels.forEach((label, i) => {
  const row = document.createElement('div');
  row.className = 'joint';
  const id = 'j' + i;
  row.innerHTML = `<label for="${id}">${label}</label><input type="range" id="${id}" min="-360" max="360" step="0.5" value="0"><output for="${id}">0.0°</output>`;
  jointsEl.appendChild(row);
  const input = row.querySelector('input');
  const out = row.querySelector('output');
  const r = { input, out, dragging: false };
  input.addEventListener('pointerdown', () => { r.dragging = true; });
  input.addEventListener('input', () => { r.dragging = true; out.textContent = fmt(+input.value) + '°'; setFill(input); });
  input.addEventListener('change', async () => {
    await run('move_joint', { joint: JOINT_NAMES[i], angle: +input.value, units: 'deg' });
    setTimeout(() => { r.dragging = false; }, 150);
  });
  input.addEventListener('keydown', () => { r.dragging = true; });
  jointRows.push(r);
});
function setFill(input) {
  const p = ((+input.value - +input.min) / (+input.max - +input.min)) * 100;
  input.style.setProperty('--fill', p + '%');
}

// tcp
const tcpEl = $('tcp');
const tcpKeys = [['X', 'mm'], ['Y', 'mm'], ['Z', 'mm'], ['Rx', 'rad'], ['Ry', 'rad'], ['Rz', 'rad']];
tcpEl.innerHTML = tcpKeys.map(([k, u], i) => `<div><dt>${k}</dt><dd><span id="tcp${i}">0</span><span class="unit">${u}</span></dd></div>`).join('');

// buttons
$('g-open').onclick = () => run('gripper_open');
$('g-close').onclick = async () => {
  const r = await run('gripper_close');
  if (r && r.grasped_object) toast('Gripping ' + r.grasped_object);
};
$('home').onclick = () => run('move_to_named_position', { name: 'home' });
$('stop').onclick = () => run('stop', {}, 'Stopped');
$('unlock').onclick = () => run('unlock_protective_stop', {}, 'Protective stop cleared');
$('reset').onclick = () => run('reset_simulation', {}, 'Scene reset');
$('speed').oninput = () => { $('speed-out').textContent = $('speed').value + '%'; setFill($('speed')); };
$('speed').onchange = () => run('set_speed_slider', { fraction: +$('speed').value / 100 });
$('robot-name').addEventListener('change', () => run('set_appearance', { name: $('robot-name').value }));
$('robot-name').addEventListener('keydown', (e) => { if (e.key === 'Enter') e.target.blur(); });
$('collapse').onclick = () => $('pendant').classList.toggle('collapsed');

// demo: a pick & place written in URScript, built from the live scene
$('demo').onclick = async () => {
  const scene = await run('get_scene');
  if (!scene) return;
  const src = scene.objects.find((o) => o.id === 'cube-1') || scene.objects[0];
  if (!src) return toast('Add an object first', true);
  const dst = scene.objects.find((o) => o.id !== src.id && o.shape === 'cube');
  const onTable = src.position[2] < src.size_m[2] / 2 + 0.005;
  let place;
  if (dst && onTable) place = { x: dst.position[0], y: dst.position[1], z: dst.top_z + src.size_m[2] / 2, yaw: dst.yaw_deg };
  else {
    // single cube: hop between two spots on the mat, whichever is farther from it now
    const spots = [[-0.45, 0.18], [-0.45, 0.04]];
    const far = spots.reduce((a, b) => (Math.hypot(b[0] - src.position[0], b[1] - src.position[1]) > Math.hypot(a[0] - src.position[0], a[1] - src.position[1]) ? b : a));
    place = { x: far[0], y: far[1], z: src.size_m[2] / 2, yaw: 0 };
  }
  const P = (x, y, z, yaw) => {
    const rv = matToRotvec(downOrientation(yaw * Math.PI / 180));
    return `p[${[x, y, z, ...rv].map((v) => v.toFixed(4)).join(', ')}]`;
  };
  const [sx, sy, sz] = src.position;
  const script = [
    'def pick_and_place():',
    '  rq_set_force_norm(40)',
    '  rq_open()',
    `  movej(get_inverse_kin(${P(sx, sy, sz + 0.15, src.yaw_deg)}), a=1.4, v=1.05)`,
    `  movel(${P(sx, sy, sz + 0.002, src.yaw_deg)}, a=0.8, v=0.12)`,
    '  rq_close_and_wait()',
    `  movel(${P(sx, sy, sz + 0.15, src.yaw_deg)}, a=1.0, v=0.25)`,
    `  movej(get_inverse_kin(${P(place.x, place.y, place.z + 0.15, place.yaw)}), a=1.4, v=1.05)`,
    `  movel(${P(place.x, place.y, place.z + 0.004, place.yaw)}, a=0.8, v=0.1)`,
    '  rq_open_and_wait()',
    `  movel(${P(place.x, place.y, place.z + 0.12, place.yaw)}, a=1.0, v=0.25)`,
    '  movej([0, d2r(-90), d2r(90), d2r(-90), d2r(-90), 0], a=1.4, v=1.05)',
    '  textmsg("pick and place done")',
    'end',
  ].join('\n');
  const r = await run('run_urscript', { script });
  if (r) toast(`URScript program queued: ${r.queued_actions} actions, ${r.time_to_complete_s.toFixed(1)} s`);
};

// appearance
function swatches(el, presets, key, argName) {
  el.innerHTML = '';
  Object.entries(presets).forEach(([name, hex]) => {
    const b = document.createElement('button');
    b.className = 'swatch';
    b.style.setProperty('--c', hex);
    b.title = name.replace(/_/g, ' ');
    b.setAttribute('aria-label', (key === 'accent' ? 'Cap colour ' : 'Body colour ') + b.title);
    b.dataset.hex = hex;
    b.onclick = () => run('set_appearance', { [argName]: name });
    el.appendChild(b);
  });
}
swatches($('accents'), COLOR_PRESETS, 'accent', 'accent_color');
swatches($('bodies'), BODY_PRESETS, 'body', 'body_color');
$('accent-custom').addEventListener('change', (e) => run('set_appearance', { accent_color: e.target.value }));

document.querySelectorAll('[data-view]').forEach((b) => { b.onclick = () => setView(b.dataset.view); });
function toggle(id, initial, fn) {
  const b = $(id);
  b.setAttribute('aria-pressed', String(initial));
  b.onclick = () => { const v = b.getAttribute('aria-pressed') !== 'true'; b.setAttribute('aria-pressed', String(v)); fn(v); };
}
toggle('t-path', true, (v) => { showPath = v; pathLine.visible = v; targetMarker.visible = v && targetMarker.userData.has; });
toggle('t-grid', false, (v) => { env.grid.visible = v; });

/* ------------------------------------------- maintenance demo (scenario 2) */
// Only shown when the simulator runs in maintenance mode (npm run start:maintenance,
// npm run viewer:mimoe:maintenance) or the URL has ?maintenance=1. Scenario 1 never sees it.
const MAINT = cfg.maintenance === true || params.get('maintenance') === '1';
if (MAINT) {
  $('maint').hidden = false;
  const wearIn = $('m-wear');
  const showPct = () => { $('m-wear-out').textContent = wearIn.value + '%'; setFill(wearIn); };
  wearIn.addEventListener('input', showPct);
  showPct();
  const joint = () => $('m-joint').value;
  const label = () => $('m-joint').selectedOptions[0].textContent;
  const wearCall = async (body, msg) => {
    try { await link.wear(body); toast(msg); refreshMaint(); } catch (e) { toast(e.message, true); }
  };
  $('m-apply').onclick = () => wearCall({ joint: joint(), level: +wearIn.value }, `${label()}: wear set to ${wearIn.value}%`);
  $('m-ramp').onclick = () => {
    const over = +$('m-over').value;
    wearCall({ joint: joint(), ramp_to: +wearIn.value, over_s: over }, `${label()}: wear rising to ${wearIn.value}% over ${over >= 60 ? over / 60 + ' min' : over + ' s'}`);
  };
  $('m-reset').onclick = () => wearCall({ reset: true }, 'All joints back to healthy');
  $('m-joint').onchange = () => refreshMaint();

  let busy = false;
  async function refreshMaint() {
    if (busy || !link.online) return;
    busy = true;
    try {
      const [tele, wear] = await Promise.all([link.observe('get_joint_telemetry', { joint: joint() }), link.wear()]);
      const j = tele.joints[0];
      const extra = Math.abs(j.actual_current_a) - Math.abs(j.target_current_a);
      $('m-actual').textContent = Math.abs(j.actual_current_a).toFixed(2) + ' A';
      $('m-target').textContent = Math.abs(j.target_current_a).toFixed(2) + ' A';
      $('m-gap').textContent = (extra >= 0 ? '+' : '') + extra.toFixed(2) + ' A';
      $('m-gap').classList.toggle('hot', extra > 0.15);
      $('m-temp').textContent = j.temperature_c.toFixed(0) + ' °C';
      const w = wear.joints.find((x) => x.name === joint());
      $('m-note').textContent = w.ramp_s_left > 0
        ? `${label()} wear ${w.wear_pct}% → ${w.target_pct}% (${Math.ceil(w.ramp_s_left)} s left).`
        : `${label()} wear ${w.wear_pct}%. Agents only see the current it causes, never this setting.`;
    } catch (e) { /* simulator offline: the status bar already says so */ }
    busy = false;
  }
  setInterval(refreshMaint, 1000);
}

// endpoint footer
const mcpUrl = new URL(API.replace(/\/$/, '') + '/mcp', location.href).href;
$('mcp-url').textContent = mcpUrl;
$('mode').textContent = cfg.mode === 'mimoe-proxy' ? 'mimOE' : 'Local runtime';
$('copy-url').onclick = async () => {
  try { await navigator.clipboard.writeText(mcpUrl); toast('MCP URL copied'); } catch (e) { toast(mcpUrl); }
};

/* ------------------------------------------------------ state → UI */
const SRC = { mcp: 'MCP', urscript: 'URScript', panel: 'Panel', safety: 'Safety', api: 'API' };
let lastLogKey = '';
function renderLog(state) {
  const log = state.log || [];
  const key = log.length + ':' + (log.length ? log[log.length - 1].t : 0);
  if (key === lastLogKey) return;
  lastLogKey = key;
  const ol = $('log');
  if (!log.length) { ol.innerHTML = '<li><span class="empty">No commands yet. Connect an agent to the MCP URL below, or use the panel.</span></li>'; return; }
  ol.innerHTML = log.slice(-40).reverse().map((e) => {
    const time = new Date(e.t * 1000).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
    const esc = (s) => String(s).replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));
    const [name, ...rest] = e.cmd.split(' ');
    const args = rest.join(' ');
    return `<li class="${e.ok ? '' : 'fail'}"><span class="src ${e.src}">${SRC[e.src] || e.src}</span>` +
      `<span class="cmd"><strong>${esc(name)}</strong> ${esc(args === '{}' ? '' : args)}<small>${time}${e.msg ? ' — ' + esc(e.msg) : ''}</small></span></li>`;
  }).join('');
}

function updatePath(state) {
  const pts = [];
  let last = null;
  const now = link.now();
  for (const seg of state.segments || []) {
    if (seg.t0 + (seg.haltAt ?? seg.T) <= now) continue;
    if (seg.kind === 'joint') {
      for (let k = 0; k <= 24; k++) {
        const s = trapS(1, 0.25, k / 24);
        const q = seg.q0.map((a, i) => a + (seg.q1[i] - a) * s);
        last = fkTcp(q).p; pts.push(...last);
      }
    } else if (seg.kind === 'path') {
      const step = Math.max(1, Math.floor(seg.qs.length / 30));
      for (let k = 0; k < seg.qs.length; k += step) { last = fkTcp(seg.qs[k]).p; pts.push(...last); }
      last = fkTcp(seg.qs[seg.qs.length - 1]).p; pts.push(...last);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pts.length ? pts : [0, 0, 0, 0, 0, 0], 3));
  pathLine.geometry.dispose();
  pathLine.geometry = g;
  pathLine.computeLineDistances();
  pathLine.visible = showPath && pts.length > 3 && sceneMode !== 'tracking';
  targetMarker.userData.has = !!last;
  targetMarker.visible = showPath && !!last && sceneMode !== 'tracking';
  if (last) targetMarker.position.set(last[0], last[1], last[2]);
}

link.onChange((state) => {
  if (!state) return;
  lastState = state;
  const a = state.appearance;
  robot.setAppearance(a);
  document.documentElement.style.setProperty('--accent', a.accent);
  pathMat.color.set(a.accent);
  targetMarker.material.color.set(a.accent);
  if (document.activeElement !== $('robot-name')) $('robot-name').value = a.name;
  document.title = a.name + ' · cobot-sim';
  document.querySelectorAll('#accents .swatch').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.hex.toLowerCase() === a.accent.toLowerCase())));
  document.querySelectorAll('#bodies .swatch').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.hex.toLowerCase() === a.body.toLowerCase())));
  $('accent-custom').value = a.accent;
  const sp = Math.round(state.speedSlider * 100);
  if (document.activeElement !== $('speed')) { $('speed').value = sp; $('speed-out').textContent = sp + '%'; setFill($('speed')); }
  renderLog(state);
  updatePath(state);
});

let lastPending = -1;
function updateStatus(state, snap, t) {
  const st = $('status');
  let kind, text, sub = '';
  const endOf = (sg) => sg.t0 + (sg.haltAt ?? sg.T);
  const pending = state.segments.filter((sg) => endOf(sg) > t);
  const queued = pending.length;
  if (queued !== lastPending) { lastPending = queued; updatePath(state); }
  const remaining = queued ? Math.max(0, endOf(pending[queued - 1]) - t) : 0;
  if (!link.online) { kind = 'offline'; text = 'Simulator offline'; sub = 'Retrying ' + API; }
  else if (state.power !== 'on') { kind = 'off'; text = 'Powered off'; sub = 'Call power with action "on"'; }
  else if (state.safety !== 'NORMAL' || snap.predictedStop) { kind = 'stop'; text = 'Protective stop'; sub = state.fault || snap.predictedStop || ''; }
  else if (snap.moving || queued) { kind = 'running'; text = 'Running'; sub = `${queued} ${queued === 1 ? 'move' : 'moves'} queued, ${remaining.toFixed(1)} s left`; }
  else { kind = 'idle'; text = 'Idle'; sub = 'Ready for commands'; }
  if (st.dataset.kind !== kind) st.dataset.kind = kind;
  $('status-text').textContent = text;
  $('status-sub').textContent = sub;
  $('unlock').hidden = kind !== 'stop';
  if (sceneMode === 'tracking') robot.setStatusLight('off');
  else robot.setStatusLight(kind === 'stop' ? 'warn' : kind === 'off' || kind === 'offline' ? 'off' : kind === 'running' ? 'busy' : 'ok');
}

function updatePanel(state, snap, t) {
  updateStatus(state, snap, t);
  snap.q.forEach((v, i) => {
    const r = jointRows[i];
    if (r.dragging) return;
    const deg = v * 180 / Math.PI;
    r.input.value = deg;
    r.out.textContent = fmt(deg) + '°';
    setFill(r.input);
  });
  const pose = tToPose(fkTcp(snap.q));
  for (let i = 0; i < 6; i++) $('tcp' + i).textContent = i < 3 ? fmt(pose[i] * 1000, 1) : fmt(pose[i], 3);
  const wmm = snap.width * 1000;
  $('grip-width').textContent = wmm.toFixed(1) + ' mm';
  $('grip-gap').style.width = Math.max(2, wmm) + 'px';
  const go = $('grip-obj');
  go.textContent = snap.held ? 'Holding ' + snap.held.id : (snap.detected ? 'Object detected' : 'No object');
  go.className = snap.held ? 'holding' : '';
}

/* --------------------------------------------------------- frame loop */
const clock = new THREE.Clock();
let panelTick = 0;
function frame() {
  requestAnimationFrame(frame);
  const dt = clock.getDelta();
  if (lastState) {
    const t = link.now();
    const snap = sampleAt(lastState, t);
    robot.setJoints(snap.q);
    robot.setGripper(snap.width);
    objects.sync(snap.objects);
    panelTick += dt;
    if (panelTick > 0.05) { panelTick = 0; updatePanel(lastState, snap, t); }
    if (view === 'tool') {
      const T = fkTcp(snap.q);
      const tgt = V(T.p[0], T.p[1], T.p[2]);
      controls.target.lerp(tgt, 0.15);
      const desired = tgt.clone().add(new THREE.Vector3(0.28, 0.12, 0.3));
      camera.position.lerp(desired, 0.05);
    }
  }
  if (camAnim) {
    camAnim.t = Math.min(1, camAnim.t + dt / 0.9);
    const k = camAnim.t < 0.5 ? 4 * camAnim.t ** 3 : 1 - Math.pow(-2 * camAnim.t + 2, 3) / 2;
    camera.position.lerpVectors(camAnim.fromPos, camAnim.toPos, k);
    controls.target.lerpVectors(camAnim.fromTgt, camAnim.toTgt, k);
    if (camAnim.t >= 1) camAnim = null;
  }
  controls.update();
  composer.render();
}

window.addEventListener('resize', () => {
  const w = window.innerWidth, h = window.innerHeight;
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
  composer.setSize(w, h);
});

if (window.matchMedia('(max-width: 820px)').matches) {
  camera.position.copy(V(0.9, -1.6, 0.75));
}
/* ------------------------------------------------ camera-tracking scene */
// Distinct, well-separated hues for the joint caps (none of them near chroma green or blue).
// Placed so all five are visible to a camera looking at the arm from the front (perpendicular to the arm plane).
const MARKERS = [
  { joint: 'Shoulder', color: '#e3262e' },
  { joint: 'Elbow', color: '#ffd200' },
  { joint: 'Wrist 1', color: '#1f4fff' },
  { joint: 'Wrist 2', color: '#ff00c8' },
  { joint: 'Tool', color: '#ff7a00' },
];
const store = {
  get(k) { try { return localStorage.getItem('cobot-sim.' + k); } catch (e) { return null; } },
  set(k, v) { try { localStorage.setItem('cobot-sim.' + k, v); } catch (e) { /* storage unavailable */ } },
};
let sceneMode = params.get('scene') || store.get('scene') || 'studio';
let backdrop = params.get('backdrop') || store.get('backdrop') || 'green';
let markersOn = (params.get('markers') ?? store.get('markers') ?? '1') !== '0';

const bdEl = $('backdrops');
Object.entries(BACKDROPS).forEach(([name, hex]) => {
  const b = document.createElement('button');
  b.className = 'swatch';
  b.style.setProperty('--c', hex);
  b.title = name + ' backdrop';
  b.setAttribute('aria-label', name + ' backdrop');
  b.dataset.bd = name;
  b.onclick = () => { backdrop = name; store.set('backdrop', name); applyScene(); };
  bdEl.appendChild(b);
});

function applyScene() {
  const tracking = sceneMode === 'tracking';
  document.body.classList.toggle('tracking', tracking);
  env.setMode(sceneMode, backdrop);
  robot.setTracking(tracking, tracking && markersOn ? MARKERS.map((m) => m.color) : null);
  if (lastState) robot.setAppearance(lastState.appearance);
  pathLine.visible = !tracking && showPath && (pathLine.geometry.attributes.position?.count || 0) > 1;
  targetMarker.visible = !tracking && showPath && !!targetMarker.userData.has;
  document.querySelectorAll('[data-scene]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.scene === sceneMode)));
  document.querySelectorAll('#backdrops .swatch').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.bd === backdrop)));
  $('t-markers').setAttribute('aria-pressed', String(markersOn));
  const legend = $('legend');
  legend.hidden = !(tracking && markersOn);
  legend.innerHTML = MARKERS.map((m) => `<span><i style="background:${m.color}"></i>${m.joint}</span>`).join('');
}
document.querySelectorAll('[data-scene]').forEach((b) => {
  b.onclick = () => { sceneMode = b.dataset.scene; store.set('scene', sceneMode); applyScene(); };
});
$('t-markers').onclick = () => { markersOn = !markersOn; store.set('markers', markersOn ? '1' : '0'); applyScene(); };

function setUiHidden(hidden) {
  document.body.classList.toggle('ui-hidden', hidden);
  if (hidden) toast('Panels hidden. Press H to show them again.');
}
$('hide-ui').onclick = () => setUiHidden(true);
window.addEventListener('keydown', (e) => {
  if ((e.key === 'h' || e.key === 'H') && !/input|textarea/i.test(document.activeElement.tagName)) {
    setUiHidden(!document.body.classList.contains('ui-hidden'));
  }
});
if (params.get('ui') === '0') document.body.classList.add('ui-hidden');

link.start(120);
applyScene();
setView(VIEWS[params.get('view')] ? params.get('view') : 'hero');
if (!params.get('view')) camAnim = null;
else { camera.position.copy(VIEWS[params.get('view')].pos); controls.target.copy(VIEWS[params.get('view')].target); camAnim = null; }
frame();
window.__cobot = { link, robot, camera, controls, ROBOT_MODEL };
