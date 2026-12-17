/**
 * Joint telemetry: motor current, torque and temperature for every joint.
 *
 * A real UR controller reports these per joint (RTDE `actual_current`,
 * `target_current`, `joint_temperatures`). The simulator has no motors, so it
 * works them out from what it does know at any instant:
 *
 *   - the arm's pose          → how much each joint must hold against gravity
 *   - the motion plan         → joint speed and acceleration (friction, inertia)
 *   - the gripper and payload → extra weight at the tool
 *
 * target current = what a healthy joint needs for that pose and motion.
 * actual current = target + simulated wear on that joint + a little sensor noise.
 *
 * Wear is a simulator-only setting (see setWear), used to demonstrate
 * preventive maintenance: it slowly raises one joint's current, like a worn
 * bearing or gearbox adds friction. Telemetry never reports the wear setting
 * itself, just as a real arm can't report how worn it is.
 *
 * Pure functions of (state, t): no loop, same as the rest of the simulator.
 * The numbers are realistic in size for a UR5e-class arm, not a calibrated
 * model of one.
 */
import { round, vSub, vScale, vCross, vDot, mCol, tApply, clamp } from './math.js';
import { ROBOT_MODEL } from './model.js';
import { fkFrames, fkTcp } from './kinematics.js';
import { sampleAt, nowSec } from './robot.js';

var M = ROBOT_MODEL;
var NAMES = ['base', 'shoulder', 'elbow', 'wrist1', 'wrist2', 'wrist3'];
var LABELS = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'];

// UR5e-class figures (kg, Nm per A, A, kg·m², Nm·s/rad, Nm)
var LINK_MASS = [3.761, 8.058, 2.846, 1.37, 1.3, 0.365];
var GRIPPER_MASS = 0.925;
var OBJECT_DENSITY = 2700;            // treat table objects as aluminium
var TORQUE_PER_AMP = [13.5, 13.5, 13.5, 4.0, 4.0, 4.0];
var IDLE_CURRENT = [0.25, 0.30, 0.25, 0.12, 0.12, 0.10];
var INERTIA = [1.8, 2.6, 0.9, 0.12, 0.10, 0.04];
var VISCOUS = [2.0, 2.4, 1.6, 0.4, 0.4, 0.25];
var COULOMB = [2.5, 3.0, 2.0, 0.6, 0.6, 0.4];
var GRAVITY = [0, 0, -9.81];

// How much a fully worn joint (wear = 1) adds: amps at standstill + amps per rad/s
var WEAR_STATIC_A = 0.45;
var WEAR_SPEED_A = 1.2;
var AMBIENT_C = 30;

/* ------------------------------------------------------------ joints */

export function jointIndexOf(j) {
  if (typeof j === 'number' && j >= 0 && j <= 5 && Math.floor(j) === j) return j;
  if (typeof j === 'string') {
    var s = j.toLowerCase().replace(/[\s_-]/g, '');
    for (var i = 0; i < 6; i++) if (NAMES[i] === s) return i;
    if (/^[0-5]$/.test(s)) return Number(s);
  }
  throw new Error('joint must be 0-5 or one of ' + NAMES.join(', '));
}

/* -------------------------------------------------------------- wear */

/** Wear level (0..1) of joint i at time t, following any ramp in progress. */
export function wearAt(state, i, t) {
  var w = state.wear && state.wear[NAMES[i]];
  if (!w) return 0;
  if (w.dur > 0 && t < w.t0 + w.dur) {
    var k = clamp((t - w.t0) / w.dur, 0, 1);
    return w.from + (w.to - w.from) * k;
  }
  return w.to;
}

/**
 * Simulator-only control (not an MCP tool): set or ramp a joint's wear.
 *   { joint, level }                 jump to level (0-100 %)
 *   { joint, ramp_to, over_s }       change gradually from the current level
 *   { joint, reset: true }           this joint back to 0
 *   { reset: true }                  every joint back to 0
 * Returns describeWear().
 */
export function setWear(state, spec, t) {
  var s = spec || {};
  if (!state.wear) state.wear = {};
  if (s.reset && (s.joint === undefined || s.joint === null || s.joint === '')) {
    state.wear = {};
  } else {
    var i = jointIndexOf(s.joint);
    var name = NAMES[i];
    if (s.reset) {
      delete state.wear[name];
    } else {
      var pct = s.ramp_to !== undefined ? s.ramp_to : s.level;
      var to = Number(pct);
      if (!isFinite(to)) throw new Error('level (or ramp_to) must be a number from 0 to 100');
      to = clamp(to, 0, 100) / 100;
      var over = s.ramp_to !== undefined ? Number(s.over_s || 0) : 0;
      if (!isFinite(over) || over < 0) throw new Error('over_s must be 0 or more seconds');
      state.wear[name] = { from: wearAt(state, i, t), to: to, t0: t, dur: Math.min(over, 3600) };
    }
  }
  state.rev = (state.rev || 0) + 1;
  return describeWear(state, t);
}

export function describeWear(state, t) {
  var joints = [];
  for (var i = 0; i < 6; i++) {
    var w = state.wear && state.wear[NAMES[i]];
    joints.push({
      index: i,
      name: NAMES[i],
      label: LABELS[i],
      wear_pct: round(wearAt(state, i, t) * 100, 1),
      target_pct: w ? round(w.to * 100, 1) : 0,
      ramp_s_left: w && w.dur > 0 ? round(Math.max(0, w.t0 + w.dur - t), 1) : 0,
    });
  }
  return { joints: joints, note: 'Simulator-only setting. Raises the chosen joint\'s motor current like a worn bearing or gearbox.' };
}

/* ---------------------------------------------------------- physics */

function heldMass(snap) {
  if (!snap.held) return 0;
  for (var i = 0; i < snap.objects.length; i++) {
    var ob = snap.objects[i];
    if (ob.id === snap.held.id) return ob.size[0] * ob.size[1] * ob.size[2] * OBJECT_DENSITY;
  }
  return 0;
}

/** Gravity torque on each joint for pose q, with `payload` kg at the TCP. */
function gravityTorques(q, payload) {
  var F = fkFrames(q);
  var tcp = fkTcp(q).p;
  // point masses: each link at the middle of its two joint frames, gripper half way to the TCP
  var bodies = [];
  for (var j = 0; j < 6; j++) {
    bodies.push({ from: j, m: LINK_MASS[j], c: vScale([F[j].p[0] + F[j + 1].p[0], F[j].p[1] + F[j + 1].p[1], F[j].p[2] + F[j + 1].p[2]], 0.5) });
  }
  bodies.push({ from: 5, m: GRIPPER_MASS, c: tApply(F[6], [0, 0, M.tcpOffset[2] / 2]) });
  if (payload > 0) bodies.push({ from: 5, m: payload, c: tcp });

  var tau = [];
  for (var i = 0; i < 6; i++) {
    var axis = mCol(F[i].R, 2);
    var o = F[i].p;
    var s = 0;
    for (var b = 0; b < bodies.length; b++) {
      if (bodies[b].from < i) continue;
      s += vDot(vCross(vSub(bodies[b].c, o), vScale(GRAVITY, bodies[b].m)), axis);
    }
    tau.push(-s); // the motor holds against gravity
  }
  return tau;
}

// Repeatable pseudo-noise in [-1, 1] for (time, joint)
function noise(t, i, salt) {
  var x = Math.sin(t * 12.9898 + i * 78.233 + (salt || 0) * 37.719) * 43758.5453;
  return (x - Math.floor(x)) * 2 - 1;
}

function sign(v) { return v < 0 ? -1 : 1; }

// Hyperbolic tangent written out: the built-in one is ES2015, and mimOE's
// JavaScript engine (Duktape, ES5) doesn't have it.
function tanh(x) {
  if (x > 20) return 1;
  if (x < -20) return -1;
  var e = Math.exp(2 * x);
  return (e - 1) / (e + 1);
}

/**
 * Telemetry for every joint at time t (default: now).
 * Shape follows a real controller's RTDE fields, plus readable names.
 */
export function jointTelemetry(state, t) {
  var now = t !== undefined ? t : nowSec();
  var dt = 0.04;
  var s0 = sampleAt(state, now - dt);
  var s1 = sampleAt(state, now);
  var s2 = sampleAt(state, now + dt);
  var payload = heldMass(s1);
  var tauG = gravityTorques(s1.q, payload);
  var powered = state.power === 'on';
  var joints = [];

  for (var i = 0; i < 6; i++) {
    var qd = (s2.q[i] - s0.q[i]) / (2 * dt);
    var qdd = (s2.q[i] - 2 * s1.q[i] + s0.q[i]) / (dt * dt);
    var friction = VISCOUS[i] * qd + COULOMB[i] * tanh(qd / 0.02);
    var torque = powered ? tauG[i] + INERTIA[i] * qdd + friction : 0;
    var target = powered ? torque / TORQUE_PER_AMP[i] + sign(torque) * IDLE_CURRENT[i] : 0;

    var w = wearAt(state, i, now);
    var extra = powered ? w * (WEAR_STATIC_A + WEAR_SPEED_A * Math.abs(qd)) : 0;
    var jitter = powered ? noise(now, i, 1) * (0.008 + 0.004 * Math.abs(target)) : 0;
    var actual = target + sign(target) * extra + jitter;

    var temp = AMBIENT_C + (powered ? 3.2 * Math.abs(target) + 22 * w : 0) + noise(Math.floor(now / 5), i, 2) * 0.3;

    joints.push({
      index: i,
      name: NAMES[i],
      label: LABELS[i],
      position_deg: round(s1.q[i] * 180 / Math.PI, 2),
      velocity_deg_s: round(qd * 180 / Math.PI, 2),
      target_current_a: round(target, 3),
      actual_current_a: round(actual, 3),
      torque_nm: round(torque, 2),
      temperature_c: round(temp, 1),
    });
  }

  return {
    robot: state.appearance && state.appearance.name,
    time: round(now, 3),
    robot_mode: !powered ? 'POWER_OFF' : (s1.moving || state.segments.length ? 'RUNNING' : 'IDLE'),
    is_moving: !!s1.moving,
    holding: s1.held ? s1.held.id : null,
    payload_kg: round(payload, 3),
    joints: joints,
    units: { current: 'A', torque: 'Nm', temperature: '°C', position: 'deg', velocity: 'deg/s' },
    note: 'target_current_a is what a healthy joint needs for this pose and motion; actual_current_a is what the motor draws. A growing gap means extra friction (wear).',
  };
}

export { NAMES as TELEMETRY_JOINT_NAMES };
