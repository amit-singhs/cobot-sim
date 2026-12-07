/**
 * Robot controller simulation.
 *
 * The whole simulator state is a plain JSON object, so it can be stored in the
 * mimOE key/value storage between serverless invocations, sent to the 3D
 * viewer, and evaluated identically everywhere.
 *
 * Motion model
 *  - Every command is planned up-front into a "segment" (joint move, sampled
 *    linear path, gripper action or wait) and appended to a motion queue, the
 *    same way a UR program executes its moves one after another.
 *  - Segments carry absolute start times. The arm pose at any instant is a pure
 *    function of (state, time): `sampleAt(state, t)`. The server never needs a
 *    running loop and the viewer can animate at 60 fps from the same data.
 *  - Collisions with the table, the robot base and scene objects are detected
 *    while planning; the segment is cut at the moment of contact and the robot
 *    enters PROTECTIVE_STOP when that moment is reached, like a real cobot.
 */
import {
  DEG, clamp, round, roundArr, toDeg, toRad, vLen, vSub, vAdd, vLerp,
  mMul, mT, mVec, rotZ, mAngleBetween,
  tCompose, tInverse, tApply, tClone, poseToT, tToPose, tToPq, pqToT,
  quatFromMat, matFromQuat, quatSlerp, matToRpy, rpyToMat,
} from './math.js';
import { ROBOT_MODEL } from './model.js';
import { fkFrames, fkTcp, inverseKinematics } from './kinematics.js';
import { trapezoid, trapS } from './trajectory.js';

var M = ROBOT_MODEL;
var G = M.gripper;
var MAX_QUEUE = 64;
var GRAVITY = 9.81;

export var COLOR_PRESETS = {
  teal: '#0e9aa7',
  ur_blue: '#3d8fd6',
  safety_orange: '#ff6a13',
  signal_red: '#d7263d',
  industrial_yellow: '#f4b400',
  lime: '#7cb518',
  violet: '#7b4fd6',
  magenta: '#d63c8f',
  graphite: '#3b3f45',
  white: '#f2f2f0',
};

export var BODY_PRESETS = {
  white: '#eeeeeb',
  pearl: '#e4e1da',
  graphite: '#4a4e55',
  black: '#26282c',
};

export function nowSec() { return Date.now() / 1000; }

/* ======================================================== initial state */

export function defaultObjects() {
  return [
    { id: 'cube-1', shape: 'cube', size: [0.05, 0.05, 0.05], color: '#0e9aa7', p: [-0.45, 0.18, 0.025], q: [0, 0, 0, 1] },
    { id: 'cube-2', shape: 'cube', size: [0.04, 0.04, 0.04], color: '#ff6a13', p: [-0.30, 0.30, 0.02], q: [0, 0, 0.2588, 0.9659] },
    { id: 'cylinder-1', shape: 'cylinder', size: [0.045, 0.045, 0.07], color: '#8e9399', p: [-0.55, -0.05, 0.035], q: [0, 0, 0, 1] },
  ];
}

export function resolveColor(c, presets, fallback) {
  if (!c) return fallback;
  var key = String(c).toLowerCase().replace(/[\s-]/g, '_');
  if (presets[key]) return presets[key];
  if (/^#?[0-9a-f]{6}$/i.test(String(c))) return String(c).charAt(0) === '#' ? String(c) : '#' + c;
  return null;
}

export function createInitialState(opts) {
  var o = opts || {};
  var t = o.time !== undefined ? o.time : nowSec();
  return {
    schema: 2,
    rev: 1,
    appearance: {
      name: o.name || 'Cobot-1',
      accent: resolveColor(o.accent, COLOR_PRESETS, COLOR_PRESETS.teal) || COLOR_PRESETS.teal,
      body: resolveColor(o.body, BODY_PRESETS, BODY_PRESETS.white) || BODY_PRESETS.white,
    },
    power: 'on',
    safety: 'NORMAL',
    fault: null,
    speedSlider: 1.0,
    gripperCfg: { activated: true, speedPct: 60, forcePct: 50 },
    base: {
      t: t,
      q: toRad(M.namedPositions.home),
      width: G.strokeM,
      detected: false,
      held: null,
      objects: o.objects || defaultObjects(),
    },
    segments: [],
    seq: 0,
    log: [],
  };
}

/* ============================================================ snapshots */

function cloneSnap(s) {
  return {
    t: s.t,
    q: s.q.slice(),
    width: s.width,
    detected: s.detected,
    held: s.held ? { id: s.held.id, offset: tClone(s.held.offset) } : null,
    objects: s.objects.map(function (ob) {
      return { id: ob.id, shape: ob.shape, size: ob.size.slice(), color: ob.color, p: ob.p.slice(), q: ob.q.slice() };
    }),
  };
}

function findObj(snap, id) {
  for (var i = 0; i < snap.objects.length; i++) if (snap.objects[i].id === id) return snap.objects[i];
  return null;
}

function halfExtents(ob) {
  if (ob.shape === 'cylinder') return [ob.size[0] / 2, ob.size[0] / 2, ob.size[2] / 2];
  return [ob.size[0] / 2, ob.size[1] / 2, ob.size[2] / 2];
}

/** Half extents of an oriented box projected on the axes of frame R. */
function projectedHalf(Rrel, h) {
  var out = [0, 0, 0];
  for (var k = 0; k < 3; k++) {
    out[k] = Math.abs(Rrel[k][0]) * h[0] + Math.abs(Rrel[k][1]) * h[1] + Math.abs(Rrel[k][2]) * h[2];
  }
  return out;
}

function segEnd(seg) {
  return seg.t0 + (seg.haltAt !== undefined && seg.haltAt !== null ? seg.haltAt : seg.T);
}

/* ===================================================== segment evaluation */

function evalArm(seg, tau) {
  if (seg.kind === 'joint') {
    var s = trapS(seg.T, seg.ta, tau);
    var q = [];
    for (var i = 0; i < 6; i++) q.push(seg.q0[i] + (seg.q1[i] - seg.q0[i]) * s);
    return q;
  }
  if (seg.kind === 'path') {
    var n = seg.qs.length;
    var x = tau / seg.dt;
    if (x <= 0) return seg.qs[0].slice();
    if (x >= n - 1) return seg.qs[n - 1].slice();
    var k = Math.floor(x);
    var f = x - k;
    var a = seg.qs[k], b = seg.qs[k + 1];
    var out = [];
    for (var j = 0; j < 6; j++) out.push(a[j] + (b[j] - a[j]) * f);
    return out;
  }
  return null;
}

/** Applies a segment up to local time tau (or fully) to a snapshot copy. */
function applySegment(snap, seg, tau) {
  var s = cloneSnap(snap);
  var full = tau === undefined || tau >= (seg.haltAt !== undefined && seg.haltAt !== null ? seg.haltAt : seg.T);
  var tt = full ? (seg.haltAt !== undefined && seg.haltAt !== null ? seg.haltAt : seg.T) : Math.max(0, tau);

  if (seg.kind === 'joint' || seg.kind === 'path') {
    s.q = evalArm(seg, tt);
  } else if (seg.kind === 'gripper') {
    var mt = seg.moveT > 0 ? clamp(tt / seg.moveT, 0, 1) : 1;
    s.width = seg.w0 + (seg.w1 - seg.w0) * mt;
    if (seg.release && tt >= seg.release.tau) {
      s.held = null;
      s.detected = false;
      var ob = findObj(s, seg.release.id);
      if (ob) {
        var ft = tt - seg.release.tau;
        if (ft >= seg.release.fall) {
          ob.p = seg.release.to.p.slice();
          ob.q = seg.release.to.q.slice();
        } else {
          var k = seg.release.fall > 0 ? ft / seg.release.fall : 1;
          ob.p = vLerp(seg.release.from.p, seg.release.to.p, k * k);
          ob.q = quatSlerp(seg.release.from.q, seg.release.to.q, k);
        }
      }
    }
    if (full) {
      s.detected = seg.detected;
      if (seg.grasp) s.held = { id: seg.grasp.id, offset: tClone(seg.grasp.offset) };
    }
  }
  s.t = seg.t0 + tt;
  return s;
}

/** Resolve held object world pose from the arm pose. */
function resolveHeld(snap) {
  if (!snap.held) return snap;
  var ob = findObj(snap, snap.held.id);
  if (ob) {
    var T = tCompose(fkTcp(snap.q), snap.held.offset);
    var pq = tToPq(T);
    ob.p = pq.p;
    ob.q = pq.q;
  }
  return snap;
}

/* ================================================== time advance / sample */

/** Commits finished segments into the base snapshot (mutates state). */
export function advance(state, t) {
  var changed = false;
  while (state.segments.length && segEnd(state.segments[0]) <= t) {
    var seg = state.segments.shift();
    state.base = resolveHeld(applySegment(state.base, seg));
    changed = true;
    if (seg.haltAt !== undefined && seg.haltAt !== null) {
      state.safety = 'PROTECTIVE_STOP';
      state.fault = seg.fault;
      state.segments = [];
      pushLog(state, 'safety', 'PROTECTIVE STOP', false, seg.fault);
    }
  }
  if (changed) state.rev++;
  return state;
}

/** Pure: full snapshot of the robot & scene at time t (does not mutate). */
export function sampleAt(state, t) {
  var snap = state.base;
  var moving = false;
  var active = null;
  var predictedStop = null;
  for (var i = 0; i < state.segments.length; i++) {
    var seg = state.segments[i];
    if (t >= segEnd(seg)) {
      snap = resolveHeld(applySegment(snap, seg));
      if (seg.haltAt !== undefined && seg.haltAt !== null) { predictedStop = seg.fault; break; }
      continue;
    }
    if (t > seg.t0) {
      snap = resolveHeld(applySegment(snap, seg, t - seg.t0));
      moving = seg.kind !== 'wait';
      active = seg;
    }
    break;
  }
  if (snap === state.base) snap = resolveHeld(cloneSnap(state.base));
  snap.moving = moving;
  snap.activeKind = active ? active.kind : null;
  snap.predictedStop = predictedStop;
  return snap;
}

/** Pure: snapshot after every queued segment has finished. */
export function planEnd(state) {
  var snap = state.base;
  var fault = null;
  var t = state.base.t;
  for (var i = 0; i < state.segments.length; i++) {
    var seg = state.segments[i];
    snap = resolveHeld(applySegment(snap, seg));
    t = segEnd(seg);
    if (seg.haltAt !== undefined && seg.haltAt !== null) { fault = seg.fault; break; }
  }
  if (snap === state.base) snap = resolveHeld(cloneSnap(state.base));
  snap.endTime = t;
  snap.pendingFault = fault;
  return snap;
}

export function queueRemaining(state, t) {
  if (!state.segments.length) return 0;
  return Math.max(0, segEnd(state.segments[state.segments.length - 1]) - t);
}

/* ============================================================== logging */

export function pushLog(state, source, cmd, ok, msg) {
  state.log.push({ t: round(nowSec(), 3), src: source, cmd: cmd, ok: ok, msg: msg ? String(msg).slice(0, 240) : '' });
  if (state.log.length > 80) state.log.splice(0, state.log.length - 80);
}

/* ======================================================= collision model */

function collisionCheck(q, width, snap) {
  var F = fkFrames(q);
  var Ttcp = tCompose(F[6], { R: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], p: M.tcpOffset });
  var pts = [
    { p: tApply(F[2], [0, 0, 0.0]), r: 0.058, name: 'elbow' },
    { p: tApply(F[2], [0, 0, 0.14]), r: 0.058, name: 'elbow' },
    { p: tApply(F[3], [0, 0, 0.0]), r: 0.046, name: 'wrist 1' },
    { p: tApply(F[3], [0, 0, 0.09]), r: 0.046, name: 'wrist 1' },
    { p: F[4].p, r: 0.046, name: 'wrist 2' },
    { p: F[5].p, r: 0.046, name: 'wrist 3' },
    { p: F[6].p, r: 0.04, name: 'tool flange' },
  ];
  var hw = width / 2;
  var gripperPts = [
    [0.034, 0.042, 0.085], [-0.034, 0.042, 0.085], [0.034, -0.042, 0.085], [-0.034, -0.042, 0.085],
  ];
  for (var g = 0; g < gripperPts.length; g++) {
    pts.push({ p: tApply(F[6], gripperPts[g]), r: 0.006, name: 'gripper body', grip: true });
  }
  var tips = [
    [0.011, hw + 0.006, 0.021], [-0.011, hw + 0.006, 0.021], [0.011, -hw - 0.006, 0.021], [-0.011, -hw - 0.006, 0.021],
    [0.011, hw + 0.012, 0.0], [-0.011, -hw - 0.012, 0.0],
  ];
  for (var k = 0; k < tips.length; k++) {
    pts.push({ p: tApply(Ttcp, tips[k]), r: 0.003, name: 'gripper finger', grip: true });
  }

  for (var i = 0; i < pts.length; i++) {
    var P = pts[i];
    if (P.p[2] - P.r < -0.0005) {
      return 'Collision: ' + P.name + ' contacted the table surface.';
    }
    if (i >= 4) {
      var rxy = Math.sqrt(P.p[0] * P.p[0] + P.p[1] * P.p[1]);
      if (rxy < 0.078 + P.r && P.p[2] < 0.24) return 'Self-collision: ' + P.name + ' hit the robot base.';
    }
  }

  // Scene objects (not the held one)
  for (var o = 0; o < snap.objects.length; o++) {
    var ob = snap.objects[o];
    if (snap.held && snap.held.id === ob.id) continue;
    var To = pqToT(ob);
    var Tinv = tInverse(To);
    var h = halfExtents(ob);
    for (var j = 0; j < pts.length; j++) {
      var lp = tApply(Tinv, pts[j].p);
      var r = pts[j].r;
      if (Math.abs(lp[0]) < h[0] + r && Math.abs(lp[1]) < h[1] + r && Math.abs(lp[2]) < h[2] + r) {
        return 'Collision: ' + pts[j].name + ' hit object "' + ob.id + '".';
      }
    }
  }

  // Held payload against the table
  if (snap.held) {
    var hob = findObj(snap, snap.held.id);
    if (hob) {
      var Tw = tCompose(Ttcp, snap.held.offset);
      var ph = projectedHalf(Tw.R, halfExtents(hob));
      if (Tw.p[2] - ph[2] < -0.0005) return 'Collision: the held object "' + hob.id + '" was pushed into the table.';
    }
  }
  return null;
}

/* ============================================================== planning */

function ensureCanMove(state, end) {
  if (state.power !== 'on') throw new Error('Robot is powered off. Call power with action "on" first.');
  if (state.safety !== 'NORMAL') {
    throw new Error('Robot is in ' + state.safety + (state.fault ? ' (' + state.fault + ')' : '') +
      '. Call unlock_protective_stop before sending new motion.');
  }
  if (end.pendingFault) {
    throw new Error('A queued motion will end in a protective stop (' + end.pendingFault + '). Call stop first, then plan a safe path.');
  }
  if (state.segments.length >= MAX_QUEUE) throw new Error('Motion queue is full (' + MAX_QUEUE + ' moves). Wait or call stop.');
}

function checkLimits(q) {
  for (var i = 0; i < 6; i++) {
    var J = M.joints[i];
    if (q[i] < J.min - 1e-9 || q[i] > J.max + 1e-9) {
      throw new Error('Joint ' + J.urName + ' target ' + round(q[i] / DEG, 1) + '° is outside its limit [' +
        round(J.min / DEG) + '°, ' + round(J.max / DEG) + '°].');
    }
  }
}

function enqueue(state, seg, t) {
  var lastEnd = state.segments.length ? segEnd(state.segments[state.segments.length - 1]) : t;
  seg.t0 = Math.max(t, lastEnd);
  state.seq = (state.seq || 0) + 1;
  seg.id = state.seq;
  state.segments.push(seg);
  state.rev++;
  return seg;
}

function scanCollisions(seg, end, widthAt, samples) {
  for (var i = 0; i < samples.length; i++) {
    var tau = samples[i].tau;
    var msg = collisionCheck(samples[i].q, widthAt, end);
    if (msg) {
      var prev = i > 0 ? samples[i - 1].tau : 0;
      seg.haltAt = Math.max(0, prev);
      seg.fault = msg;
      return msg;
    }
    if (tau >= seg.T) break;
  }
  return null;
}

function motionResult(state, seg, end, warnings, t) {
  var qEnd = evalArm(seg, seg.haltAt !== undefined && seg.haltAt !== null ? seg.haltAt : seg.T);
  var res = {
    accepted: true,
    motion_id: seg.id,
    type: seg.kind === 'joint' ? 'movej' : 'movel',
    starts_in_s: round(Math.max(0, seg.t0 - t), 3),
    duration_s: round(seg.T, 3),
    queue_length: state.segments.length,
    target_joints_deg: roundArr(toDeg(qEnd), 2),
    target_tcp_pose: roundArr(tToPose(fkTcp(qEnd)), 4),
  };
  if (seg.fault) {
    res.warning = 'PROTECTIVE STOP predicted after ' + round(seg.haltAt, 2) + ' s: ' + seg.fault;
  }
  if (warnings && warnings.length) res.notes = warnings;
  return res;
}

/** movej: joint-space move, all joints start & stop together (synchronised trapezoid). */
export function planMoveJ(state, qTarget, opts, t) {
  var o = opts || {};
  var end = planEnd(state);
  ensureCanMove(state, end);
  checkLimits(qTarget);
  var warnings = [];
  var slider = state.speedSlider;
  var v = (o.v || M.defaults.movej.v);
  var a = (o.a || M.defaults.movej.a);
  if (v > M.joints[0].maxSpeed) { warnings.push('v clamped to joint max speed ' + round(M.joints[0].maxSpeed, 3) + ' rad/s'); v = M.joints[0].maxSpeed; }
  if (a > M.joints[0].maxAccel) { a = M.joints[0].maxAccel; }
  v *= slider; a *= slider * slider;

  var Dmax = 0;
  for (var i = 0; i < 6; i++) Dmax = Math.max(Dmax, Math.abs(qTarget[i] - end.q[i]));
  var prof = trapezoid(Dmax, v, a);
  var minProf = trapezoid(Dmax, M.joints[0].maxSpeed, M.joints[0].maxAccel);
  var T = prof.T, ta = prof.ta;
  if (o.t && o.t > 0) {
    if (o.t < minProf.T) {
      warnings.push('Requested t=' + o.t + ' s is faster than the joints allow; using ' + round(minProf.T, 3) + ' s.');
      T = minProf.T; ta = minProf.ta;
    } else {
      T = o.t;
      ta = Math.min(T / 2, Math.max(T * 0.15, prof.ta * (T / Math.max(prof.T, 1e-6))));
    }
  }
  if (T < 1e-6) {
    T = 0.02; ta = 0.01;
  }
  var seg = { kind: 'joint', q0: roundArr(end.q, 7), q1: roundArr(qTarget, 7), T: T, ta: ta };

  var n = clamp(Math.ceil(T / 0.02), 10, 400);
  var samples = [];
  for (var k = 1; k <= n; k++) {
    var tau = T * k / n;
    samples.push({ tau: tau, q: evalArm(seg, tau) });
  }
  scanCollisions(seg, end, end.width, samples);
  enqueue(state, seg, t);
  return motionResult(state, seg, end, warnings, t);
}

/** movel: straight-line TCP motion with orientation slerp, solved with IK along the path. */
export function planMoveL(state, Ttarget, opts, t) {
  var o = opts || {};
  var end = planEnd(state);
  ensureCanMove(state, end);
  var warnings = [];
  var slider = state.speedSlider;
  var v = o.v || M.defaults.movel.v;
  var a = o.a || M.defaults.movel.a;
  if (v > M.defaults.maxTcpSpeed) { warnings.push('v clamped to max TCP speed ' + M.defaults.maxTcpSpeed + ' m/s'); v = M.defaults.maxTcpSpeed; }
  v *= slider; a *= slider * slider;

  var T0 = fkTcp(end.q);
  var dist = vLen(vSub(Ttarget.p, T0.p));
  var ang = mAngleBetween(T0.R, Ttarget.R);
  var vAng = Math.min(v * 4, M.defaults.maxTcpAngularSpeed);
  var pl = trapezoid(dist, v, a);
  var pa = trapezoid(ang, vAng, a * 4);
  var prof = pl.T >= pa.T ? pl : pa;
  var T = Math.max(prof.T, 0.02);
  var ta = prof.ta;
  if (o.t && o.t > 0 && o.t > T) { ta = Math.min(o.t / 2, ta * o.t / T); T = o.t; }

  // check target reachable first (clear error message)
  var ikEnd = inverseKinematics(Ttarget, end.q);
  if (!ikEnd.solutions.length) throw new Error('movel target unreachable: ' + ikEnd.reason);

  var q0 = quatFromMat(T0.R), q1 = quatFromMat(Ttarget.R);
  var attempt, qs, dt;
  for (attempt = 0; attempt < 5; attempt++) {
    var n = clamp(Math.ceil(T / 0.02), 2, 600);
    dt = T / n;
    qs = [end.q.slice()];
    var prev = end.q;
    var worst = 0, worstJoint = 0;
    for (var k = 1; k <= n; k++) {
      var s = trapS(T, ta, k * dt);
      var Tk = { R: matFromQuat(quatSlerp(q0, q1, s)), p: vLerp(T0.p, Ttarget.p, s) };
      var ik = inverseKinematics(Tk, prev);
      if (!ik.solutions.length) {
        throw new Error('movel path leaves the workspace at ' + Math.round(s * 100) + '% of the way (' + ik.reason +
          ') Use movej or choose a different path.');
      }
      var qk = ik.solutions[0];
      for (var j = 0; j < 6; j++) {
        var rate = Math.abs(qk[j] - prev[j]) / dt;
        if (rate > worst) { worst = rate; worstJoint = j; }
      }
      qs.push(roundArr(qk, 7));
      prev = qk;
    }
    var limit = M.joints[worstJoint].maxSpeed;
    if (worst <= limit * 1.001) break;
    if (worst > limit * 6 || attempt === 4) {
      throw new Error('movel passes too close to a singularity: joint ' + M.joints[worstJoint].urName + ' would need ' +
        Math.round(worst / DEG) + '°/s (limit ' + Math.round(limit / DEG) + '°/s). Use movej, or approach with a different wrist orientation.');
    }
    warnings.push('Slowed down to respect ' + M.joints[worstJoint].urName + ' joint speed limit near a singularity.');
    T *= (worst / limit) * 1.05;
    ta = Math.min(ta * (worst / limit), T / 2);
  }
  var seg = { kind: 'path', T: T, dt: dt, qs: qs };

  var samples = [];
  for (var i = 1; i < qs.length; i++) samples.push({ tau: i * dt, q: qs[i] });
  scanCollisions(seg, end, end.width, samples);
  enqueue(state, seg, t);
  return motionResult(state, seg, end, warnings, t);
}

/** Wait (URScript sleep) inside the motion queue. */
export function planWait(state, seconds, t) {
  var end = planEnd(state);
  ensureCanMove(state, end);
  var seg = enqueue(state, { kind: 'wait', T: clamp(seconds, 0, 120) }, t);
  return { accepted: true, motion_id: seg.id, type: 'sleep', starts_in_s: round(Math.max(0, seg.t0 - t), 3), duration_s: seg.T };
}

/* ============================================================= gripper */

export function gripperSpeed(pct) { return G.minSpeed + (G.maxSpeed - G.minSpeed) * clamp(pct, 0, 100) / 100; }
export function gripperForce(pct) { return G.minForceN + (G.maxForceN - G.minForceN) * clamp(pct, 0, 100) / 100; }

function settlePose(snap, ob, fromPq) {
  var R = matFromQuat(fromPq.q);
  // Level the object (keep yaw): objects come to rest upright on a support.
  var rpy = matToRpy(R);
  var Rl = rotZ(rpy[2]);
  var h = halfExtents(ob);
  var ph = projectedHalf(Rl, h);
  var support = 0;
  for (var i = 0; i < snap.objects.length; i++) {
    var o2 = snap.objects[i];
    if (o2.id === ob.id) continue;
    var h2 = projectedHalf(matFromQuat(o2.q), halfExtents(o2));
    var top = o2.p[2] + h2[2];
    if (top > fromPq.p[2] + 0.005) continue;
    if (Math.abs(o2.p[0] - fromPq.p[0]) < ph[0] + h2[0] - 0.004 && Math.abs(o2.p[1] - fromPq.p[1]) < ph[1] + h2[1] - 0.004) {
      if (top > support) support = top;
    }
  }
  return { p: [fromPq.p[0], fromPq.p[1], support + ph[2]], q: quatFromMat(Rl) };
}

/**
 * Plan a gripper motion to target width (m). Detects objects between the
 * fingers and grasps them (Robotiq "object detected" behaviour).
 */
export function planGripper(state, targetWidth, opts, t) {
  var o = opts || {};
  if (state.power !== 'on') throw new Error('Robot is powered off.');
  if (!state.gripperCfg.activated) throw new Error('Gripper is not activated. Call gripper_activate first (Robotiq grippers must be activated after power-up).');
  var end = planEnd(state);
  ensureCanMove(state, end);
  var speedPct = o.speedPct !== undefined ? o.speedPct : state.gripperCfg.speedPct;
  var forcePct = o.forcePct !== undefined ? o.forcePct : state.gripperCfg.forcePct;
  var spd = gripperSpeed(speedPct);
  var wT = clamp(targetWidth, 0, G.strokeM);
  var w0 = end.width;
  var seg = { kind: 'gripper', w0: w0, w1: wT, moveT: 0, T: 0, release: null, grasp: null, detected: false, forceN: round(gripperForce(forcePct), 1) };
  var Ttcp = fkTcp(end.q);
  var result = { accepted: true, type: 'gripper' };

  if (end.held) {
    if (wT > w0 + 1e-4) {
      var hob = findObj(end, end.held.id);
      var fromT = tCompose(Ttcp, end.held.offset);
      var fromPq = tToPq(fromT);
      var to = settlePose(end, hob, fromPq);
      var hDrop = Math.max(0, fromPq.p[2] - to.p[2]);
      var fall = Math.sqrt(2 * hDrop / GRAVITY);
      seg.moveT = (wT - w0) / spd;
      seg.release = { id: hob.id, tau: Math.min(0.04, seg.moveT), from: fromPq, to: { p: roundArr(to.p, 6), q: roundArr(to.q, 6) }, fall: fall };
      seg.T = Math.max(seg.moveT, seg.release.tau + fall);
      result.released_object = hob.id;
      result.object_drop_height_m = round(hDrop, 3);
    } else {
      seg.w1 = w0; seg.moveT = 0.05; seg.T = 0.05; seg.detected = true;
      seg.grasp = { id: end.held.id, offset: tClone(end.held.offset) };
      result.note = 'Already holding "' + end.held.id + '"; fingers stay on the object.';
    }
  } else if (wT < w0 - 1e-4) {
    // Closing: look for an object between the pads
    var TtcpInv = tInverse(Ttcp);
    var best = null;
    for (var i = 0; i < end.objects.length; i++) {
      var ob = end.objects[i];
      var Trel = tCompose(TtcpInv, pqToT(ob));
      var c = Trel.p;
      var e = projectedHalf(Trel.R, halfExtents(ob));
      var contactW = 2 * e[1];
      if (Math.abs(c[0]) > e[0] + G.padWidthM / 2 - 0.004) continue;
      if (Math.abs(c[2]) > e[2] + G.padLengthM / 2 - 0.004) continue;
      if (Math.abs(c[1]) + e[1] > w0 / 2 + 0.002) continue;
      if (contactW <= wT + 0.0005) continue;
      var score = Math.abs(c[0]) + Math.abs(c[2]);
      if (!best || score < best.score) best = { ob: ob, Trel: Trel, contactW: contactW, score: score };
    }
    if (best) {
      var off = tClone(best.Trel);
      off.p[1] = 0; // the parallel fingers centre the part between the pads
      seg.w1 = best.contactW;
      seg.grasp = { id: best.ob.id, offset: { R: off.R.map(function (r) { return roundArr(r, 7); }), p: roundArr(off.p, 6) } };
      seg.detected = true;
      result.object_detected = true;
      result.grasped_object = best.ob.id;
      result.grip_force_n = seg.forceN;
    } else {
      result.object_detected = false;
    }
    seg.moveT = Math.abs(w0 - seg.w1) / spd;
    seg.T = Math.max(seg.moveT, 0.05);
  } else {
    seg.moveT = Math.abs(wT - w0) / spd;
    seg.T = Math.max(seg.moveT, 0.05);
  }

  enqueue(state, seg, t);
  result.motion_id = seg.id;
  result.starts_in_s = round(Math.max(0, seg.t0 - t), 3);
  result.duration_s = round(seg.T, 3);
  result.final_width_mm = round(seg.w1 * 1000, 1);
  result.queue_length = state.segments.length;
  return result;
}

/* ===================================================== immediate actions */

/** Commits the current instant as the new base and clears the queue. */
export function haltNow(state, t) {
  advance(state, t);
  var s = sampleAt(state, t);
  // objects that are mid-fall land immediately
  var snap = cloneSnap(s);
  for (var i = 0; i < state.segments.length; i++) {
    var seg = state.segments[i];
    if (seg.t0 < t && seg.kind === 'gripper' && seg.release) {
      var ob = findObj(snap, seg.release.id);
      if (ob) { ob.p = seg.release.to.p.slice(); ob.q = seg.release.to.q.slice(); }
    }
  }
  snap.t = t;
  state.base = snap;
  var n = state.segments.length;
  state.segments = [];
  state.rev++;
  return n;
}

export function setPower(state, on, t) {
  var cancelled = haltNow(state, t);
  state.power = on ? 'on' : 'off';
  if (!on) state.gripperCfg.activated = false;
  state.rev++;
  return { power: state.power, cancelled_moves: cancelled };
}

export function unlockProtectiveStop(state, t) {
  advance(state, t);
  var was = state.safety;
  state.safety = 'NORMAL';
  state.fault = null;
  state.rev++;
  return { previous: was, safety: 'NORMAL' };
}

export function spawnObject(state, spec, t) {
  haltNowIfIdle(state, t);
  var end = planEnd(state);
  if (state.segments.length) throw new Error('Wait until the robot is idle before changing the scene (or call stop).');
  var size = spec.size || 0.05;
  var shape = spec.shape === 'cylinder' ? 'cylinder' : 'cube';
  var sz = shape === 'cylinder' ? [size, size, spec.height || size * 1.4] : [size, size, spec.height || size];
  var id = spec.id || (shape + '-' + (end.objects.length + 1) + '-' + Math.floor(Math.random() * 1000));
  if (findObj(state.base, id)) throw new Error('An object with id "' + id + '" already exists.');
  var yaw = (spec.yaw_deg || 0) * DEG;
  var ob = {
    id: id, shape: shape, size: sz,
    color: spec.color || '#0e9aa7',
    p: [spec.x, spec.y, 0], q: quatFromMat(rotZ(yaw)),
  };
  var pose = settlePose(state.base, ob, { p: [spec.x, spec.y, (spec.z !== undefined ? spec.z : 0.5)], q: ob.q });
  ob.p = roundArr(pose.p, 5);
  ob.q = roundArr(pose.q, 6);
  if (Math.sqrt(ob.p[0] * ob.p[0] + ob.p[1] * ob.p[1]) < 0.11) throw new Error('Object would overlap the robot base.');
  state.base.objects.push(ob);
  state.rev++;
  return ob;
}

function haltNowIfIdle(state, t) { advance(state, t); }

export function removeObject(state, id, t) {
  advance(state, t);
  if (state.segments.length) throw new Error('Wait until the robot is idle before changing the scene (or call stop).');
  var idx = -1;
  for (var i = 0; i < state.base.objects.length; i++) if (state.base.objects[i].id === id) idx = i;
  if (idx < 0) throw new Error('No object with id "' + id + '".');
  if (state.base.held && state.base.held.id === id) { state.base.held = null; state.base.detected = false; }
  state.base.objects.splice(idx, 1);
  state.rev++;
  return { removed: id };
}

/* ================================================================ status */

export function gripperPosition255(width) {
  return Math.round(clamp(1 - width / G.strokeM, 0, 1) * 255);
}

export function describeStatus(state, t) {
  var s = sampleAt(state, t);
  var Ttcp = fkTcp(s.q);
  var pose = tToPose(Ttcp);
  var rpy = matToRpy(Ttcp.R);
  var mode = state.power !== 'on' ? 'POWER_OFF' : (s.moving ? 'RUNNING' : (state.segments.length ? 'RUNNING' : 'IDLE'));
  return {
    robot: state.appearance.name,
    model: M.name,
    robot_mode: mode,
    safety_status: state.safety,
    fault: state.fault,
    is_moving: !!s.moving,
    queued_moves: state.segments.length,
    time_to_idle_s: round(queueRemaining(state, t), 3),
    predicted_protective_stop: s.predictedStop || planEnd(state).pendingFault || null,
    speed_slider: state.speedSlider,
    joints_rad: roundArr(s.q, 5),
    joints_deg: roundArr(toDeg(s.q), 2),
    tcp_pose: roundArr(pose, 4),
    tcp_rpy_deg: roundArr(toDeg(rpy), 2),
    gripper: {
      activated: state.gripperCfg.activated,
      width_mm: round(s.width * 1000, 1),
      position_0_255: gripperPosition255(s.width),
      object_detected: !!s.detected,
      holding: s.held ? s.held.id : null,
      speed_pct: state.gripperCfg.speedPct,
      force_pct: state.gripperCfg.forcePct,
    },
  };
}

/** Plain colour name for a hex colour ("gray", "orange", "teal", …) so people and LLMs can refer to objects. */
export function colorNameOf(hex) {
  var h = String(hex || '').replace('#', '');
  if (!/^[0-9a-f]{6}$/i.test(h)) return null;
  var r = parseInt(h.slice(0, 2), 16) / 255, g = parseInt(h.slice(2, 4), 16) / 255, b = parseInt(h.slice(4, 6), 16) / 255;
  var max = Math.max(r, g, b), min = Math.min(r, g, b), l = (max + min) / 2, d = max - min;
  var s = d === 0 ? 0 : d / (1 - Math.abs(2 * l - 1));
  if (s < 0.15 || d < 0.08) return l > 0.88 ? 'white' : (l < 0.15 ? 'black' : 'gray');
  var hue = max === r ? ((g - b) / d) % 6 : (max === g ? (b - r) / d + 2 : (r - g) / d + 4);
  hue *= 60; if (hue < 0) hue += 360;
  if (l < 0.3 && hue > 15 && hue < 50) return 'brown';
  if (hue < 12 || hue >= 340) return 'red';
  if (hue < 40) return 'orange';
  if (hue < 68) return 'yellow';
  if (hue < 160) return 'green';
  if (hue < 200) return 'teal';
  if (hue < 255) return 'blue';
  if (hue < 290) return 'purple';
  return 'pink';
}

export function describeScene(state, t) {
  var s = sampleAt(state, t);
  return {
    table: { surface_z: 0, note: 'Robot base flange sits on the table top at z = 0. Units are metres.' },
    objects: s.objects.map(function (ob) {
      var R = matFromQuat(ob.q);
      var rpy = matToRpy(R);
      var h = projectedHalf(R, halfExtents(ob));
      return {
        id: ob.id, shape: ob.shape,
        size_m: roundArr(ob.size, 4),
        color: ob.color,
        color_name: colorNameOf(ob.color),
        position: roundArr(ob.p, 4),
        yaw_deg: round(rpy[2] / DEG, 1),
        top_z: round(ob.p[2] + h[2], 4),
        held: !!(s.held && s.held.id === ob.id),
        suggested_grasp: {
          tcp_xyz: roundArr([ob.p[0], ob.p[1], ob.p[2]], 4),
          gripper_yaw_deg: round(rpy[2] / DEG, 1),
          hint: 'Approach from above with the tool pointing down (orientation "down"), open the gripper, descend so the TCP is at the object centre height, then gripper_close.',
        },
      };
    }),
  };
}

export { fkTcp, fkFrames, inverseKinematics, poseToT, tToPose, rpyToMat, matToRpy, toDeg, toRad };
export { mMul, mT, mVec, vAdd };
