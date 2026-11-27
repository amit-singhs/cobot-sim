/**
 * Forward and inverse kinematics for the UR-type 6R arm.
 *
 * The inverse kinematics is the closed-form solution for the UR geometry
 * (three parallel joints 2-3-4, spherical-ish wrist). It returns up to 8
 * configurations; every candidate is verified with forward kinematics, and the
 * one closest to a reference configuration is chosen (just like a real
 * controller's movej(get_inverse_kin(pose, qnear))).
 */
import {
  PI, clamp, wrapPi, mMul, mVec, mT, rotZ, rotX, mAngleBetween,
  tCompose, tInverse, tMake, vSub, vLen, vScale, mCol,
} from './math.js';
import { ROBOT_MODEL } from './model.js';

function dhT(theta, d, a, alpha) {
  var c = Math.cos(theta), s = Math.sin(theta);
  return { R: mMul(rotZ(theta), rotX(alpha)), p: [a * c, a * s, d] };
}

export function toolTransform(model) {
  var m = model || ROBOT_MODEL;
  return { R: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], p: m.tcpOffset.slice() };
}

/**
 * Returns the world transforms of every DH frame: [T0 (base), T1 ... T6 (flange)].
 */
export function fkFrames(q, model) {
  var m = model || ROBOT_MODEL;
  var frames = [{ R: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], p: [0, 0, 0] }];
  var T = frames[0];
  for (var i = 0; i < 6; i++) {
    T = tCompose(T, dhT(q[i], m.dh.d[i], m.dh.a[i], m.dh.alpha[i]));
    frames.push(T);
  }
  return frames;
}

export function fkFlange(q, model) {
  return fkFrames(q, model)[6];
}

export function fkTcp(q, model) {
  return tCompose(fkFlange(q, model), toolTransform(model));
}

/** Weighted joint-space distance used to choose between IK solutions. */
export function jointDistance(a, b) {
  var w = [2.0, 2.0, 1.5, 1.0, 1.0, 0.6];
  var s = 0;
  for (var i = 0; i < 6; i++) {
    var d = a[i] - b[i];
    s += w[i] * d * d;
  }
  return Math.sqrt(s);
}

/** Shift each joint by multiples of 2*pi to be as close as possible to ref, inside limits. */
export function unwrapNear(sol, ref, model) {
  var m = model || ROBOT_MODEL;
  var out = [];
  for (var i = 0; i < 6; i++) {
    var lo = m.joints[i].min, hi = m.joints[i].max;
    var best = null;
    var base = wrapPi(sol[i]);
    for (var k = -2; k <= 2; k++) {
      var cand = base + k * 2 * PI;
      if (cand < lo - 1e-9 || cand > hi + 1e-9) continue;
      if (best === null || Math.abs(cand - ref[i]) < Math.abs(best - ref[i])) best = cand;
    }
    if (best === null) return null;
    out.push(best);
  }
  return out;
}

/**
 * Closed-form IK.
 * @param Ttcp   desired TCP transform in base frame
 * @param qRef   reference configuration (solution closest to this is returned first)
 * @returns { solutions: [[q...]...], reason?: string }
 */
export function inverseKinematics(Ttcp, qRef, model) {
  var m = model || ROBOT_MODEL;
  var d = m.dh.d, a = m.dh.a, al = m.dh.alpha;
  var ref = qRef || [0, -PI / 2, PI / 2, -PI / 2, -PI / 2, 0];

  var T06 = tCompose(Ttcp, tInverse(toolTransform(m)));
  var z6 = mCol(T06.R, 2);
  var p05 = vSub(T06.p, vScale(z6, d[5]));

  var r = Math.sqrt(p05[0] * p05[0] + p05[1] * p05[1]);
  if (r < Math.abs(d[3]) + 1e-9) {
    return { solutions: [], reason: 'Target is too close to the base axis (inside the shoulder offset cylinder).' };
  }

  var phi = Math.atan2(p05[1], p05[0]);
  var asn = Math.asin(clamp(d[3] / r, -1, 1));
  var th1s = [phi + asn, phi + PI - asn];

  var raw = [];
  var reachIssue = false;

  for (var i1 = 0; i1 < 2; i1++) {
    var th1 = th1s[i1];
    var T01 = dhT(th1, d[0], a[0], al[0]);
    var T16 = tCompose(tInverse(T01), T06);
    var R16 = T16.R;
    var c5 = R16[2][2];
    if (c5 > 1 + 1e-9 || c5 < -1 - 1e-9) continue;
    c5 = clamp(c5, -1, 1);
    var a5 = Math.acos(c5);
    var th5s = [a5, -a5];

    for (var i5 = 0; i5 < 2; i5++) {
      var th5 = th5s[i5];
      var sb = Math.sin(-th5); // R16 = Rz(th234) * Ry(-th5) * Rz(th6)
      var th6;
      if (Math.abs(sb) > 1e-7) {
        th6 = Math.atan2(R16[2][1] / sb, -R16[2][0] / sb);
      } else {
        th6 = ref[5]; // wrist singularity: keep current wrist-3 angle
      }
      // th234 from M = R16 * Rz(th6)^T * Ry(-th5)^T  (= Rz(th234))
      var Ry = [[Math.cos(-th5), 0, Math.sin(-th5)], [0, 1, 0], [-Math.sin(-th5), 0, Math.cos(-th5)]];
      var M = mMul(mMul(R16, mT(rotZ(th6))), mT(Ry));
      var th234 = Math.atan2(M[1][0], M[0][0]);

      var T46 = tCompose(dhT(th5, d[4], a[4], al[4]), dhT(th6, d[5], a[5], al[5]));
      var T14 = tCompose(T16, tInverse(T46));
      var x = T14.p[0], y = T14.p[1];
      var c3 = (x * x + y * y - a[1] * a[1] - a[2] * a[2]) / (2 * a[1] * a[2]);
      if (c3 > 1 + 1e-9 || c3 < -1 - 1e-9) { reachIssue = true; continue; }
      c3 = clamp(c3, -1, 1);
      var a3 = Math.acos(c3);
      var th3s = [a3, -a3];
      for (var i3 = 0; i3 < 2; i3++) {
        var th3 = th3s[i3];
        var th2 = Math.atan2(y, x) - Math.atan2(a[2] * Math.sin(th3), a[1] + a[2] * Math.cos(th3));
        var th4 = th234 - th2 - th3;
        raw.push([wrapPi(th1), wrapPi(th2), wrapPi(th3), wrapPi(th4), wrapPi(th5), wrapPi(th6)]);
      }
    }
  }

  // Verify with FK and choose 2*pi-equivalents closest to the reference.
  var sols = [];
  for (var k = 0; k < raw.length; k++) {
    var Tchk = fkTcp(raw[k], m);
    var ep = vLen(vSub(Tchk.p, Ttcp.p));
    var er = mAngleBetween(Tchk.R, Ttcp.R);
    if (ep > 1e-5 || er > 1e-5) continue;
    var u = unwrapNear(raw[k], ref, m);
    if (!u) continue;
    var dup = false;
    for (var j = 0; j < sols.length; j++) {
      if (jointDistance(sols[j], u) < 1e-6) { dup = true; break; }
    }
    if (!dup) sols.push(u);
  }
  sols.sort(function (s1, s2) { return jointDistance(s1, ref) - jointDistance(s2, ref); });

  var reason;
  if (!sols.length) {
    var reachFromShoulder = vLen(vSub(p05, [0, 0, d[0]]));
    if (reachIssue || reachFromShoulder > Math.abs(a[1]) + Math.abs(a[2]) + 0.02) {
      reason = 'Target is out of reach (wrist centre ' + reachFromShoulder.toFixed(3) +
        ' m from the shoulder, max ~' + (Math.abs(a[1]) + Math.abs(a[2])).toFixed(3) + ' m).';
    } else {
      reason = 'No valid joint configuration for this pose.';
    }
  }
  return { solutions: sols, reason: reason };
}

/** Convenience: best single solution or null. */
export function ikBest(Ttcp, qRef, model) {
  var r = inverseKinematics(Ttcp, qRef, model);
  return r.solutions.length ? r.solutions[0] : null;
}

export function makeTcpTransform(R, p) { return tMake(R, p); }

export { mVec };
