/**
 * Small, dependency-free 3D math helpers.
 *
 * Written in plain ES5-compatible style (after Babel) so the exact same code
 * runs inside the mimOE runtime (Duktape), in Node.js and in the browser.
 *
 * Conventions
 *  - Rotation matrices are 3x3 row-major nested arrays: R[row][col].
 *  - A rigid transform is { R: 3x3, p: [x, y, z] }.
 *  - Quaternions are [x, y, z, w].
 *  - A UR "pose" is [x, y, z, rx, ry, rz] where (rx, ry, rz) is a rotation vector
 *    (axis * angle, radians) — the same convention the real UR controller uses.
 */

export var PI = Math.PI;
export var DEG = PI / 180;

export function clamp(v, lo, hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

export function wrapPi(a) {
  while (a > PI) a -= 2 * PI;
  while (a <= -PI) a += 2 * PI;
  return a;
}

export function round(v, digits) {
  var f = Math.pow(10, digits === undefined ? 4 : digits);
  return Math.round(v * f) / f;
}

export function roundArr(arr, digits) {
  var out = [];
  for (var i = 0; i < arr.length; i++) out.push(round(arr[i], digits));
  return out;
}

export function toDeg(arr) {
  var out = [];
  for (var i = 0; i < arr.length; i++) out.push(arr[i] / DEG);
  return out;
}

export function toRad(arr) {
  var out = [];
  for (var i = 0; i < arr.length; i++) out.push(arr[i] * DEG);
  return out;
}

/* ---------------------------------------------------------------- vectors */

export function vAdd(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
export function vSub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
export function vScale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
export function vDot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
export function vLen(a) { return Math.sqrt(vDot(a, a)); }
export function vLerp(a, b, t) {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}
export function vCross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/* ------------------------------------------------------------- matrices */

export function mIdentity() {
  return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
}

export function mMul(A, B) {
  var C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (var i = 0; i < 3; i++) {
    for (var j = 0; j < 3; j++) {
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
    }
  }
  return C;
}

export function mVec(A, v) {
  return [
    A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
    A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
    A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2],
  ];
}

export function mT(A) {
  return [
    [A[0][0], A[1][0], A[2][0]],
    [A[0][1], A[1][1], A[2][1]],
    [A[0][2], A[1][2], A[2][2]],
  ];
}

export function mCol(A, c) { return [A[0][c], A[1][c], A[2][c]]; }

export function rotX(a) {
  var c = Math.cos(a), s = Math.sin(a);
  return [[1, 0, 0], [0, c, -s], [0, s, c]];
}
export function rotY(a) {
  var c = Math.cos(a), s = Math.sin(a);
  return [[c, 0, s], [0, 1, 0], [-s, 0, c]];
}
export function rotZ(a) {
  var c = Math.cos(a), s = Math.sin(a);
  return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
}

/** Angle (rad) of the relative rotation between two rotation matrices. */
export function mAngleBetween(A, B) {
  var M = mMul(mT(A), B);
  var tr = (M[0][0] + M[1][1] + M[2][2] - 1) / 2;
  return Math.acos(clamp(tr, -1, 1));
}

/* ----------------------------------------------------------- transforms */

export function tIdentity() { return { R: mIdentity(), p: [0, 0, 0] }; }

export function tMake(R, p) { return { R: R, p: p }; }

export function tCompose(A, B) {
  return { R: mMul(A.R, B.R), p: vAdd(mVec(A.R, B.p), A.p) };
}

export function tInverse(T) {
  var Rt = mT(T.R);
  return { R: Rt, p: vScale(mVec(Rt, T.p), -1) };
}

export function tApply(T, v) { return vAdd(mVec(T.R, v), T.p); }

export function tClone(T) {
  return { R: [T.R[0].slice(), T.R[1].slice(), T.R[2].slice()], p: T.p.slice() };
}

/** Column-major 16-element array (Three.js Matrix4.fromArray layout). */
export function tToArray16(T) {
  var R = T.R, p = T.p;
  return [
    R[0][0], R[1][0], R[2][0], 0,
    R[0][1], R[1][1], R[2][1], 0,
    R[0][2], R[1][2], R[2][2], 0,
    p[0], p[1], p[2], 1,
  ];
}

/* ---------------------------------------------------------- quaternions */

export function quatFromMat(R) {
  var tr = R[0][0] + R[1][1] + R[2][2];
  var x, y, z, w, s;
  if (tr > 0) {
    s = Math.sqrt(tr + 1.0) * 2;
    w = 0.25 * s;
    x = (R[2][1] - R[1][2]) / s;
    y = (R[0][2] - R[2][0]) / s;
    z = (R[1][0] - R[0][1]) / s;
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    s = Math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
    w = (R[2][1] - R[1][2]) / s;
    x = 0.25 * s;
    y = (R[0][1] + R[1][0]) / s;
    z = (R[0][2] + R[2][0]) / s;
  } else if (R[1][1] > R[2][2]) {
    s = Math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
    w = (R[0][2] - R[2][0]) / s;
    x = (R[0][1] + R[1][0]) / s;
    y = 0.25 * s;
    z = (R[1][2] + R[2][1]) / s;
  } else {
    s = Math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
    w = (R[1][0] - R[0][1]) / s;
    x = (R[0][2] + R[2][0]) / s;
    y = (R[1][2] + R[2][1]) / s;
    z = 0.25 * s;
  }
  return quatNormalize([x, y, z, w]);
}

export function matFromQuat(q) {
  var x = q[0], y = q[1], z = q[2], w = q[3];
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

export function quatNormalize(q) {
  var n = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

export function quatSlerp(a, b, t) {
  var cos = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  var bb = b;
  if (cos < 0) {
    cos = -cos;
    bb = [-b[0], -b[1], -b[2], -b[3]];
  }
  if (cos > 0.9995) {
    return quatNormalize([
      a[0] + (bb[0] - a[0]) * t, a[1] + (bb[1] - a[1]) * t,
      a[2] + (bb[2] - a[2]) * t, a[3] + (bb[3] - a[3]) * t,
    ]);
  }
  var th = Math.acos(clamp(cos, -1, 1));
  var s = Math.sin(th);
  var wa = Math.sin((1 - t) * th) / s;
  var wb = Math.sin(t * th) / s;
  return [
    a[0] * wa + bb[0] * wb, a[1] * wa + bb[1] * wb,
    a[2] * wa + bb[2] * wb, a[3] * wa + bb[3] * wb,
  ];
}

/* -------------------------------------------- rotation vector & RPY (UR) */

export function rotvecToMat(rv) {
  var th = vLen(rv);
  if (th < 1e-12) return mIdentity();
  var k = vScale(rv, 1 / th);
  var s = Math.sin(th / 2);
  return matFromQuat([k[0] * s, k[1] * s, k[2] * s, Math.cos(th / 2)]);
}

export function matToRotvec(R) {
  var q = quatFromMat(R);
  if (q[3] < 0) q = [-q[0], -q[1], -q[2], -q[3]];
  var sinHalf = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
  if (sinHalf < 1e-12) return [0, 0, 0];
  var th = 2 * Math.atan2(sinHalf, q[3]);
  return [q[0] / sinHalf * th, q[1] / sinHalf * th, q[2] / sinHalf * th];
}

/** UR rpy2rotvec convention: R = Rz(yaw) * Ry(pitch) * Rx(roll). */
export function rpyToMat(roll, pitch, yaw) {
  return mMul(rotZ(yaw), mMul(rotY(pitch), rotX(roll)));
}

export function matToRpy(R) {
  var pitch = Math.asin(clamp(-R[2][0], -1, 1));
  var roll, yaw;
  if (Math.abs(Math.cos(pitch)) > 1e-6) {
    roll = Math.atan2(R[2][1], R[2][2]);
    yaw = Math.atan2(R[1][0], R[0][0]);
  } else {
    roll = 0;
    yaw = Math.atan2(-R[0][1], R[1][1]);
  }
  return [roll, pitch, yaw];
}

export function poseToT(pose) {
  return { R: rotvecToMat([pose[3], pose[4], pose[5]]), p: [pose[0], pose[1], pose[2]] };
}

export function tToPose(T) {
  var rv = matToRotvec(T.R);
  return [T.p[0], T.p[1], T.p[2], rv[0], rv[1], rv[2]];
}

/** Rigid transform <-> compact { p, q } used for scene objects. */
export function tToPq(T) { return { p: T.p.slice(), q: quatFromMat(T.R) }; }
export function pqToT(pq) { return { R: matFromQuat(pq.q), p: pq.p.slice() }; }
