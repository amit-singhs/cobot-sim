/**
 * Small helpers shared by the task-skills modules (no robot-specific code here).
 */

export function round(v, d = 3) {
  const f = Math.pow(10, d);
  return Math.round(v * f) / f;
}

export function cm(m) { return round(m * 100, 1); }

export function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

export function wrapDeg(a) {
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}

export function dist2(a, b) {
  const dx = a[0] - b[0], dy = a[1] - b[1];
  return Math.sqrt(dx * dx + dy * dy);
}

/** Wait helper that works in Node and in runtimes without timers (falls back to a busy wait). */
export function sleep(ms) {
  if (typeof setTimeout === 'function') return new Promise((r) => setTimeout(r, ms));
  const end = Date.now() + ms;
  while (Date.now() < end) { /* runtime without timers: short busy wait */ }
  return Promise.resolve();
}

/** Rotation vector (rx, ry, rz) of a tool pointing straight down, turned by yaw (deg) about vertical.
 *  R = Rz(yaw) · Rx(180°)  — same convention as UR's base frame with tool Z pointing down. */
export function toolDownRotvec(yawDeg) {
  const y = (yawDeg * Math.PI) / 180;
  // Rz(y)·Rx(pi) is a rotation by pi about the horizontal axis (cos(y/2), sin(y/2), 0)
  return [Math.PI * Math.cos(y / 2), Math.PI * Math.sin(y / 2), 0];
}

/** Yaw (deg) of a tool-down orientation from a UR rotation vector. */
export function yawFromRotvec(rv) {
  const th = Math.sqrt(rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]);
  if (th < 1e-9) return 0;
  const k = [rv[0] / th, rv[1] / th, rv[2] / th];
  const c = Math.cos(th), s = Math.sin(th), C = 1 - c;
  // first column of R = tool X axis
  const x0 = c + k[0] * k[0] * C;
  const x1 = k[1] * k[0] * C + k[2] * s;
  return (Math.atan2(x1, x0) * 180) / Math.PI;
}

export function lower(s) { return String(s == null ? '' : s).toLowerCase(); }

export function errorResult(message, extra) {
  const e = new Error(message);
  if (extra) e.details = extra;
  return e;
}
