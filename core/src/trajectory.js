/**
 * Time-parameterisation helpers (trapezoidal velocity profiles), the same
 * family of profiles a UR controller uses for movej / movel.
 */

/** Duration and accel time of a trapezoid / triangle profile covering distance D. */
export function trapezoid(D, v, a) {
  D = Math.abs(D);
  if (D < 1e-12 || v <= 0 || a <= 0) return { T: 0, ta: 0 };
  var ta = v / a;
  var dAcc = 0.5 * a * ta * ta;
  if (2 * dAcc >= D) {
    // triangular profile
    ta = Math.sqrt(D / a);
    return { T: 2 * ta, ta: ta };
  }
  return { T: 2 * ta + (D - 2 * dAcc) / v, ta: ta };
}

/** Normalised progress s in [0,1] of a trapezoidal profile at time tau. */
export function trapS(T, ta, tau) {
  if (T <= 1e-9) return 1;
  if (tau <= 0) return 0;
  if (tau >= T) return 1;
  if (ta > T / 2) ta = T / 2;
  if (ta < 1e-9) return tau / T;
  var vn = 1 / (T - ta);
  if (tau < ta) return 0.5 * vn / ta * tau * tau;
  if (tau < T - ta) return 0.5 * vn * ta + vn * (tau - ta);
  var r = T - tau;
  return 1 - 0.5 * vn / ta * r * r;
}

/** Peak normalised velocity (ds/dt) of the profile, used for speed checks. */
export function trapPeak(T, ta) {
  if (T <= 1e-9) return 0;
  if (ta > T / 2) ta = T / 2;
  return 1 / (T - ta);
}
