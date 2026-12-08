/**
 * Geometry for grasping and placing — the same reasoning the simulator's
 * "Run pick and place" button does, generalised. Pure functions, no I/O.
 *
 * Conventions (robot base frame, metres, degrees):
 *   - the table is z = 0, the tool points straight down while handling objects
 *   - "yaw" turns the gripper about vertical; the fingers close along the
 *     direction (sin yaw, -cos yaw)
 */
import { wrapDeg, round } from './util.js';

/** Half-width of an object measured along the finger closing direction for a gripper yaw. */
export function widthAcross(ob, gripYawDeg) {
  if (ob.shape === 'cylinder') return ob.size[0];
  const g = (gripYawDeg * Math.PI) / 180;
  const f = [Math.sin(g), -Math.cos(g)];
  const p = (ob.yaw * Math.PI) / 180;
  const ax = [Math.cos(p), Math.sin(p)], ay = [-Math.sin(p), Math.cos(p)];
  const half = Math.abs(f[0] * ax[0] + f[1] * ax[1]) * ob.half[0] + Math.abs(f[0] * ay[0] + f[1] * ay[1]) * ob.half[1];
  return 2 * half;
}

/**
 * Plan a top-down grasp.
 * @returns { x, y, z, yaw, width, approachZ, gripOffset } — z is the TCP height at the grip,
 *          gripOffset = TCP height above the object's bottom (kept while carrying).
 */
export function planGrasp(ob, toolYaw, cfg) {
  const g = cfg.gripper;
  const maxWidth = g.stroke_mm / 1000 - 0.006;
  const cands = ob.shape === 'cylinder'
    ? [toolYaw]
    : [0, 90, -90, 180, -180].map((k) => wrapDeg(ob.yaw + k));
  const options = cands
    .map((yaw) => ({ yaw, width: widthAcross(ob, yaw), turn: Math.abs(wrapDeg(yaw - toolYaw)) }))
    .filter((o) => o.width <= maxWidth);
  if (!options.length) {
    throw new Error(`The ${ob.shape} (${ob.id}) is ${round(widthAcross(ob, cands[0]) * 1000, 0)} mm wide — too wide for the ${g.stroke_mm} mm gripper.`);
  }
  options.sort((a, b) => a.turn - b.turn);
  const best = options[0];
  const fingertip = g.tcp_to_fingertip_m;
  const minZ = ob.bottom + fingertip + 0.003;             // fingertips just above whatever the object stands on
  const maxZ = ob.top + g.pad_half_length_m - 0.006;       // pads still overlap the object
  const z = Math.min(Math.max(ob.z, minZ), maxZ);
  if (minZ > maxZ) throw new Error(`The ${ob.shape} (${ob.id}) is too flat to grip from above.`);
  return {
    x: ob.x, y: ob.y, z: round(z, 4), yaw: round(best.yaw, 2), width: best.width,
    approachZ: round(ob.top + fingertip + cfg.heights.approach_clearance, 4),
    gripOffset: z - ob.bottom,
  };
}

/** TCP height for releasing a held object so that its bottom lands on `supportTop`. */
export function placeTcpZ(supportTop, gripOffset, cfg) {
  return round(supportTop + gripOffset + cfg.heights.place_clearance, 4);
}

/** Safe height for moving across the table with (or without) something in the gripper. */
export function travelZ(objects, gripOffset, cfg) {
  const highest = objects.filter((o) => !o.held).reduce((m, o) => Math.max(m, o.top), 0);
  const below = Math.max(gripOffset || 0, cfg.gripper.tcp_to_fingertip_m);
  return round(Math.max(cfg.heights.travel, highest + below + 0.06), 4);
}
