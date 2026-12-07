/**
 * Workcell configurations. A workcell describes the robot's surroundings in
 * the robot's base frame (metres): the usable table area, named spots,
 * viewer-relative directions, safe heights, speeds, gripper and (for robots
 * that cannot see objects) the starting object positions.
 *
 * Choose one with WORKCELL=<name>, or pass a full JSON object in WORKCELL_JSON.
 */

const BASE = {
  // Which way is "left" and "front" for a person looking at the robot (robot-frame XY unit vectors)
  directions: { left: [-1, 0], front: [0, -1] },
  heights: { travel: 0.22, approach_clearance: 0.08, place_clearance: 0.004 },
  speeds: { travel: 0.35, approach: 0.12, joint: 1.05 },
  gripper: { stroke_mm: 85, tcp_to_fingertip_m: 0.021, pad_half_length_m: 0.019, force_pct: 40 },
  home_joints_deg: [0, -90, 90, -90, -90, 0],
  timeouts: { motion_s: 60 },
};

export const WORKCELLS = {
  /** The cobot-sim scene: UR5e-class arm on a bench, work mat in front (toward −X). */
  'cobot-sim': Object.assign({}, BASE, {
    description: 'cobot-sim bench: UR5e-class arm, 85 mm parallel gripper, work mat toward -X',
    workspace: { x: [-0.74, -0.18], y: [-0.36, 0.42], min_radius: 0.2, max_radius: 0.78 },
    locations: {
      center: [-0.46, 0.04],
      left: [-0.64, 0.04], right: [-0.28, 0.04],
      front: [-0.46, -0.24], back: [-0.46, 0.32],
      'front left': [-0.64, -0.24], 'front right': [-0.28, -0.24],
      'back left': [-0.64, 0.32], 'back right': [-0.28, 0.32],
      present: [-0.42, -0.26],
    },
    objects: [],
  }),

  /**
   * A generic UR table workcell for robots that cannot see objects.
   * Edit the object list to match what is really on the table (or use the
   * set_object tool); task-skills keeps the positions up to date as it works.
   */
  'ur-table': Object.assign({}, BASE, {
    description: 'Generic UR e-Series table cell, objects tracked in memory',
    workspace: { x: [-0.74, -0.18], y: [-0.36, 0.42], min_radius: 0.2, max_radius: 0.78 },
    locations: {
      center: [-0.46, 0.04],
      left: [-0.64, 0.04], right: [-0.28, 0.04],
      front: [-0.46, -0.24], back: [-0.46, 0.32],
      'front left': [-0.64, -0.24], 'front right': [-0.28, -0.24],
      'back left': [-0.64, 0.32], 'back right': [-0.28, 0.32],
      present: [-0.42, -0.26],
    },
    objects: [
      { id: 'cube-1', shape: 'cube', size_m: [0.05, 0.05, 0.05], color: '#0e9aa7', position: [-0.45, 0.18, 0.025], yaw_deg: 0 },
      { id: 'cube-2', shape: 'cube', size_m: [0.04, 0.04, 0.04], color: '#ff6a13', position: [-0.30, 0.30, 0.02], yaw_deg: 30 },
      { id: 'cylinder-1', shape: 'cylinder', size_m: [0.045, 0.045, 0.07], color: '#8e9399', position: [-0.55, -0.05, 0.035], yaw_deg: 0 },
    ],
  }),
};

export function loadConfig(env) {
  const e = env || {};
  let cfg;
  if (e.WORKCELL_JSON) {
    try { cfg = Object.assign({}, BASE, JSON.parse(e.WORKCELL_JSON)); } catch (x) { throw new Error('WORKCELL_JSON is not valid JSON: ' + x.message); }
  } else {
    const name = e.WORKCELL || (e.ROBOT_ADAPTER === 'ur' ? 'ur-table' : 'cobot-sim');
    cfg = WORKCELLS[name];
    if (!cfg) throw new Error(`Unknown WORKCELL "${name}". Available: ${Object.keys(WORKCELLS).join(', ')}`);
  }
  return JSON.parse(JSON.stringify(cfg));
}
