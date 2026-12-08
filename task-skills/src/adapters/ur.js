/**
 * Adapter for any arm whose MCP server speaks the Universal Robots command set
 * (URScript names): movej, movel, get_actual_tcp_pose / get_tcp_pose,
 * get_actual_joint_positions / get_joint_positions, stop, plus a Robotiq-style
 * gripper (gripper_open / gripper_close, or rq_* calls through run_urscript).
 *
 * It uses ONLY those standard commands — no simulator extras — and it does not
 * assume the robot can see objects: object positions come from the workcell
 * memory (see config/workcell.*.json), which task-skills keeps up to date.
 *
 * Tool names are configurable (cfg.adapter_options.tools) so a wrapper with
 * different names can be mapped without code changes.
 */
import { BaseAdapter } from './base.js';
import { toolDownRotvec, yawFromRotvec } from '../util.js';

const DEFAULT_TOOLS = {
  status: 'get_robot_status',
  tcp: 'get_tcp_pose',
  joints: 'get_joint_positions',
  movej: 'movej',
  movel: 'movel',
  ik: 'inverse_kinematics',       // optional
  urscript: 'run_urscript',       // optional (gripper fallback)
  gripper_open: 'gripper_open',
  gripper_close: 'gripper_close',
  gripper_move: 'gripper_move',
  stop: 'stop',
  unlock: 'unlock_protective_stop', // optional
};

const R2D = 180 / Math.PI, D2R = Math.PI / 180;

function pick(obj, names, def) {
  for (const n of names) {
    const v = n.split('.').reduce((o, k) => (o == null ? undefined : o[k]), obj);
    if (v !== undefined && v !== null) return v;
  }
  return def;
}

export class UrAdapter extends BaseAdapter {
  constructor(client, cfg) {
    super(client, cfg);
    const o = (cfg.adapter_options || {});
    this.tools = Object.assign({}, DEFAULT_TOOLS, o.tools || {});
    this.gripperMode = o.gripper_mode || 'tools'; // 'tools' | 'urscript'
    this.available = null;
  }

  info() { return { name: 'ur', kind: 'UR-command-set arm (real or simulated)', sensesObjects: false }; }

  async has(tool) {
    if (!this.available) {
      try { this.available = new Set((await this.client.listTools()).map((t) => t.name)); } catch (e) { this.available = new Set(); }
    }
    return this.available.has(tool);
  }

  async state() {
    const s = await this.client.call(this.tools.status, {});
    let pose = pick(s, ['tcp_pose', 'actual_tcp_pose', 'pose'], null);
    if (!pose) {
      const t = await this.client.call(this.tools.tcp, {});
      pose = Array.isArray(t) ? t : pick(t, ['tcp_pose', 'pose'], [0, 0, 0, 0, 0, 0]);
    }
    let q = pick(s, ['joints_deg'], null);
    if (!q) {
      const qr = pick(s, ['joints_rad', 'actual_q', 'joints'], null);
      q = qr ? qr.map((v) => v * R2D) : null;
    }
    return {
      joints_deg: q,
      tcp: { x: pose[0], y: pose[1], z: pose[2], yaw: yawFromRotvec([pose[3], pose[4], pose[5]]) },
      moving: !!pick(s, ['is_moving', 'moving', 'is_program_running', 'program_running'], false),
      queued: pick(s, ['queued_moves'], 0),
      time_to_idle_s: pick(s, ['time_to_idle_s'], 0),
      safety: pick(s, ['safety_status', 'safety_mode'], 'NORMAL'),
      fault: pick(s, ['fault'], null),
      power: /off/i.test(pick(s, ['robot_mode'], 'RUNNING')) ? 'off' : 'on',
      gripper: {
        width_mm: pick(s, ['gripper.width_mm'], null),
        object_detected: !!pick(s, ['gripper.object_detected', 'object_detected'], false),
        holding: null,
      },
    };
  }

  async objects() { return null; } // cannot sense — use workcell memory

  async checkReach(p) {
    if (!(await this.has(this.tools.ik))) return { ok: true, unchecked: true };
    const rv = toolDownRotvec(p.yaw);
    const r = await this.client.call(this.tools.ik, { pose: [p.x, p.y, p.z, rv[0], rv[1], rv[2]] });
    return r.reachable === false ? { ok: false, reason: r.reason || 'out of reach' } : { ok: true };
  }

  async moveTcp(p, opts = {}) {
    const rv = toolDownRotvec(p.yaw);
    const pose = [p.x, p.y, p.z, rv[0], rv[1], rv[2]];
    if ((opts.motion || 'linear') === 'joint') {
      return this.client.call(this.tools.movej, { pose, v: opts.speed || undefined });
    }
    return this.client.call(this.tools.movel, { pose, v: opts.speed || undefined });
  }

  async moveJoints(q, opts = {}) {
    return this.client.call(this.tools.movej, { q: q.map((v) => v * D2R), v: opts.speed, a: opts.accel });
  }

  async gripper(cmd, opts = {}) {
    if (this.gripperMode === 'urscript') {
      const line = cmd === 'open' ? 'rq_open_and_wait()' : cmd === 'close' ? 'rq_close_and_wait()' : `rq_move_and_wait_mm(${cmd})`;
      const r = await this.client.call(this.tools.urscript, { script: line });
      const det = (r && r.steps && r.steps.some((s) => s.grasped_object)) || false;
      return { object_detected: det, holding: null };
    }
    let r;
    if (cmd === 'open') r = await this.client.call(this.tools.gripper_open, opts.force_pct !== undefined ? { force_pct: opts.force_pct } : {});
    else if (cmd === 'close') r = await this.client.call(this.tools.gripper_close, opts.force_pct !== undefined ? { force_pct: opts.force_pct } : {});
    else r = await this.client.call(this.tools.gripper_move, { width_mm: cmd });
    return { object_detected: !!(r && r.object_detected), holding: null };
  }

  async stop() { return this.client.call(this.tools.stop, {}); }

  async unlock() {
    if (await this.has(this.tools.unlock)) {
      try { await this.client.call(this.tools.unlock, {}); } catch (e) { /* not in a stop */ }
    }
  }
}
