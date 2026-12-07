/**
 * Adapter for the cobot-sim simulator (UR5e + Robotiq 2F-85 class).
 * The simulator can "see" its scene, so object positions come from get_scene.
 */
import { BaseAdapter } from './base.js';

export class CobotSimAdapter extends BaseAdapter {
  info() { return { name: 'cobot-sim', kind: 'simulator', sensesObjects: true }; }

  async state() {
    const s = await this.client.call('get_robot_status', {});
    return {
      joints_deg: s.joints_deg,
      tcp: { x: s.tcp_pose[0], y: s.tcp_pose[1], z: s.tcp_pose[2], yaw: s.tcp_rpy_deg[2], rpy: s.tcp_rpy_deg },
      moving: !!s.is_moving,
      queued: s.queued_moves || 0,
      time_to_idle_s: s.time_to_idle_s,
      safety: s.safety_status,
      fault: s.fault || s.predicted_protective_stop || null,
      power: s.robot_mode === 'POWER_OFF' ? 'off' : 'on',
      gripper: {
        width_mm: s.gripper.width_mm,
        object_detected: !!s.gripper.object_detected,
        holding: s.gripper.holding || null,
        activated: s.gripper.activated,
      },
    };
  }

  async objects() {
    const sc = await this.client.call('get_scene', {});
    return sc.objects.map((o) => ({
      id: o.id, shape: o.shape, size_m: o.size_m, color: o.color, color_name: o.color_name,
      position: o.position, yaw_deg: o.yaw_deg, held: o.held,
    }));
  }

  async checkReach(p) {
    const r = await this.client.call('inverse_kinematics', {
      pose: [p.x, p.y, p.z, 180, 0, p.yaw], orientation_format: 'rpy_deg',
    });
    return r.reachable ? { ok: true } : { ok: false, reason: r.reason || 'out of reach' };
  }

  async moveTcp(p, opts = {}) {
    const args = { x: p.x, y: p.y, z: p.z, orientation: 'down', yaw_deg: p.yaw, motion: opts.motion || 'linear' };
    if (opts.speed) args.speed = opts.speed;
    return this.client.call('move_to_position', args);
  }

  async moveJoints(q, opts = {}) {
    const args = { q, units: 'deg' };
    if (opts.speed) args.v = opts.speed;
    if (opts.accel) args.a = opts.accel;
    return this.client.call('movej', args);
  }

  async gripper(cmd, opts = {}) {
    const extra = {};
    if (opts.force_pct !== undefined) extra.force_pct = opts.force_pct;
    if (opts.speed_pct !== undefined) extra.speed_pct = opts.speed_pct;
    let r;
    if (cmd === 'open') r = await this.client.call('gripper_open', extra);
    else if (cmd === 'close') r = await this.client.call('gripper_close', extra);
    else r = await this.client.call('gripper_move', Object.assign({ width_mm: cmd }, extra));
    return { object_detected: !!r.object_detected, holding: r.grasped_object || null, released: r.released_object || null };
  }

  async stop() { return this.client.call('stop', {}); }

  async unlock() {
    const st = await this.client.call('get_robot_status', {});
    if (st.robot_mode === 'POWER_OFF') await this.client.call('power', { action: 'on' });
    if (st.safety_status !== 'NORMAL') await this.client.call('unlock_protective_stop', {});
    const g = await this.client.call('get_robot_status', {});
    if (!g.gripper.activated) await this.client.call('gripper_activate', {});
  }
}
