/**
 * Robot adapter interface. task-skills only ever talks to a robot through
 * these methods, so any arm can be plugged in by writing (or configuring)
 * one adapter. All positions are robot base frame, metres; angles degrees.
 *
 *   info()                         { name, kind, sensesObjects }
 *   state()                        { joints_deg[6], tcp:{x,y,z,yaw}, moving, queued, safety, power,
 *                                    gripper:{ width_mm, object_detected, holding } }
 *   objects()                      [{ id, shape, size_m, color, position, yaw_deg }] or null (cannot sense)
 *   checkReach(pose)               { ok, reason }            pose = { x, y, z, yaw } with tool pointing down
 *   moveTcp(pose, opts)            { warning? }              opts = { motion: 'linear'|'joint', speed }
 *   moveJoints(q_deg, opts)        { warning? }
 *   gripper(cmd, opts)             { object_detected, holding? }   cmd = 'open' | 'close' | width in mm
 *   stop(), unlock()
 *   waitIdle(timeoutS)             resolves with state() once the arm has stopped
 */
import { sleep } from '../util.js';

export class BaseAdapter {
  constructor(client, cfg) {
    this.client = client;
    this.cfg = cfg;
  }

  info() { return { name: 'base', kind: 'abstract', sensesObjects: false }; }

  async waitIdle(timeoutS = 90, shouldCancel) {
    const t0 = Date.now();
    let st = await this.state();
    while (st.moving || st.queued > 0) {
      if (shouldCancel && (await shouldCancel())) return st;
      if ((Date.now() - t0) / 1000 > timeoutS) throw new Error('Timed out waiting for the arm to finish moving.');
      await sleep(Math.min(400, Math.max(80, (st.time_to_idle_s || 0.2) * 500)));
      st = await this.state();
    }
    return st;
  }
}
