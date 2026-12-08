/**
 * Runs one skill at a time against the robot:
 *   - an operation lock: while a skill runs, other motion requests are refused
 *     ("busy") — status/look/stop are always allowed
 *   - stop: cancels the running skill between steps and stops the arm at once
 *   - every motion waits until the arm has actually stopped, and checks the
 *     safety state, so a skill never reports success for a move that failed
 */
import { sleep } from './util.js';

const LOCK_KEY = 'task-skills.lock';
const CANCEL_KEY = 'task-skills.cancel';
const LEASE_S = 30;

function now() { return Date.now() / 1000; }
let acquireChain = Promise.resolve();

export class Busy extends Error {}
export class Cancelled extends Error {}

export class OperationLock {
  constructor(storage) { this.storage = storage; }

  async get(key) {
    const v = await Promise.resolve(this.storage.getItem(key));
    if (!v) return null;
    try { return JSON.parse(v); } catch (e) { return null; }
  }

  async set(key, val) { await Promise.resolve(this.storage.setItem(key, val === null ? '' : JSON.stringify(val))); }

  /** The running operation, or null (an operation whose heartbeat stopped >30 s ago is considered dead). */
  async current() {
    const l = await this.get(LOCK_KEY);
    if (!l) return null;
    if (now() - l.heartbeat > LEASE_S) return null;
    return l;
  }

  acquire(op, detail) {
    // serialise acquisitions inside this process so two requests can't both win
    const p = acquireChain.then(() => this._acquire(op, detail));
    acquireChain = p.then(() => {}, () => {});
    return p;
  }

  async _acquire(op, detail) {
    const cur = await this.current();
    if (cur) {
      throw new Busy(`Busy: "${cur.op}" is in progress (step ${cur.step || 0}: ${cur.stepName || 'starting'}). ` +
        'Wait until it finishes (check with status) or call stop.');
    }
    const token = Math.random().toString(36).slice(2, 10);
    await this.set(LOCK_KEY, { token, op, detail: detail || '', started: now(), heartbeat: now(), step: 0, stepName: 'starting' });
    await this.set(CANCEL_KEY, null);
    return token;
  }

  async heartbeat(token, step, stepName) {
    const l = await this.get(LOCK_KEY);
    if (!l || l.token !== token) return;
    l.heartbeat = now();
    l.step = step;
    l.stepName = stepName;
    await this.set(LOCK_KEY, l);
  }

  async release(token) {
    const l = await this.get(LOCK_KEY);
    if (l && l.token === token) await this.set(LOCK_KEY, null);
  }

  async requestCancel() {
    const l = await this.current();
    if (l) await this.set(CANCEL_KEY, { token: l.token, at: now() });
    return l;
  }

  async isCancelled(token) {
    const c = await this.get(CANCEL_KEY);
    return !!(c && c.token === token);
  }

  async forceRelease() { await this.set(LOCK_KEY, null); }
}

/** One running skill: a list of steps with motion verification and cancellation. */
export class Run {
  constructor(adapter, lock, token, cfg) {
    this.adapter = adapter;
    this.lock = lock;
    this.token = token;
    this.cfg = cfg;
    this.steps = [];
    this.n = 0;
  }

  async checkpoint(name) {
    this.n++;
    if (await this.lock.isCancelled(this.token)) throw new Cancelled('Stopped on request before "' + name + '".');
    await this.lock.heartbeat(this.token, this.n, name);
  }

  log(name, note) { this.steps.push(note ? `${name} (${note})` : name); }

  /** Run a robot motion and wait until it has really finished. */
  async motion(name, fn) {
    await this.checkpoint(name);
    let res;
    try {
      res = await fn();
    } catch (e) {
      throw new Error(`Step "${name}" was refused by the robot: ${e.message}`);
    }
    if (res && res.warning && /PROTECTIVE STOP/i.test(res.warning)) {
      // the simulator predicts a collision: don't let it happen
      await this.adapter.stop();
      throw new Error(`Step "${name}" would collide (${res.warning.replace(/^PROTECTIVE STOP predicted after [\d.]+ s:\s*/, '')}). Movement cancelled before contact.`);
    }
    const st = await this.adapter.waitIdle(this.cfg.timeouts.motion_s, () => this.lock.isCancelled(this.token));
    if (await this.lock.isCancelled(this.token)) throw new Cancelled(`Stopped on request during "${name}".`);
    if (st.safety && st.safety !== 'NORMAL') {
      throw new Error(`Step "${name}" ended in ${st.safety}${st.fault ? ': ' + st.fault : ''}.`);
    }
    if (st.power === 'off') throw new Error(`Robot powered off during "${name}".`);
    this.log(name);
    return { res, state: st };
  }

  /** Try a straight-line move; if the robot refuses it (singularity, workspace), use a joint move. */
  async travel(name, pose, speed) {
    try {
      return await this.motion(name, () => this.adapter.moveTcp(pose, { motion: 'linear', speed }));
    } catch (e) {
      if (e instanceof Cancelled || /collide|PROTECTIVE|STOP/i.test(e.message)) throw e;
      return this.motion(name + ' (joint move)', () => this.adapter.moveTcp(pose, { motion: 'joint' }));
    }
  }
}

export { sleep };
