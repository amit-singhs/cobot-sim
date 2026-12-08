/**
 * High-level robot skills. Each public skill:
 *   1. checks the robot is ready and nothing else is running (lock)
 *   2. reads where everything is (robot sensing, or workcell memory)
 *   3. plans every pose in code (no guessing by the LLM)
 *   4. executes step by step, waiting for each motion to finish
 *   5. verifies the result and reports honestly
 */
import {
  normObject, label, describeObject, resolveObject, resolveMany, resolveDestination, objectsOnTop, supportAt,
  findFreeSpot, inWorkspace, mapDir, directionWord, isFree, nearbySpots,
} from './world.js';
import { planGrasp, placeTcpZ, travelZ } from './planner.js';
import { Run, Busy, Cancelled } from './executor.js';
import { round, cm, wrapDeg, dist2, lower } from './util.js';

const MEMORY_KEY = 'task-skills.world';

export class Skills {
  constructor({ adapter, lock, storage, cfg }) {
    this.adapter = adapter;
    this.lock = lock;
    this.storage = storage;
    this.cfg = cfg;
    this.last = null;
  }

  /* =========================================================== memory */

  async memory() {
    const raw = await Promise.resolve(this.storage.getItem(MEMORY_KEY));
    let m = null;
    try { m = raw ? JSON.parse(raw) : null; } catch (e) { m = null; }
    if (!m) m = { objects: (this.cfg.objects || []).map((o) => Object.assign({}, o)), origins: {}, held: null, lastId: null };
    return m;
  }

  async saveMemory(m) { await Promise.resolve(this.storage.setItem(MEMORY_KEY, JSON.stringify(m))); }

  /** Current robot state + objects (normalised) + the held object, if any. */
  async world() {
    const state = await this.adapter.state();
    const mem = await this.memory();
    const info = this.adapter.info();
    let objects;
    if (info.sensesObjects) {
      objects = (await this.adapter.objects()).map(normObject);
      const heldId = state.gripper.holding;
      objects.forEach((o) => { o.held = !!(heldId && o.id === heldId); });
      if (heldId) {
        const h = objects.find((o) => o.held);
        if (h && (!mem.held || mem.held.id !== heldId)) {
          mem.held = { id: heldId, gripOffset: state.tcp.z - h.bottom, yawOffset: wrapDeg(h.yaw - state.tcp.yaw) };
        }
      } else if (mem.held) {
        mem.held = null;
      }
    } else {
      objects = mem.objects.map(normObject);
      if (mem.held) {
        const h = objects.find((o) => o.id === mem.held.id);
        if (h) {
          h.held = true;
          h.x = state.tcp.x; h.y = state.tcp.y;
          const bottom = state.tcp.z - mem.held.gripOffset;
          h.z = bottom + h.half[2]; h.bottom = bottom; h.top = bottom + h.size[2];
          h.yaw = wrapDeg(state.tcp.yaw + (mem.held.yawOffset || 0));
        }
      }
    }
    const held = objects.find((o) => o.held) || null;
    return { state, objects, held, mem };
  }

  /* ========================================================= plumbing */

  async begin(op, detail) {
    // make sure no other skill runs, and the robot is not being moved by someone else
    const token = await this.lock.acquire(op, detail);
    try {
      const st = await this.adapter.state();
      if (st.power === 'off') throw new Error('The robot is powered off. Call recover to power it on.');
      if (st.safety && st.safety !== 'NORMAL') {
        throw new Error(`The robot is in ${st.safety}${st.fault ? ' (' + st.fault + ')' : ''}. Call recover first.`);
      }
      if (st.moving || st.queued > 0) {
        throw new Busy('Busy: the robot is still moving (commands from another client). Wait until it stops, or call stop.');
      }
    } catch (e) {
      await this.lock.release(token);
      throw e;
    }
    return new Run(this.adapter, this.lock, token, this.cfg);
  }

  /** Wrap a skill body: lock, run, always release, consistent result. */
  async perform(op, detail, body) {
    const run = await this.begin(op, detail);
    try {
      const summary = await body(run);
      const out = { ok: true, summary, steps: run.steps };
      this.last = { op, ok: true, summary, at: Date.now() };
      return out;
    } catch (e) {
      let message = e.message;
      if (e instanceof Cancelled) message = e.message;
      // leave the arm in a known state after a failure
      if (!(e instanceof Cancelled)) {
        try { await this.adapter.stop(); } catch (x) { /* ignore */ }
      }
      this.last = { op, ok: false, summary: message, at: Date.now() };
      const err = new Error(message);
      err.steps = run.steps;
      throw err;
    } finally {
      await this.lock.release(run.token);
    }
  }

  speed(kind) { return this.cfg.speeds[kind]; }

  async ensureTravelHeight(run, w, gripOffset) {
    const z = travelZ(w.objects, gripOffset, this.cfg);
    const t = w.state.tcp;
    if (t.z < z - 0.01) {
      await run.motion('lift to safe height', () => this.adapter.moveTcp({ x: t.x, y: t.y, z, yaw: t.yaw }, { motion: 'linear', speed: this.speed('approach') }));
    }
    return z;
  }

  async reachable(pose, what) {
    const r = await this.adapter.checkReach(pose);
    if (!r.ok) throw new Error(`Can't reach ${what} (x ${cm(pose.x)} cm, y ${cm(pose.y)} cm, z ${cm(pose.z)} cm): ${r.reason}.`);
  }

  /* ============================================== pick / place primitives */

  /** Pick `ob` (moves objects stacked on it out of the way first). Returns notes. */
  async doPick(run, ob) {
    const notes = [];
    let w = await this.world();
    ob = w.objects.find((o) => o.id === ob.id) || ob;
    if (w.held) {
      if (w.held.id === ob.id) return ['already holding it'];
      throw new Error(`I'm already holding the ${label(w.held)}. Place it first (e.g. place it "left").`);
    }
    // clear anything stacked on top (topmost first)
    let onTop = objectsOnTop(ob, w.objects);
    let guard = 0;
    while (onTop.length && guard++ < 6) {
      const top = onTop[0];
      const higher = objectsOnTop(top, w.objects);
      const mover = higher.length ? higher[0] : top;
      const spot = findFreeSpot(ob.x, ob.y + 0.14, mover.radius, w.objects, [mover.id], this.cfg);
      if (!spot) throw new Error(`The ${label(mover)} is on top of the ${label(ob)} and there is no free spot to move it to.`);
      notes.push(`moved the ${label(mover)} off first`);
      await this.doPick(run, mover);
      await this.doPlace(run, { kind: 'point', x: spot.x, y: spot.y, label: 'free spot' });
      w = await this.world();
      ob = w.objects.find((o) => o.id === ob.id);
      onTop = objectsOnTop(ob, w.objects);
    }

    const g = planGrasp(ob, w.state.tcp.yaw, this.cfg);
    const tz = travelZ(w.objects, 0, this.cfg);
    await this.reachable({ x: g.x, y: g.y, z: tz, yaw: g.yaw }, `above the ${label(ob)}`);
    await this.reachable({ x: g.x, y: g.y, z: g.z, yaw: g.yaw }, `the ${label(ob)}`);

    const openTo = Math.min(this.cfg.gripper.stroke_mm, Math.round(g.width * 1000 + 22));
    if (w.state.gripper.width_mm === null || Math.abs(w.state.gripper.width_mm - openTo) > 3) {
      await run.motion(`open gripper to ${openTo} mm`, () => this.adapter.gripper(openTo));
    }
    await this.ensureTravelHeight(run, w, 0);
    await run.travel(`move above the ${label(ob)}`, { x: g.x, y: g.y, z: tz, yaw: g.yaw }, this.speed('travel'));
    await run.motion(`lower to the ${label(ob)}`, () => this.adapter.moveTcp({ x: g.x, y: g.y, z: g.z, yaw: g.yaw }, { motion: 'linear', speed: this.speed('approach') }));
    const grip = await run.motion('close gripper', () => this.adapter.gripper('close', { force_pct: this.cfg.gripper.force_pct }));
    const st = grip.state;
    const sensed = this.adapter.info().sensesObjects;
    const detected = grip.res.object_detected || st.gripper.object_detected;
    if (!detected || (sensed && st.gripper.holding && st.gripper.holding !== ob.id)) {
      await run.motion('open gripper', () => this.adapter.gripper('open'));
      await run.motion('retreat', () => this.adapter.moveTcp({ x: g.x, y: g.y, z: tz, yaw: g.yaw }, { motion: 'linear', speed: this.speed('approach') }));
      throw new Error(`The gripper closed but did not catch the ${label(ob)} (nothing detected between the fingers). Its position may have changed — check with look.`);
    }
    // remember how we hold it
    const mem = (await this.world()).mem;
    mem.held = { id: ob.id, gripOffset: g.z - ob.bottom, yawOffset: wrapDeg(ob.yaw - g.yaw) };
    mem.origins[ob.id] = { x: ob.x, y: ob.y, yaw: ob.yaw, bottom: ob.bottom };
    mem.lastId = ob.id;
    await this.saveMemory(mem);
    await run.motion(`lift the ${label(ob)}`, () => this.adapter.moveTcp({ x: g.x, y: g.y, z: travelZ(w.objects.filter((o) => o.id !== ob.id), g.z - ob.bottom, this.cfg), yaw: g.yaw }, { motion: 'linear', speed: this.speed('approach') }));
    return notes;
  }

  /**
   * Place the held object at a destination ({kind:'on'|'point'|'original', ...}).
   * opts.yaw: explicit tool yaw (for rotate). Returns a sentence.
   */
  async doPlace(run, dest, opts = {}) {
    let w = await this.world();
    const held = w.held;
    if (!held) throw new Error('The gripper is not holding anything. Pick an object first.');
    const hm = w.mem.held || { gripOffset: w.state.tcp.z - held.bottom, yawOffset: 0 };
    const others = w.objects.filter((o) => o.id !== held.id);

    let x, y, supportTop, desc, alignYaw = null;
    if (dest.kind === 'original') {
      const o = w.mem.origins[held.id];
      if (!o) throw new Error(`I don't know where the ${label(held)} came from.`);
      dest = { kind: 'point', x: o.x, y: o.y, label: 'where it was' };
    }
    if (dest.kind === 'on') {
      let target = others.find((o) => o.id === dest.target.id) || dest.target;
      if (target.id === held.id) throw new Error("Can't place an object on itself.");
      // if something already sits on the target, stack on the top of the pile
      let pile = objectsOnTop(target, others), guard = 0;
      while (pile.length && guard++ < 8) { target = pile[0]; pile = objectsOnTop(target, others); }
      x = target.x; y = target.y; supportTop = target.top;
      desc = `on the ${label(target)}`;
      if (held.shape === 'cube' && target.shape === 'cube') alignYaw = target.yaw;
      if (held.radius > target.radius * 1.8) desc += ' (note: it is much larger than its base and may be unstable)';
    } else if (dest.kind === 'point') {
      if (!inWorkspace(dest.x, dest.y, this.cfg)) {
        throw new Error(`${dest.label} (x ${cm(dest.x)} cm, y ${cm(dest.y)} cm) is outside the table area the robot can work in.`);
      }
      const spot = findFreeSpot(dest.x, dest.y, held.radius, others, [], this.cfg);
      if (!spot) throw new Error(`No free space near ${dest.label}.`);
      x = spot.x; y = spot.y;
      supportTop = supportAt(x, y, held.radius, others, [held.id]).top;
      desc = spot.moved > 0.005 ? `${dest.label} (shifted ${cm(spot.moved)} cm to a free spot)` : dest.label;
    } else {
      throw new Error('Unknown destination.');
    }

    // gripper yaw: explicit, aligned with the object below, or keep current
    let yaw = opts.yaw !== undefined ? opts.yaw : w.state.tcp.yaw;
    if (opts.yaw === undefined && alignYaw !== null) {
      const cands = [0, 90, -90, 180, -180].map((k) => wrapDeg(alignYaw + k - (hm.yawOffset || 0)));
      cands.sort((a, b) => Math.abs(wrapDeg(a - w.state.tcp.yaw)) - Math.abs(wrapDeg(b - w.state.tcp.yaw)));
      yaw = cands[0];
    }
    const zPlace = placeTcpZ(supportTop, hm.gripOffset, this.cfg);
    const tz = Math.max(travelZ(others, hm.gripOffset, this.cfg), zPlace + 0.05);
    await this.reachable({ x, y, z: tz, yaw }, `above ${desc}`);
    await this.reachable({ x, y, z: zPlace, yaw }, desc);

    await this.ensureTravelHeight(run, w, hm.gripOffset);
    await run.travel(`carry the ${label(held)} to ${desc}`, { x, y, z: tz, yaw }, this.speed('travel'));
    await run.motion('lower to place', () => this.adapter.moveTcp({ x, y, z: zPlace, yaw }, { motion: 'linear', speed: this.speed('approach') }));
    await run.motion('open gripper', () => this.adapter.gripper('open'));
    await run.motion('retreat up', () => this.adapter.moveTcp({ x, y, z: tz, yaw }, { motion: 'linear', speed: this.speed('approach') }));

    // update memory + verify
    w = await this.world();
    const mem = w.mem;
    const newYaw = wrapDeg(yaw + (hm.yawOffset || 0));
    if (!this.adapter.info().sensesObjects) {
      const mo = mem.objects.find((o) => String(o.id) === held.id);
      if (mo) {
        mo.position = [round(x, 4), round(y, 4), round(supportTop + held.half[2], 4)];
        mo.yaw_deg = round(newYaw, 1);
      }
    } else {
      const now = w.objects.find((o) => o.id === held.id);
      if (now) {
        const off = dist2([now.x, now.y], [x, y]);
        if (off > 0.02 || Math.abs(now.bottom - supportTop) > 0.012) {
          mem.held = null;
          await this.saveMemory(mem);
          throw new Error(`Placed, but the ${label(held)} ended up ${cm(off)} cm away from the target (at x ${cm(now.x)}, y ${cm(now.y)}, z ${cm(now.z)} cm).`);
        }
      }
    }
    mem.held = null;
    mem.lastId = held.id;
    await this.saveMemory(mem);
    return `the ${label(held)} is now ${desc}`;
  }

  /* ====================================================== public skills */

  async look() {
    const w = await this.world();
    const t = w.state.tcp;
    const lines = w.objects.map((o) => '- ' + describeObject(o) + this.stackNote(o, w.objects));
    return {
      ok: true,
      summary: `${w.objects.length} objects on the table. ${w.held ? 'Holding the ' + label(w.held) + '.' : 'Gripper is empty.'}`,
      objects: lines,
      gripper_position_cm: [cm(t.x), cm(t.y), cm(t.z)],
      directions: 'left/right/front/back are as seen by the viewer facing the robot; front is toward the viewer.',
      locations: Object.keys(this.cfg.locations),
    };
  }

  stackNote(o, objects) {
    const under = objects.find((u) => u.id !== o.id && Math.abs(o.bottom - u.top) < 0.012 && dist2([u.x, u.y], [o.x, o.y]) < Math.max(u.radius, o.radius));
    return under ? ` (stacked on the ${label(under)})` : '';
  }

  async pick(objectText) {
    const w0 = await this.world();
    const ob = resolveObject(objectText, w0.objects, { lastId: w0.mem.lastId });
    return this.perform('pick', label(ob), async (run) => {
      const notes = await this.doPick(run, ob);
      return `Picked up the ${label(ob)}${notes.length ? ' (' + notes.join(', ') + ')' : ''}. It is in the gripper.`;
    });
  }

  async place(destinationText, x_cm, y_cm) {
    const w0 = await this.world();
    if (!w0.held) {
      const last = w0.mem.lastId && w0.objects.find((o) => o.id === w0.mem.lastId);
      if (last) return this.moveObject(last.id, destinationText, x_cm, y_cm);
      throw new Error('The gripper is not holding anything. Pick an object first.');
    }
    const dest = this.destination(destinationText, x_cm, y_cm, w0, w0.held);
    return this.perform('place', dest.label, async (run) => {
      const s = await this.doPlace(run, dest);
      return 'Done: ' + s + '.';
    });
  }

  destination(text, x_cm, y_cm, w, moving) {
    if (x_cm !== undefined && x_cm !== null && y_cm !== undefined && y_cm !== null) {
      return { kind: 'point', x: x_cm / 100, y: y_cm / 100, label: `x ${x_cm} cm, y ${y_cm} cm` };
    }
    return resolveDestination(text || '', w.objects, this.cfg, { lastId: w.mem.lastId, movingRadius: moving ? moving.radius : 0.03, excludeId: moving ? moving.id : undefined });
  }

  async moveObject(objectText, destinationText, x_cm, y_cm) {
    const w0 = await this.world();
    const ob = resolveObject(objectText, w0.objects, { lastId: w0.mem.lastId });
    const dest = this.destination(destinationText, x_cm, y_cm, w0, ob);
    if (dest.kind === 'on' && dest.target.id === ob.id) throw new Error("Can't put an object on itself.");
    return this.perform('move_object', `${label(ob)} → ${dest.label}`, async (run) => {
      const notes = await this.doPick(run, ob);
      const s = await this.doPlace(run, dest);
      return `Done: ${s}${notes.length ? ' (' + notes.join(', ') + ')' : ''}.`;
    });
  }

  /**
   * Gesture demo: pick the object from wherever it is now and put it down
   * somewhere new close by. Safe to call again and again:
   *   - always re-reads the object's current position first;
   *   - a call that arrives while a move is running is refused with "Busy"
   *     (nothing is queued, so repeated pinches never pile up);
   *   - if a previous run was interrupted with the object still in the gripper,
   *     it just places it;
   *   - the new spot stays inside the demo zone and avoids recent spots.
   */
  async gesturePickPlace(objectText) {
    const w0 = await this.world();
    if (!w0.objects.length) throw new Error('There is nothing on the table to pick.');
    let ob;
    if (objectText && String(objectText).trim()) ob = resolveObject(objectText, w0.objects, { lastId: w0.mem.lastId });
    else if (w0.held) ob = w0.held;
    else if (w0.objects.length === 1) ob = w0.objects[0];
    else ob = resolveObject(this.cfg.demo_object || 'green cube', w0.objects, { lastId: w0.mem.lastId });

    return this.perform('gesture_pick_place', label(ob), async (run) => {
      const w = await this.world();
      const cur = w.objects.find((o) => o.id === ob.id) || ob;
      const recent = (w.mem.recent && w.mem.recent[cur.id]) || [];
      // choose a reachable spot (the object's current place counts as "recent")
      const cands = nearbySpots(cur, w.objects, this.cfg, { recent: recent.concat([[cur.x, cur.y]]) });
      let spot = null;
      const tz = this.cfg.heights.travel;
      for (let i = 0; i < cands.length && i < 8 && !spot; i++) {
        const c = cands[i];
        const a = await this.adapter.checkReach({ x: c.x, y: c.y, z: tz, yaw: w.state.tcp.yaw });
        const b = a.ok && await this.adapter.checkReach({ x: c.x, y: c.y, z: cur.half[2] + 0.01, yaw: w.state.tcp.yaw });
        if (a.ok && b && b.ok) spot = c;
      }
      if (!spot) throw new Error(`I couldn't find a free, reachable spot near the ${label(cur)}.`);

      const notes = cur.held ? [] : await this.doPick(run, cur);
      const from = [round(cur.x, 3), round(cur.y, 3)];
      const s = await this.doPlace(run, { kind: 'point', x: spot.x, y: spot.y, label: `at a new spot ${cm(dist2(from, [spot.x, spot.y]))} cm away` });

      const mem = await this.memory();
      mem.recent = mem.recent || {};
      mem.recent[cur.id] = [from].concat(mem.recent[cur.id] || []).slice(0, 3);
      await this.saveMemory(mem);
      return `Done: ${s}${notes.length ? ' (' + notes.join(', ') + ')' : ''}. ` +
        `Moved from x ${cm(from[0])}, y ${cm(from[1])} cm to x ${cm(spot.x)}, y ${cm(spot.y)} cm.`;
    });
  }

  /** Slide an object by a distance in a direction ("move the cube 10 cm left"). */
  async shiftObject(objectText, direction, distance_cm) {
    const w0 = await this.world();
    const ob = resolveObject(objectText, w0.objects, { lastId: w0.mem.lastId });
    const d = directionWord(direction);
    const vec = { left: [-1, 0], right: [1, 0], front: [0, -1], back: [0, 1] }[d];
    if (!vec) throw new Error('direction must be left, right, front or back.');
    const v = mapDir(vec, this.cfg);
    const dist = (distance_cm || 10) / 100;
    const dest = { kind: 'point', x: ob.x + v[0] * dist, y: ob.y + v[1] * dist, label: `${cm(dist)} cm to the ${d}` };
    return this.perform('move_object', `${label(ob)} ${dest.label}`, async (run) => {
      await this.doPick(run, ob);
      const s = await this.doPlace(run, dest);
      return 'Done: ' + s + '.';
    });
  }

  async stack(objectsText, baseText) {
    const w0 = await this.world();
    if (!String(objectsText || '').trim()) throw new Error('List the objects to stack, e.g. "cube-1, cube-2".');
    const list = resolveMany(objectsText, w0.objects, { includeHeld: true });
    let base;
    if (baseText) base = resolveObject(baseText, w0.objects, {});
    else base = list.shift();
    const movers = list.filter((o) => o.id !== base.id);
    if (!movers.length) throw new Error('Need at least two different objects to stack.');
    return this.perform('stack', `${movers.map(label).join(', ')} on ${label(base)}`, async (run) => {
      let top = base;
      for (const o of movers) {
        await this.doPick(run, o);
        await this.doPlace(run, { kind: 'on', target: top, label: 'on ' + label(top) });
        top = o;
      }
      return `Done: stacked ${movers.map(label).join(', then ')} on the ${label(base)}.`;
    });
  }

  async swap(aText, bText) {
    const w0 = await this.world();
    const a = resolveObject(aText, w0.objects, {});
    const b = resolveObject(bText, w0.objects, { excludeId: a.id });
    if (a.id === b.id) throw new Error('Name two different objects to swap.');
    const placeOf = (o) => (o.held && w0.mem.origins[o.id] ? { x: w0.mem.origins[o.id].x, y: w0.mem.origins[o.id].y } : { x: o.x, y: o.y });
    return this.perform('swap', `${label(a)} ↔ ${label(b)}`, async (run) => {
      const pa = placeOf(a), pb = placeOf(b);
      const w = await this.world();
      const tmp = findFreeSpot((pa.x + pb.x) / 2, (pa.y + pb.y) / 2 - 0.15, Math.max(a.radius, b.radius), w.objects, [a.id], this.cfg);
      if (!tmp) throw new Error('No free spot to park an object during the swap.');
      await this.doPick(run, a);
      await this.doPlace(run, { kind: 'point', x: tmp.x, y: tmp.y, label: 'a temporary spot' });
      await this.doPick(run, b);
      await this.doPlace(run, { kind: 'point', x: pa.x, y: pa.y, label: `the ${label(a)}'s old place` });
      await this.doPick(run, a);
      await this.doPlace(run, { kind: 'point', x: pb.x, y: pb.y, label: `the ${label(b)}'s old place` });
      return `Done: swapped the ${label(a)} and the ${label(b)}.`;
    });
  }

  async rotateObject(objectText, degrees) {
    const w0 = await this.world();
    const ob = resolveObject(objectText, w0.objects, { lastId: w0.mem.lastId });
    const deg = Number(degrees);
    if (!isFinite(deg) || deg === 0) throw new Error('Give the rotation in degrees, e.g. 45 or -90.');
    // put it back on whatever it stood on (table or another object)
    const under = w0.objects.find((u) => u.id !== ob.id && Math.abs(ob.bottom - u.top) < 0.012 && dist2([u.x, u.y], [ob.x, ob.y]) < Math.max(u.radius, ob.radius));
    return this.perform('rotate_object', `${label(ob)} by ${deg}°`, async (run) => {
      await this.doPick(run, ob);
      const w = await this.world();
      const yaw = wrapDeg(w.state.tcp.yaw + deg);
      const dest = under ? { kind: 'on', target: under, label: 'on the ' + label(under) } : { kind: 'point', x: ob.x, y: ob.y, label: 'its place' };
      await this.doPlace(run, dest, { yaw });
      return `Done: rotated the ${label(ob)} by ${deg}° in place.`;
    });
  }

  async arrange(objectsText, pattern, locationText, spacing_cm) {
    const w0 = await this.world();
    const list = resolveMany(objectsText, w0.objects, {});
    if (list.length < 2) throw new Error('Need at least two objects to arrange.');
    const pat = lower(pattern || 'row');
    let center = this.cfg.locations.center;
    if (locationText) {
      const d = resolveDestination(locationText, w0.objects, this.cfg, {});
      if (d.kind !== 'point') throw new Error('The arrangement location must be a spot on the table (e.g. "center", "back").');
      center = [d.x, d.y];
    }
    const maxD = Math.max(...list.map((o) => o.radius * 2));
    const gap = spacing_cm ? spacing_cm / 100 : maxD + 0.04;
    const axis = pat === 'column' ? mapDir([0, 1], this.cfg) : mapDir([1, 0], this.cfg);
    // order along the axis by current position to avoid crossings
    list.sort((p, q) => (p.x * axis[0] + p.y * axis[1]) - (q.x * axis[0] + q.y * axis[1]));
    const slots = list.map((_, i) => {
      const k = i - (list.length - 1) / 2;
      return { x: round(center[0] + axis[0] * gap * k, 4), y: round(center[1] + axis[1] * gap * k, 4) };
    });
    for (const s of slots) {
      if (!inWorkspace(s.x, s.y, this.cfg)) throw new Error(`The ${pat} doesn't fit there — try fewer objects, a smaller spacing or another location.`);
    }
    return this.perform('arrange', `${list.length} objects in a ${pat}`, async (run) => {
      for (let i = 0; i < list.length; i++) {
        let w = await this.world();
        const o = w.objects.find((x) => x.id === list[i].id);
        const s = slots[i];
        if (dist2([o.x, o.y], [s.x, s.y]) < 0.01 && o.bottom < 0.01) continue;
        // move anything sitting in this slot out of the way (park it behind the row)
        const blockers = w.objects.filter((b) => b.id !== o.id && !b.held && dist2([b.x, b.y], [s.x, s.y]) < b.radius + o.radius + 0.01);
        for (const b of blockers) {
          w = await this.world();
          const park = findFreeSpot(s.x + 0.0, s.y + 0.16, b.radius, w.objects, [b.id], this.cfg);
          if (!park) throw new Error('No free space to move blocking objects out of the way.');
          await this.doPick(run, b);
          await this.doPlace(run, { kind: 'point', x: park.x, y: park.y, label: 'out of the way' });
        }
        await this.doPick(run, o);
        await this.doPlace(run, { kind: 'point', x: s.x, y: s.y, label: `${pat} slot ${i + 1}` });
      }
      return `Done: arranged ${list.map(label).join(', ')} in a ${pat}.`;
    });
  }

  async moveArm(to, direction, distance_cm) {
    const w0 = await this.world();
    return this.perform('move_arm', to || direction || '', async (run) => {
      const t = w0.state.tcp;
      if (to && /^(home|start|rest|ready|default)/i.test(String(to).trim())) {
        if (t.z < 0.15) await this.ensureTravelHeight(run, w0, w0.mem.held ? w0.mem.held.gripOffset : 0);
        await run.motion('move home', () => this.adapter.moveJoints(this.cfg.home_joints_deg, { speed: this.speed('joint') }));
        return 'Done: the arm is at its home position.';
      }
      if (to) {
        let x, y, what;
        try {
          const d = resolveDestination(to, w0.objects, this.cfg, {});
          if (d.kind === 'on') { x = d.target.x; y = d.target.y; what = 'above the ' + label(d.target); }
          else if (d.kind === 'point') { x = d.x; y = d.y; what = 'above ' + d.label; }
          else throw new Error('unknown');
        } catch (e) {
          throw new Error(`Don't know where "${to}" is. ${e.message}`);
        }
        const z = travelZ(w0.objects, w0.mem.held ? w0.mem.held.gripOffset : 0, this.cfg);
        await this.reachable({ x, y, z, yaw: t.yaw }, what);
        await this.ensureTravelHeight(run, w0, w0.mem.held ? w0.mem.held.gripOffset : 0);
        await run.travel('move ' + what, { x, y, z, yaw: t.yaw }, this.speed('travel'));
        return `Done: the gripper is ${what}.`;
      }
      const d = directionWord(direction || '');
      if (!d || d === 'center') throw new Error('Give "to" (home, an object or a place) or a direction: up, down, left, right, front, back.');
      const dist = (distance_cm || 10) / 100;
      let nx = t.x, ny = t.y, nz = t.z;
      if (d === 'up') nz += dist;
      else if (d === 'down') nz -= dist;
      else {
        const v = mapDir({ left: [-1, 0], right: [1, 0], front: [0, -1], back: [0, 1] }[d], this.cfg);
        nx += v[0] * dist; ny += v[1] * dist;
      }
      // never drive the fingers (or a held object) into the table or an object
      const below = supportAt(nx, ny, 0.03, w0.objects.filter((o) => !o.held), []).top;
      const minZ = below + (w0.mem.held ? w0.mem.held.gripOffset : this.cfg.gripper.tcp_to_fingertip_m) + 0.01;
      let note = '';
      if (nz < minZ) { nz = minZ; note = ' (stopped just above the surface below)'; }
      await this.reachable({ x: nx, y: ny, z: nz, yaw: t.yaw }, 'that position');
      await run.motion(`move ${d} ${cm(dist)} cm`, () => this.adapter.moveTcp({ x: nx, y: ny, z: nz, yaw: t.yaw }, { motion: 'linear', speed: this.speed('approach') }));
      return `Done: moved ${d}${note}. Gripper at x ${cm(nx)}, y ${cm(ny)}, z ${cm(nz)} cm.`;
    });
  }

  async gripper(action) {
    const a = lower(action);
    if (a !== 'open' && a !== 'close') throw new Error('action must be "open" or "close".');
    return this.perform('gripper', a, async (run) => {
      const w = await this.world();
      if (a === 'open') {
        const held = w.held;
        await run.motion('open gripper', () => this.adapter.gripper('open'));
        if (held) {
          const mem = (await this.world()).mem;
          if (!this.adapter.info().sensesObjects) {
            const mo = mem.objects.find((o) => String(o.id) === held.id);
            const sup = supportAt(held.x, held.y, held.radius, w.objects.filter((o) => o.id !== held.id), []).top;
            if (mo) mo.position = [round(held.x, 4), round(held.y, 4), round(sup + held.half[2], 4)];
          }
          mem.held = null;
          await this.saveMemory(mem);
          return `Opened the gripper and released the ${label(held)}; it dropped onto the surface below.`;
        }
        return 'Opened the gripper.';
      }
      const r = await run.motion('close gripper', () => this.adapter.gripper('close', { force_pct: this.cfg.gripper.force_pct }));
      const det = r.res.object_detected || r.state.gripper.object_detected;
      return det ? `Closed the gripper on an object${r.state.gripper.holding ? ' (' + r.state.gripper.holding + ')' : ''}.` : 'Closed the gripper (nothing between the fingers).';
    });
  }

  async gesture(name, objectText) {
    const g = lower(name || 'wave');
    const w0 = await this.world();
    const H = this.cfg.home_joints_deg;
    return this.perform('gesture', g, async (run) => {
      const j = (q, label, fast) => run.motion(label, () => this.adapter.moveJoints(q, fast ? { speed: 2.0, accel: 6.0 } : { speed: 1.2, accel: 2.0 }));
      if (g === 'wave' || g === 'hello' || g === 'hi' || g === 'greet') {
        if (w0.held) throw new Error(`Put down the ${label(w0.held)} before waving.`);
        await this.ensureTravelHeight(run, w0, 0);
        await j([0, -15, -35, -60, 90, 0], 'raise the hand');
        for (let i = 0; i < 3; i++) {
          await j([0, -15, -30, -95, 90, 0], 'wave', true);
          await j([0, -15, -40, -25, 90, 0], 'wave', true);
        }
        await j([0, -15, -35, -60, 90, 0], 'lower the hand');
        await j(H, 'back home');
        return 'Done: waved hello.';
      }
      if (g === 'nod' || g === 'yes') {
        const st = await this.adapter.state();
        const q = st.joints_deg.slice();
        for (let i = 0; i < 2; i++) {
          await j([q[0], q[1], q[2], q[3] - 20, q[4], q[5]], 'nod', true);
          await j(q, 'nod', true);
        }
        return 'Done: nodded.';
      }
      if (g === 'shake' || g === 'no') {
        const st = await this.adapter.state();
        const q = st.joints_deg.slice();
        for (let i = 0; i < 2; i++) {
          await j([q[0], q[1], q[2], q[3], q[4], q[5] + 30], 'shake', true);
          await j([q[0], q[1], q[2], q[3], q[4], q[5] - 30], 'shake', true);
        }
        await j(q, 'shake', true);
        return 'Done: shook the gripper "no".';
      }
      if (g === 'point' || g === 'show') {
        if (!objectText) throw new Error('Say what to point at, e.g. gesture point at "orange cube".');
        const ob = resolveObject(objectText, w0.objects, {});
        const z = ob.top + 0.12;
        await this.ensureTravelHeight(run, w0, w0.mem.held ? w0.mem.held.gripOffset : 0);
        await run.travel(`point at the ${label(ob)}`, { x: ob.x, y: ob.y, z: Math.max(z, travelZ(w0.objects, 0, this.cfg)), yaw: w0.state.tcp.yaw }, this.speed('travel'));
        await run.motion('point down', () => this.adapter.moveTcp({ x: ob.x, y: ob.y, z, yaw: w0.state.tcp.yaw }, { motion: 'linear', speed: this.speed('approach') }));
        return `Done: pointing at the ${label(ob)}.`;
      }
      if (g === 'present' || g === 'offer' || g === 'hand over' || g === 'handover') {
        const p = this.cfg.locations['present'] || this.cfg.locations.front;
        await this.ensureTravelHeight(run, w0, w0.mem.held ? w0.mem.held.gripOffset : 0);
        await run.travel('present toward the viewer', { x: p[0], y: p[1], z: 0.34, yaw: w0.state.tcp.yaw }, this.speed('travel'));
        return w0.held ? `Done: presenting the ${label(w0.held)} to the viewer.` : 'Done: gripper presented toward the viewer.';
      }
      throw new Error('Unknown gesture. Use wave, nod, shake, point (with an object) or present.');
    });
  }

  async status() {
    const cur = await this.lock.current();
    let w = null, err = null;
    try { w = await this.world(); } catch (e) { err = e.message; }
    if (!w) return { ok: false, summary: 'Robot not reachable: ' + err };
    const s = w.state;
    return {
      ok: true,
      summary: cur
        ? `Busy: ${cur.op}${cur.detail ? ' (' + cur.detail + ')' : ''}, step ${cur.step}: ${cur.stepName}.`
        : `Idle. ${s.safety !== 'NORMAL' ? 'Robot is in ' + s.safety + ' — call recover. ' : ''}${w.held ? 'Holding the ' + label(w.held) + '.' : 'Gripper empty.'}`,
      busy: !!cur,
      robot: {
        moving: s.moving, safety: s.safety, power: s.power,
        gripper_position_cm: [cm(s.tcp.x), cm(s.tcp.y), cm(s.tcp.z)],
        gripper_open_mm: s.gripper.width_mm,
        holding: w.held ? label(w.held) : null,
      },
      last_result: this.last,
      adapter: this.adapter.info(),
    };
  }

  /** Always allowed: cancels the running skill and stops the arm immediately. */
  async stop() {
    const cur = await this.lock.requestCancel();
    await this.adapter.stop();
    return { ok: true, summary: cur ? `Stopped "${cur.op}" and halted the arm.` : 'Arm halted (nothing was running).' };
  }

  /** Clear a protective stop / power the arm on and bring it to a safe pose. */
  async recover() {
    if (await this.lock.current()) {
      throw new Busy('A task is still running. Call stop first, then recover.');
    }
    await this.adapter.unlock();
    const w0 = await this.world();
    return this.perform('recover', '', async (run) => {
      const t = w0.state.tcp;
      const clear = Math.min(t.z + 0.08, 0.4);
      try {
        await run.motion('back off upward', () => this.adapter.moveTcp({ x: t.x, y: t.y, z: clear, yaw: t.yaw }, { motion: 'linear', speed: 0.05 }));
      } catch (e) { /* if moving up is not possible, go straight home */ }
      await run.motion('move home', () => this.adapter.moveJoints(this.cfg.home_joints_deg, { speed: 0.8 }));
      return `Recovered: safety is normal and the arm is home${w0.held ? ' (still holding the ' + label(w0.held) + ')' : ''}.`;
    });
  }

  /** Reset the workcell memory (robots that cannot see objects). */
  async resetMemory() {
    await this.saveMemory({ objects: (this.cfg.objects || []).map((o) => Object.assign({}, o)), origins: {}, held: null, lastId: null });
    return { ok: true, summary: 'Workcell memory reset to the configured object positions.' };
  }

  /** Tell the memory where an object is (robots without object sensing). */
  async setObject(spec) {
    const mem = await this.memory();
    const i = mem.objects.findIndex((o) => String(o.id) === spec.id);
    const o = {
      id: spec.id, shape: spec.shape || 'cube',
      size_m: [spec.size_cm / 100, spec.size_cm / 100, (spec.height_cm || spec.size_cm) / 100],
      color: spec.color || '#888888',
      position: [spec.x_cm / 100, spec.y_cm / 100, (spec.height_cm || spec.size_cm) / 200 + (spec.on_z_cm || 0) / 100],
      yaw_deg: spec.yaw_deg || 0,
    };
    if (i >= 0) mem.objects[i] = o; else mem.objects.push(o);
    await this.saveMemory(mem);
    return { ok: true, summary: `Remembered the ${spec.id} at x ${spec.x_cm} cm, y ${spec.y_cm} cm.` };
  }
}

export function splitList(text) {
  if (Array.isArray(text)) return text.map(String).filter(Boolean);
  return String(text || '')
    .split(/\s*(?:,|;|\band then\b|\bthen\b|\band\b|&)\s*/i)
    .map((s) => s.replace(/^(the|a|an)\s+/i, '').trim())
    .filter(Boolean);
}

export { isFree, Busy };
