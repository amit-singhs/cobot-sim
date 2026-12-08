/**
 * World model: the objects around the robot, how people name them, and where
 * things can go. Robot-agnostic — positions come from the robot adapter
 * (sensing) or from the workcell memory (robots that cannot see).
 */
import { colorName, colorWord, colorsNear } from './colors.js';
import { round, cm, dist2, lower } from './util.js';

const SHAPES = {
  cube: 'cube', cubes: 'cube', block: 'cube', blocks: 'cube', box: 'cube', boxes: 'cube', square: 'cube', brick: 'cube', dice: 'cube',
  cylinder: 'cylinder', cylinders: 'cylinder', can: 'cylinder', tube: 'cylinder', round: 'cylinder', bottle: 'cylinder', cup: 'cylinder', puck: 'cylinder', roll: 'cylinder', pillar: 'cylinder',
};
const PRONOUNS = ['it', 'that', 'this', 'them', 'one', 'object', 'thing', 'item', 'held'];

/* ------------------------------------------------------------ objects */

/** Normalise one object description coming from an adapter / memory. */
export function normObject(o) {
  const size = o.size_m || o.size || [0.05, 0.05, 0.05];
  const pos = o.position || o.p || [o.x, o.y, o.z];
  const shape = o.shape === 'cylinder' ? 'cylinder' : 'cube';
  const ob = {
    id: String(o.id),
    shape,
    size: [size[0], size[1] !== undefined ? size[1] : size[0], size[2] !== undefined ? size[2] : size[0]],
    color: o.color || null,
    colorName: o.color_name || colorName(o.color) || null,
    x: pos[0], y: pos[1], z: pos[2],
    yaw: o.yaw_deg !== undefined ? o.yaw_deg : (o.yaw || 0),
    held: !!o.held,
  };
  ob.half = [ob.size[0] / 2, ob.size[1] / 2, ob.size[2] / 2];
  ob.top = ob.z + ob.half[2];
  ob.bottom = ob.z - ob.half[2];
  ob.radius = shape === 'cylinder' ? ob.half[0] : Math.sqrt(ob.half[0] * ob.half[0] + ob.half[1] * ob.half[1]);
  return ob;
}

export function label(ob) {
  if (!ob) return 'nothing';
  return `${ob.colorName ? ob.colorName + ' ' : ''}${ob.shape} (${ob.id})`;
}

export function describeObject(ob) {
  return `${label(ob)}: ${cm(ob.size[0])}×${cm(ob.size[1])}×${cm(ob.size[2])} cm at x ${cm(ob.x)} cm, y ${cm(ob.y)} cm` +
    `, top ${cm(ob.top)} cm${ob.held ? ', held by the gripper' : ''}`;
}

/** Objects resting on top of `ob`. */
export function objectsOnTop(ob, objects) {
  return objects.filter((o) => o.id !== ob.id && !o.held && Math.abs(o.bottom - ob.top) < 0.012 &&
    dist2([o.x, o.y], [ob.x, ob.y]) < Math.max(ob.radius, o.radius));
}

/** What an object at (x, y) would rest on: highest top below `fromZ` whose footprint overlaps. */
export function supportAt(x, y, radius, objects, excludeIds, fromZ = 10) {
  let top = 0, under = null;
  for (const o of objects) {
    if (o.held || (excludeIds || []).indexOf(o.id) >= 0) continue;
    if (o.top > fromZ + 0.005) continue;
    if (dist2([o.x, o.y], [x, y]) < Math.max(o.radius, radius) * 0.9 && o.top > top) { top = o.top; under = o; }
  }
  return { top, under };
}

/* ----------------------------------------------------- name resolution */

function tokens(text) {
  return lower(text).replace(/[^a-z0-9\s-]/g, ' ').split(/\s+/).filter(Boolean);
}

/**
 * Find the object a person means: "gray cylinder", "the orange one", "cube-2",
 * "cube 1", "the big cube", "it". Throws a helpful error if nothing or more
 * than one object fits.
 */
export function resolveObject(text, objects, ctx = {}) {
  const t = lower(text).trim();
  if (!objects.length) throw new Error('There are no objects on the table.');
  if (!t) throw new Error('Say which object, e.g. "gray cylinder" or "cube-1".');

  // exact id ("cube-1", "cube 1", "cube_1")
  const idLike = t.replace(/\s+/g, '-').replace(/_/g, '-');
  for (const o of objects) {
    if (lower(o.id) === t || lower(o.id) === idLike || idLike.indexOf(lower(o.id)) >= 0) return o;
  }

  const words = tokens(t);
  const shape = words.map((w) => SHAPES[w]).find(Boolean) || null;
  const colors = words.map(colorWord).filter(Boolean);
  const color = colors.length ? colors[0] : null;
  const wantsBig = words.some((w) => ['big', 'bigger', 'biggest', 'large', 'larger', 'largest', 'tall', 'taller', 'tallest'].indexOf(w) >= 0);
  const wantsSmall = words.some((w) => ['small', 'smaller', 'smallest', 'little', 'tiny', 'short'].indexOf(w) >= 0);
  const pronoun = words.length > 0 && words.every((w) => PRONOUNS.indexOf(w) >= 0 || ['the', 'a', 'an', 'you', 'are', 'holding', 'same'].indexOf(w) >= 0);

  if (pronoun || (!shape && !color && !wantsBig && !wantsSmall)) {
    const held = objects.find((o) => o.held);
    if (held) return held;
    if (ctx.lastId) {
      const last = objects.find((o) => o.id === ctx.lastId);
      if (last) return last;
    }
    if (!shape && !color) {
      throw new Error(`I don't know which object "${text}" means. Objects: ${objects.map(label).join(', ')}.`);
    }
  }

  let cands = objects.slice();
  if (shape) cands = cands.filter((o) => o.shape === shape);
  if (!cands.length) {
    throw new Error(`There is no ${shape} on the table. Objects: ${objects.map(label).join(', ')}.`);
  }
  if (color) {
    const exact = cands.filter((o) => o.colorName === color);
    const near = cands.filter((o) => colorsNear(color, o.colorName));
    if (exact.length) cands = exact;
    else if (near.length && (shape || near.length === 1 && cands.length === 1)) cands = near;
    else if (cands.length > 1 || !shape) {
      throw new Error(`No ${color} ${shape || 'object'} found. Objects: ${objects.map(label).join(', ')}.`);
    }
  }
  if (cands.length > 1 && (wantsBig || wantsSmall)) {
    const vol = (o) => o.size[0] * o.size[1] * o.size[2];
    cands.sort((a, b) => vol(b) - vol(a));
    cands = [wantsBig ? cands[0] : cands[cands.length - 1]];
  }
  if (cands.length > 1 && ctx.excludeId) {
    const rest = cands.filter((o) => o.id !== ctx.excludeId);
    if (rest.length) cands = rest;
  }
  if (cands.length > 1) {
    throw new Error(`"${text}" could mean ${cands.map(label).join(' or ')}. Please say which one (by colour, size or id).`);
  }
  return cands[0];
}

/**
 * Resolve a list of objects: "cube-1, cube-2", "the cubes", "all", "the orange and teal cubes".
 */
export function resolveMany(text, objects, ctx = {}) {
  const t = lower(text).trim();
  const free = objects.filter((o) => !o.held || ctx.includeHeld);
  if (!t || /^(all|everything|objects|all objects|every object|all the objects|them all|them)$/.test(t)) return free;
  const out = [];
  const parts = t.split(/\s*(?:,|;|&|\band\b|\bthen\b)\s*/).map((p) => p.trim()).filter(Boolean);
  // "the orange and teal cubes": a trailing plural shape applies to colour-only items
  const lastWords = tokens(parts[parts.length - 1]);
  const pluralShape = lastWords.length && /s$/.test(lastWords[lastWords.length - 1]) ? SHAPES[lastWords[lastWords.length - 1]] : null;
  for (let p of parts) {
    const w = tokens(p);
    const shapeWord = w.find((x) => SHAPES[x]);
    if (!shapeWord && pluralShape && w.some((x) => colorWord(x))) p = p + ' ' + pluralShape;
    const plural = shapeWord && /s$/.test(shapeWord) && SHAPES[shapeWord] && shapeWord !== 'dice';
    if (plural || /\b(all|every)\b/.test(p)) {
      const shape = shapeWord ? SHAPES[shapeWord] : null;
      const color = w.map(colorWord).find(Boolean) || null;
      const group = free.filter((o) => (!shape || o.shape === shape) && (!color || o.colorName === color || colorsNear(color, o.colorName)));
      if (!group.length) throw new Error(`No ${p} on the table. Objects: ${objects.map(label).join(', ')}.`);
      group.forEach((o) => { if (!out.find((x) => x.id === o.id)) out.push(o); });
    } else {
      const o = resolveObject(p, free, ctx);
      if (out.find((x) => x.id === o.id)) throw new Error(`The ${label(o)} is listed twice.`);
      out.push(o);
    }
  }
  return out;
}

/* -------------------------------------------------------- destinations */

const DIR_WORDS = {
  left: 'left', right: 'right',
  front: 'front', forward: 'front', near: 'front', closer: 'front', toward: 'front', towards: 'front',
  back: 'back', behind: 'back', rear: 'back', far: 'back', away: 'back', backward: 'back', backwards: 'back',
  up: 'up', above: 'up', higher: 'up', raise: 'up', lift: 'up',
  down: 'down', below: 'down', lower: 'down',
  center: 'center', centre: 'center', middle: 'center',
};

export function directionWord(w) { return DIR_WORDS[lower(w)] || null; }

/**
 * Turn a destination phrase into a target:
 *   { kind: 'on', target }                          on top of an object
 *   { kind: 'point', x, y, label }                  a spot on the table
 *   { kind: 'original' }                            where the object was picked from
 * Accepts: "orange cube", "on top of cube-2", "left", "front right", "center",
 * "left of the orange cube", "next to cylinder-1", "x=-40 y=10" / "-0.4, 0.1",
 * "back where it was".
 */
export function resolveDestination(text, objects, cfg, ctx = {}) {
  const raw = lower(text).trim();
  if (!raw) throw new Error('Say where to put it, e.g. "on the orange cube", "left", "center" or "x=-40 y=10 (cm)".');

  if (/(where it was|where it came from|original (place|position|spot)|same place|its place|put it back|back where)/.test(raw)) {
    return { kind: 'original', label: 'where it was' };
  }

  // coordinates: "x=-40 y=10", "-0.4, 0.1", "(-40cm, 10cm)"
  const nums = raw.match(/-?\d+(\.\d+)?/g);
  if (nums && nums.length >= 2 && !/[a-z]{3,}-\d/.test(raw)) {
    let x = parseFloat(nums[0]), y = parseFloat(nums[1]);
    const inCm = /cm/.test(raw) || Math.abs(x) > 2 || Math.abs(y) > 2;
    if (inCm) { x /= 100; y /= 100; }
    return { kind: 'point', x, y, label: `x ${cm(x)} cm, y ${cm(y)} cm` };
  }

  // relative to an object: "left of X", "next to X", "in front of X", "behind X"
  const rel = /(left of|right of|in front of|front of|behind|next to|beside|near|by)\s+(.+)$/.exec(raw);
  if (rel) {
    const ref = resolveObject(rel[2], objects.filter((o) => !o.held), ctx);
    const gap = 0.035 + ref.radius + (ctx.movingRadius || 0.03);
    const d = { 'left of': [-1, 0], 'right of': [1, 0], 'in front of': [0, -1], 'front of': [0, -1], behind: [0, 1] }[rel[1]] || [1, 0];
    const v = mapDir(d, cfg);
    return { kind: 'point', x: ref.x + v[0] * gap, y: ref.y + v[1] * gap, label: `${rel[1]} the ${label(ref)}`, near: rel[1] === 'next to' || rel[1] === 'beside' || rel[1] === 'near' || rel[1] === 'by' };
  }

  // named spots: "left", "front right", "center", configured names
  const spots = cfg.locations || {};
  const clean = raw.replace(/\b(the|to|on|onto|in|into|inside|at|of|side|area|spot|place|part|table|mat|corner|edge|it|put|move|over|there|towards?|half)\b/g, ' ').replace(/\s+/g, ' ').trim();
  const dirs = clean.split(' ').map(directionWord).filter((d) => d && d !== 'up' && d !== 'down');
  if (spots[clean]) return { kind: 'point', x: spots[clean][0], y: spots[clean][1], label: clean };
  if (dirs.length && clean.split(' ').every((w) => directionWord(w) || !w)) {
    const key = dirs.filter((d) => d !== 'center').sort((a, b) => (a === 'front' || a === 'back' ? -1 : 1) - (b === 'front' || b === 'back' ? -1 : 1)).join(' ') || 'center';
    const p = spots[key] || spots[dirs.join(' ')] || spots[dirs.reverse().join(' ')];
    if (p) return { kind: 'point', x: p[0], y: p[1], label: key };
  }

  // otherwise: an object to put it on ("on the orange cube", "cube-2")
  const objText = raw.replace(/\b(on top of|on to|onto|on|top of|over|above|the|in|into|at|to)\b/g, ' ').trim();
  const words = tokens(objText);
  if (!words.some((w) => SHAPES[w] || colorWord(w) || /\d/.test(w)) && !objects.some((o) => lower(o.id) === objText)) {
    throw new Error(`I don't understand the destination "${text}". Use an object ("orange cube"), a place (${Object.keys(spots).join(', ')}), "left of <object>", "where it was" or "x=-40 y=10".`);
  }
  const target = resolveObject(objText, objects.filter((o) => !o.held), Object.assign({}, ctx, { lastId: null }));
  return { kind: 'on', target, label: `on the ${label(target)}` };
}

/** Viewer-relative direction (left/right/front/back) to a robot-frame XY vector. */
export function mapDir(d, cfg) {
  const L = (cfg.directions && cfg.directions.left) || [-1, 0];
  const F = (cfg.directions && cfg.directions.front) || [0, -1];
  // d = [right, back] in viewer terms
  return [-L[0] * d[0] - F[0] * d[1], -L[1] * d[0] - F[1] * d[1]];
}

/* ----------------------------------------------------------- free space */

export function inWorkspace(x, y, cfg) {
  const ws = cfg.workspace;
  const r = Math.sqrt(x * x + y * y);
  return x >= ws.x[0] && x <= ws.x[1] && y >= ws.y[0] && y <= ws.y[1] && r >= ws.min_radius && r <= ws.max_radius;
}

/** Is a footprint of radius r at (x, y) clear of other objects on the table? */
export function isFree(x, y, r, objects, excludeIds, gap = 0.015) {
  // leave room for the open fingers / gripper body around both objects
  const clear = Math.max(r, FINGER_CLEARANCE);
  return objects.every((o) => o.held || (excludeIds || []).indexOf(o.id) >= 0 ||
    dist2([o.x, o.y], [x, y]) > Math.max(o.radius, FINGER_CLEARANCE * 0.6) + clear + gap);
}

/** Half-span of the gripper (fingers opened just enough + body) seen from above. */
export const FINGER_CLEARANCE = 0.045;

/** Nearest free table spot to (x, y) inside the workspace (spiral search). */
export function findFreeSpot(x, y, r, objects, excludeIds, cfg, opts = {}) {
  const exact = opts.exact;
  if (inWorkspace(x, y, cfg) && isFree(x, y, r, objects, excludeIds)) return { x, y, moved: 0 };
  if (exact) return null;
  for (let ring = 1; ring <= 20; ring++) {
    const rad = ring * 0.02;
    const n = Math.max(8, ring * 8);
    let best = null;
    for (let k = 0; k < n; k++) {
      const a = (k / n) * Math.PI * 2;
      const px = x + rad * Math.cos(a), py = y + rad * Math.sin(a);
      if (inWorkspace(px, py, cfg) && isFree(px, py, r, objects, excludeIds)) {
        const d = dist2([px, py], [x, y]);
        if (!best || d < best.moved) best = { x: round(px, 4), y: round(py, 4), moved: d };
      }
    }
    if (best) return best;
  }
  return null;
}

/**
 * A new spot for `ob` a short hop from where it is now, for the repeatable
 * gesture pick-and-place demo. The spot:
 *   - is hop_m[0]..hop_m[1] away from the object (so the move is visible),
 *   - stays inside the demo zone (so repeated calls never wander off the mat),
 *   - is inside the workspace and clear of other objects,
 *   - avoids the places it was recently put (so it does not ping-pong).
 * If the object is outside the zone (moved by hand), the spot is inside the
 * zone, nearest to the object. Returns candidates best-first (caller checks
 * reach); `rand` lets tests make it repeatable.
 */
export function nearbySpots(ob, objects, cfg, opts = {}) {
  const demo = cfg.demo || {};
  const center = demo.center || (cfg.locations && cfg.locations.center) || [ob.x, ob.y];
  const R = demo.radius || 0.15;
  const hop = demo.hop_m || [0.08, 0.14];
  const recent = opts.recent || [];
  const rand = opts.rand || Math.random;
  const others = objects.filter((o) => o.id !== ob.id);
  const ok = (x, y) => inWorkspace(x, y, cfg) && isFree(x, y, ob.radius, others, []) &&
    dist2([x, y], center) <= R + 1e-9;
  const out = [];
  const fromCenter = dist2([ob.x, ob.y], center);

  if (fromCenter > R) {
    // outside the zone: bring it back in, landing on the side facing the object
    for (let f = 0.6; f >= 0; f -= 0.2) {
      for (let k = 0; k < 16; k++) {
        const a = Math.atan2(ob.y - center[1], ob.x - center[0]) + (k % 2 ? 1 : -1) * Math.ceil(k / 2) * (Math.PI / 8);
        const x = center[0] + f * R * Math.cos(a), y = center[1] + f * R * Math.sin(a);
        if (ok(x, y)) out.push({ x: round(x, 4), y: round(y, 4), score: dist2([x, y], [ob.x, ob.y]) });
      }
    }
    out.sort((a, b) => a.score - b.score);
    return out;
  }

  const steps = 4, n = 24, phase = rand() * Math.PI * 2;
  for (let i = 0; i < steps; i++) {
    const d = hop[0] + (hop[1] - hop[0]) * (i / (steps - 1));
    for (let k = 0; k < n; k++) {
      const a = phase + (k / n) * Math.PI * 2;
      const x = ob.x + d * Math.cos(a), y = ob.y + d * Math.sin(a);
      if (!ok(x, y)) continue;
      // keep away from where it has just been; mild random preference otherwise
      const near = recent.reduce((m, r) => Math.min(m, dist2([x, y], r)), 1);
      if (near < 0.05) continue;
      out.push({ x: round(x, 4), y: round(y, 4), score: rand() - Math.min(near, 0.15) });
    }
  }
  out.sort((a, b) => a.score - b.score);
  return out;
}

export { round, cm };
