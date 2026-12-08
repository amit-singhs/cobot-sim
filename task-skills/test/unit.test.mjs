import test from 'node:test';
import assert from 'node:assert/strict';
import { normObject, resolveObject, resolveMany, resolveDestination, findFreeSpot, nearbySpots, inWorkspace } from '../src/world.js';
import { colorName } from '../src/colors.js';
import { planGrasp, placeTcpZ } from '../src/planner.js';
import { parseRequest } from '../src/intents.js';
import { loadConfig } from '../src/config.js';
import { toolDownRotvec, yawFromRotvec } from '../src/util.js';

const cfg = loadConfig({});
const objs = [
  { id: 'cube-1', shape: 'cube', size_m: [0.05, 0.05, 0.05], color: '#0e9aa7', position: [-0.45, 0.18, 0.025] },
  { id: 'cube-2', shape: 'cube', size_m: [0.04, 0.04, 0.04], color: '#ff6a13', position: [-0.30, 0.30, 0.02], yaw_deg: 30 },
  { id: 'cylinder-1', shape: 'cylinder', size_m: [0.045, 0.045, 0.07], color: '#e9e9e4', position: [-0.55, -0.05, 0.035] },
].map(normObject);

test('colour names', () => {
  assert.equal(colorName('#0e9aa7'), 'teal');
  assert.equal(colorName('#ff6a13'), 'orange');
  assert.equal(colorName('#e9e9e4'), 'white');
  assert.equal(colorName('#8e9399'), 'gray');
});

test('object names people use', () => {
  assert.equal(resolveObject('gray cylinder', objs).id, 'cylinder-1'); // light gray ~ white
  assert.equal(resolveObject('the orange cube', objs).id, 'cube-2');
  assert.equal(resolveObject('cube 1', objs).id, 'cube-1');
  assert.equal(resolveObject('the big cube', objs).id, 'cube-1');
  assert.equal(resolveObject('small block', objs).id, 'cube-2');
  assert.equal(resolveObject('it', objs, { lastId: 'cube-2' }).id, 'cube-2');
  assert.throws(() => resolveObject('the cube', objs), /could mean/);
  assert.throws(() => resolveObject('red ball', objs), /No red|no/i);
});

test('lists of objects', () => {
  assert.deepEqual(resolveMany('the cubes', objs).map((o) => o.id), ['cube-1', 'cube-2']);
  assert.deepEqual(resolveMany('all', objs).length, 3);
  assert.deepEqual(resolveMany('the orange and teal cubes', objs).map((o) => o.id), ['cube-2', 'cube-1']);
  assert.deepEqual(resolveMany('cube-2, the cylinder', objs).map((o) => o.id), ['cube-2', 'cylinder-1']);
});

test('destinations', () => {
  const d = (t) => resolveDestination(t, objs, cfg, { lastId: 'cube-1' });
  assert.equal(d('in the front right corner').label, 'front right');
  assert.equal(d('to the back').label, 'back');
  assert.equal(d('on the orange cube').target.id, 'cube-2');
  assert.equal(d('orange cube').target.id, 'cube-2');
  assert.equal(d('where it was').kind, 'original');
  const p = d('x=-40 y=10');
  assert.ok(Math.abs(p.x + 0.40) < 1e-9 && Math.abs(p.y - 0.10) < 1e-9);
  assert.match(d('left of the teal cube').label, /left of/);
  assert.ok(d('left of the teal cube').x < -0.45);
  assert.throws(() => d('into the bin'), /don't understand/);
});

test('grasp planning', () => {
  const g = planGrasp(objs[1], 0, cfg);
  assert.ok([30, -60, 120, -150].some((y) => Math.abs(y - g.yaw) < 1e-6), 'aligned with the cube faces');
  assert.ok(g.z >= objs[1].bottom + cfg.gripper.tcp_to_fingertip_m, 'fingertips above the table');
  assert.ok(Math.abs(g.width - 0.04) < 1e-6);
  assert.equal(placeTcpZ(0.04, g.gripOffset, cfg) > 0.04 + cfg.gripper.tcp_to_fingertip_m, true);
  const wide = normObject({ id: 'w', shape: 'cube', size_m: [0.1, 0.1, 0.05], position: [-0.4, 0, 0.025] });
  assert.throws(() => planGrasp(wide, 0, cfg), /too wide/);
});

test('free spots keep room for the gripper', () => {
  const s = findFreeSpot(-0.45, 0.18, 0.025, objs, [], cfg);
  assert.ok(s && s.moved > 0.05, 'cube-1 already occupies that spot');
});

test('tool-down rotation vector round trip', () => {
  for (const y of [-170, -90, 0, 30, 90, 179]) assert.ok(Math.abs(yawFromRotvec(toolDownRotvec(y)) - y) < 1e-6);
});

test('plain-English requests', () => {
  const p = (t) => parseRequest(t);
  assert.deepEqual(p('Please pick the gray cylinder and place it on the orange cube.'), { skill: 'move_object', args: { object: 'the gray cylinder', destination: 'on the orange cube' } });
  assert.equal(p('stack cube-1 on cube-2').skill, 'stack');
  assert.equal(p('swap the teal cube and the cylinder').skill, 'swap');
  assert.deepEqual(p('move the cylinder 10 cm to the left').args, { object: 'cylinder', direction: 'left', distance_cm: 10 });
  assert.equal(p('rotate the teal cube by 45 degrees').args.degrees, 45);
  assert.equal(p('line up all objects in a row').skill, 'arrange');
  assert.equal(p('move the arm up 5 cm').args.distance_cm, 5);
  assert.equal(p('wave hello').skill, 'gesture');
  assert.equal(p('go home').skill, 'move_arm');
  assert.equal(p('stop!').skill, 'stop');
  assert.equal(p('what do you see?').skill, 'look');
  assert.equal(p('put it back where it was').args.destination, 'back where it was');
  assert.throws(() => p('make me a coffee'), /could not map/);
});

test('gesture pick-place: nearby spots stay in the demo zone and move visibly', () => {
  let seed = 7;
  const rand = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  const z = cfg.demo;
  let cube = normObject({ id: 'cube-1', shape: 'cube', size_m: [0.05, 0.05, 0.05], color: '#22a45a', position: [-0.45, 0.18, 0.025] });
  const recent = [];
  for (let i = 0; i < 40; i++) {
    const c = nearbySpots(cube, [cube], cfg, { rand, recent: recent.concat([[cube.x, cube.y]]) });
    assert.ok(c.length > 0, 'always finds a spot');
    const s = c[0];
    const hop = Math.hypot(s.x - cube.x, s.y - cube.y);
    assert.ok(hop >= z.hop_m[0] - 1e-3 && hop <= z.hop_m[1] + 1e-3, 'hop ' + hop);
    assert.ok(Math.hypot(s.x - z.center[0], s.y - z.center[1]) <= z.radius + 1e-3, 'inside the zone');
    assert.ok(inWorkspace(s.x, s.y, cfg));
    assert.ok(recent.every((r) => Math.hypot(s.x - r[0], s.y - r[1]) >= 0.05), 'not back where it just was');
    recent.unshift([cube.x, cube.y]); recent.length = Math.min(recent.length, 3);
    cube = normObject({ id: 'cube-1', shape: 'cube', size_m: [0.05, 0.05, 0.05], position: [s.x, s.y, 0.025] });
  }
});

test('gesture pick-place: a cube moved far away is brought back into the zone', () => {
  const far = normObject({ id: 'cube-1', shape: 'cube', size_m: [0.05, 0.05, 0.05], position: [-0.70, 0.40, 0.025] });
  const s = nearbySpots(far, [far], cfg)[0];
  assert.ok(Math.hypot(s.x - cfg.demo.center[0], s.y - cfg.demo.center[1]) <= cfg.demo.radius);
});

test('gesture pick-place: avoids other objects', () => {
  const cube = normObject({ id: 'cube-1', shape: 'cube', size_m: [0.05, 0.05, 0.05], position: [-0.45, 0.10, 0.025] });
  const other = normObject({ id: 'x', shape: 'cube', size_m: [0.05, 0.05, 0.05], position: [-0.45, 0.0, 0.025] });
  for (const s of nearbySpots(cube, [cube, other], cfg)) assert.ok(Math.hypot(s.x - other.x, s.y - other.y) > 0.09);
  assert.equal(parseRequest('pinch').skill, 'gesture_pick_place');
  assert.equal(parseRequest('pick and place').skill, 'gesture_pick_place');
});
