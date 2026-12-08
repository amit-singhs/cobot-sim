/**
 * Integration tests against a running cobot-sim (skipped if none is reachable).
 *   (in cobot-sim)   npm start
 *   (here)           npm test
 * Set COBOT_SIM_URL to test another simulator instance.
 */
import test from 'node:test';
import assert from 'node:assert/strict';
import os from 'node:os';
import fs from 'node:fs';
import path from 'node:path';
import { startServer } from '../dev/server.js';
import { McpClient } from '../src/mcp-client.js';

const SIM = process.env.COBOT_SIM_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp';
const sim = new McpClient(SIM);
let reachable = true;
try { await sim.call('get_robot_status', {}); } catch (e) { reachable = false; }

const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'task-skills-'));
const servers = [];
async function skills(adapter, workcell) {
  const s = await startServer({ port: 0, robot: SIM, adapter, workcell, toolset: 'full', quiet: true, dataDir, instance: adapter, fresh: true });
  servers.push(s);
  return new McpClient(`http://127.0.0.1:${s.port}/api/task-skills/v1/mcp`);
}
async function scene() {
  const sc = await sim.call('get_scene', {});
  return Object.fromEntries(sc.objects.map((o) => [o.id, o]));
}
test.after(() => Promise.all(servers.map((s) => s.close())));

/** The demo scene has one green cube; the multi-object tests add two more. */
async function addExtras() {
  await sim.call('spawn_object', { id: 'cube-2', shape: 'cube', size: 0.04, color: '#ff6a13', x: -0.30, y: 0.30, yaw_deg: 30 });
  await sim.call('spawn_object', { id: 'cylinder-1', shape: 'cylinder', size: 0.045, height: 0.07, color: '#8e9399', x: -0.55, y: -0.05 });
}
const skip = !reachable && 'cobot-sim not running';

test('gesture_pick_place: repeated calls move the green cube to fresh nearby spots', { skip }, async () => {
  await sim.call('reset_simulation', {});
  const ts = await skills('cobot-sim');
  let prev = (await scene())['cube-1'].position;
  const cfgDemo = { center: [-0.46, 0.10], radius: 0.15 };
  for (let i = 0; i < 4; i++) {
    const r = await ts.call('gesture_pick_place', {});
    assert.match(String(r), /new spot/);
    const now = (await scene())['cube-1'].position;
    const hop = Math.hypot(now[0] - prev[0], now[1] - prev[1]);
    assert.ok(hop > 0.07 && hop < 0.16, 'visible hop ' + hop);
    assert.ok(Math.hypot(now[0] - cfgDemo.center[0], now[1] - cfgDemo.center[1]) < cfgDemo.radius + 0.01, 'stays in the zone');
    assert.ok(Math.abs(now[2] - 0.025) < 0.002, 'resting on the table');
    prev = now;
  }
  assert.equal((await sim.call('get_robot_status', {})).safety_status, 'NORMAL');
});

test('gesture_pick_place: a second trigger while moving is refused, not queued', { skip }, async () => {
  await sim.call('reset_simulation', {});
  const ts = await skills('cobot-sim');
  const first = ts.call('gesture_pick_place', {});
  await new Promise((r) => setTimeout(r, 800));
  await assert.rejects(ts.call('gesture_pick_place', {}), /Busy/);
  assert.match(String(await first), /new spot/);
});

test('gesture_pick_place: finds the cube after it was moved by someone else', { skip }, async () => {
  await sim.call('reset_simulation', {});
  await sim.call('remove_object', { id: 'cube-1' });
  await sim.call('spawn_object', { id: 'cube-1', size: 0.05, color: '#22a45a', x: -0.62, y: -0.12, yaw_deg: 20 });
  const ts = await skills('cobot-sim');
  await ts.call('gesture_pick_place', {});
  const now = (await scene())['cube-1'].position;
  assert.ok(Math.hypot(now[0] + 0.62, now[1] + 0.12) > 0.07, 'it moved');
});

test('pick the gray cylinder and place it on the orange cube (sim adapter)', { skip }, async () => {
  await sim.call('reset_simulation', {});
  await addExtras();
  const ts = await skills('cobot-sim');
  const r = await ts.call('do_task', { request: 'Please pick the gray cylinder and place it on the orange cube.' });
  assert.match(String(r), /now on the orange cube/);
  const s = await scene();
  assert.ok(Math.abs(s['cylinder-1'].position[0] - s['cube-2'].position[0]) < 0.01);
  assert.ok(Math.abs(s['cylinder-1'].position[2] - (s['cube-2'].top_z + 0.035)) < 0.006);
  assert.equal((await sim.call('get_robot_status', {})).safety_status, 'NORMAL');
});

test('swap, stack and arrange keep the robot safe', { skip }, async () => {
  await sim.call('reset_simulation', {});
  await addExtras();
  const ts = await skills('cobot-sim');
  await ts.call('swap', { object_a: 'green cube', object_b: 'orange cube' });
  await ts.call('stack', { objects: 'green cube, orange cube, cylinder' });
  const s = await scene();
  assert.ok(s['cylinder-1'].position[2] > 0.1, 'three-high tower');
  await ts.call('arrange', { objects: 'all', pattern: 'row' });
  const t = await scene();
  assert.ok(Object.values(t).every((o) => o.position[2] < 0.04), 'everything back on the table');
  assert.equal((await sim.call('get_robot_status', {})).safety_status, 'NORMAL');
});

test('busy lock and stop', { skip }, async () => {
  await sim.call('reset_simulation', {});
  await addExtras();
  const ts = await skills('cobot-sim');
  const long = ts.call('swap', { object_a: 'green cube', object_b: 'orange cube' }).catch((e) => e);
  await new Promise((r) => setTimeout(r, 1500));
  await assert.rejects(ts.call('gesture', { name: 'wave' }), /Busy/);
  const st = await ts.call('status', {});
  assert.match(String(st), /Busy: swap/);
  await ts.call('stop', {});
  const res = await long;
  assert.match(String(res.message || res), /Stopped on request/);
  await ts.call('move_arm', { to: 'home' });
});

test('UR command-set adapter: gesture pick-place with standard commands + memory', { skip }, async () => {
  await sim.call('reset_simulation', {});
  const ts = await skills('ur', 'ur-table');
  await ts.call('reset_memory', {});
  for (let i = 0; i < 2; i++) await ts.call('gesture_pick_place', {});
  const look = String(await ts.call('look', {}));
  const real = (await scene())['cube-1'].position;
  const m = /x (-?\d+(?:\.\d+)?) cm, y (-?\d+(?:\.\d+)?) cm/.exec(look);
  assert.ok(m, look);
  assert.ok(Math.abs(parseFloat(m[1]) / 100 - real[0]) < 0.01 && Math.abs(parseFloat(m[2]) / 100 - real[1]) < 0.01, 'memory matches the real cube');
});
