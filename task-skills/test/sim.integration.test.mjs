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

test('pick the gray cylinder and place it on the orange cube (sim adapter)', { skip: !reachable && 'cobot-sim not running' }, async () => {
  await sim.call('reset_simulation', {});
  const ts = await skills('cobot-sim');
  const r = await ts.call('do_task', { request: 'Please pick the gray cylinder and place it on the orange cube.' });
  assert.match(String(r), /now on the orange cube/);
  const s = await scene();
  assert.ok(Math.abs(s['cylinder-1'].position[0] - s['cube-2'].position[0]) < 0.01);
  assert.ok(Math.abs(s['cylinder-1'].position[2] - (s['cube-2'].top_z + 0.035)) < 0.006);
  assert.equal((await sim.call('get_robot_status', {})).safety_status, 'NORMAL');
});

test('swap, stack and arrange keep the robot safe', { skip: !reachable && 'cobot-sim not running' }, async () => {
  await sim.call('reset_simulation', {});
  const ts = await skills('cobot-sim');
  await ts.call('swap', { object_a: 'teal cube', object_b: 'orange cube' });
  await ts.call('stack', { objects: 'teal cube, orange cube, cylinder' });
  const s = await scene();
  assert.ok(s['cylinder-1'].position[2] > 0.1, 'three-high tower');
  await ts.call('arrange', { objects: 'all', pattern: 'row' });
  const t = await scene();
  assert.ok(Object.values(t).every((o) => o.position[2] < 0.04), 'everything back on the table');
  assert.equal((await sim.call('get_robot_status', {})).safety_status, 'NORMAL');
});

test('busy lock and stop', { skip: !reachable && 'cobot-sim not running' }, async () => {
  await sim.call('reset_simulation', {});
  const ts = await skills('cobot-sim');
  const long = ts.call('swap', { object_a: 'teal cube', object_b: 'orange cube' }).catch((e) => e);
  await new Promise((r) => setTimeout(r, 1500));
  await assert.rejects(ts.call('gesture', { name: 'wave' }), /Busy/);
  const st = await ts.call('status', {});
  assert.match(String(st), /Busy: swap/);
  await ts.call('stop', {});
  const res = await long;
  assert.match(String(res.message || res), /Stopped on request/);
  await ts.call('move_arm', { to: 'home' });
});

test('UR command-set adapter drives the arm with standard commands + memory', { skip: !reachable && 'cobot-sim not running' }, async () => {
  await sim.call('reset_simulation', {});
  const ts = await skills('ur', 'ur-table');
  await ts.call('reset_memory', {});
  const r = await ts.call('move_object', { object: 'gray cylinder', destination: 'orange cube' });
  assert.match(String(r), /now on the orange cube/);
  const s = await scene();
  assert.ok(Math.abs(s['cylinder-1'].position[2] - (s['cube-2'].top_z + 0.035)) < 0.006);
});
