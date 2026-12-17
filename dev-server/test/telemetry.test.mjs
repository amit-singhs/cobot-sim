// Joint telemetry, the read-only MCP door and the simulated-wear control.
import test from 'node:test';
import assert from 'node:assert/strict';
import os from 'node:os';
import path from 'node:path';
import fs from 'node:fs';
import { startServer } from '../server.js';
import {
  createInitialState, executeCommand, advance, queueRemaining, setWear, wearAt, describeWear,
} from '../../core/src/index.js';

/* ------------------------------------------------------- core (pure) */

const T0 = 5000;
const tele = (state, t, joint) => executeCommand(state, 'get_joint_telemetry', joint === undefined ? {} : { joint }, t);

test('telemetry reports all six joints with RTDE-style fields', () => {
  const s = createInitialState({ time: T0 });
  const r = tele(s, T0 + 0.5);
  assert.equal(r.joints.length, 6);
  for (const j of r.joints) {
    for (const k of ['actual_current_a', 'target_current_a', 'torque_nm', 'temperature_c', 'position_deg', 'velocity_deg_s']) {
      assert.equal(typeof j[k], 'number', k);
    }
  }
  assert.equal(r.robot_mode, 'IDLE');
  assert.ok(!('wear' in r.joints[1]), 'telemetry never reveals the wear setting');
});

test('shoulder current rises when the arm reaches out (gravity load)', () => {
  const s = createInitialState({ time: T0 });
  const home = Math.abs(tele(s, T0 + 0.5, 'shoulder').joints[0].target_current_a);
  executeCommand(s, 'move_joint', { joint: 'shoulder', angle: -20 }, T0 + 1);
  const end = T0 + 1 + queueRemaining(s, T0 + 1) + 0.5;
  advance(s, end);
  const out = Math.abs(tele(s, end, 'shoulder').joints[0].target_current_a);
  assert.ok(out > home * 1.3, `stretched ${out} A should exceed home ${home} A`);
});

test('a moving joint reports speed and RUNNING', () => {
  const s = createInitialState({ time: T0 });
  executeCommand(s, 'move_joint', { joint: 'base', angle: 60 }, T0);
  const r = tele(s, T0 + 0.6, 'base');
  assert.equal(r.robot_mode, 'RUNNING');
  assert.ok(Math.abs(r.joints[0].velocity_deg_s) > 5);
});

test('healthy joints: actual stays close to target', () => {
  const s = createInitialState({ time: T0 });
  for (let k = 0; k < 40; k++) {
    for (const j of tele(s, T0 + k * 2).joints) {
      assert.ok(Math.abs(j.actual_current_a - j.target_current_a) < 0.05, `${j.name} gap too large`);
    }
  }
});

test('wear ramps up the gap on the chosen joint only', () => {
  const s = createInitialState({ time: T0 });
  setWear(s, { joint: 'shoulder', ramp_to: 80, over_s: 100 }, T0);
  assert.equal(wearAt(s, 1, T0 + 50).toFixed(2), '0.40');
  const gap = (t, j) => { const x = tele(s, t, j).joints[0]; return Math.abs(x.actual_current_a) - Math.abs(x.target_current_a); };
  assert.ok(gap(T0 + 100, 'shoulder') > 0.3, 'worn shoulder draws clearly more');
  assert.ok(Math.abs(gap(T0 + 100, 'elbow')) < 0.05, 'other joints unaffected');
  assert.ok(tele(s, T0 + 100, 'shoulder').joints[0].temperature_c > tele(s, T0, 'shoulder').joints[0].temperature_c + 10);
  assert.equal(describeWear(s, T0 + 40).joints[1].ramp_s_left, 60);
  setWear(s, { reset: true }, T0 + 120);
  assert.equal(wearAt(s, 1, T0 + 121), 0);
});

test('wear input is checked', () => {
  const s = createInitialState({ time: T0 });
  assert.throws(() => setWear(s, { joint: 'knee', level: 10 }, T0), /joint must be/);
  assert.throws(() => setWear(s, { joint: 'elbow', level: 'lots' }, T0), /number/);
  setWear(s, { joint: 'elbow', level: 250 }, T0);
  assert.equal(wearAt(s, 2, T0), 1, 'clamped to 100 %');
});

/* -------------------------------------------- over HTTP (mim routes) */

const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'cobot-sim-tele-'));
const srv = await startServer({ port: 0, urscriptPort: false, dashboardPort: false, quiet: true, dataDir, fresh: true, maintenance: true });
const base = `http://127.0.0.1:${srv.port}/api/cobot-sim/v1`;
let id = 1;
const rpc = async (route, method, params) => {
  const r = await fetch(base + route, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ jsonrpc: '2.0', id: id++, method, params }) });
  return r.json();
};
test.after(() => srv.close());

test('full MCP door includes get_joint_telemetry next to the motion tools', async () => {
  const names = (await rpc('/mcp', 'tools/list')).result.tools.map((t) => t.name);
  assert.ok(names.includes('get_joint_telemetry'));
  assert.ok(names.includes('movej'));
});

test('read-only door lists no motion tools and refuses them by name', async () => {
  const init = await rpc('/observe/mcp', 'initialize', { protocolVersion: '2025-06-18', capabilities: {}, clientInfo: { name: 'phone', version: '1' } });
  assert.equal(init.result.serverInfo.name, 'cobot-sim-observe');
  const names = (await rpc('/observe/mcp', 'tools/list')).result.tools.map((t) => t.name);
  assert.ok(names.includes('get_joint_telemetry') && names.includes('get_robot_status'));
  for (const n of ['movej', 'movel', 'move_joint', 'gripper_close', 'stop', 'run_urscript', 'reset_simulation', 'power', 'set_appearance', 'spawn_object']) {
    assert.ok(!names.includes(n), `${n} must not be on the read-only door`);
  }
  const before = (await fetch(base + '/state').then((r) => r.json())).state.base.q;
  const tried = await rpc('/observe/mcp', 'tools/call', { name: 'move_joint', arguments: { joint: 'base', angle: 90 } });
  assert.ok(tried.error || (tried.result && tried.result.isError), 'motion call must fail');
  const after = (await fetch(base + '/state').then((r) => r.json())).state;
  assert.deepEqual(after.base.q, before);
  assert.equal(after.segments.length, 0, 'nothing was queued');
});

test('telemetry over the read-only door, and wear set through /sim/wear', async () => {
  const read = async () => {
    const m = await rpc('/observe/mcp', 'tools/call', { name: 'get_joint_telemetry', arguments: { joint: 'shoulder' } });
    return JSON.parse(m.result.content[0].text).joints[0];
  };
  const j0 = await read();
  const set = await fetch(base + '/sim/wear', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ joint: 'shoulder', level: 100 }) });
  assert.equal(set.status, 200);
  assert.equal((await set.json()).joints[1].wear_pct, 100);
  const j1 = await read();
  assert.ok(Math.abs(j1.actual_current_a) - Math.abs(j0.actual_current_a) > 0.35);
  const bad = await fetch(base + '/sim/wear', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{"joint":"knee","level":5}' });
  assert.equal(bad.status, 400);
  const got = await fetch(base + '/sim/wear').then((r) => r.json());
  assert.equal(got.joints[1].wear_pct, 100);
  await fetch(base + '/sim/wear', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{"reset":true}' });
  assert.equal((await fetch(base + '/sim/wear').then((r) => r.json())).joints[1].wear_pct, 0);
});

test('viewer config says when the maintenance panel is on', async () => {
  const cfg = await fetch(`http://127.0.0.1:${srv.port}/viewer-config.json`).then((r) => r.json());
  assert.equal(cfg.maintenance, true);
});
