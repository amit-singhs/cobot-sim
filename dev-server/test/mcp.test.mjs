import test from 'node:test';
import assert from 'node:assert/strict';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import fs from 'node:fs';
import { startServer } from '../server.js';

const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'cobot-sim-test-'));
const srv = await startServer({ port: 0, urscriptPort: 0, dashboardPort: 0, quiet: true, dataDir, fresh: true, name: 'TestBot', color: 'violet' });
const base = `http://127.0.0.1:${srv.port}/api/cobot-sim/v1`;
let id = 1;
const rpc = async (method, params) => {
  const r = await fetch(base + '/mcp', { method: 'POST', headers: { 'Content-Type': 'application/json', Accept: 'application/json, text/event-stream' }, body: JSON.stringify({ jsonrpc: '2.0', id: id++, method, params }) });
  return r.json();
};
const call = async (name, args = {}) => {
  const m = await rpc('tools/call', { name, arguments: args });
  return { isError: !!m.result.isError, text: m.result.content[0].text };
};

test.after(() => srv.close());

test('MCP handshake and tool listing over HTTP', async () => {
  const init = await rpc('initialize', { protocolVersion: '2025-06-18', capabilities: {}, clientInfo: { name: 't', version: '1' } });
  assert.equal(init.result.serverInfo.name, 'cobot-sim');
  const note = await fetch(base + '/mcp', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ jsonrpc: '2.0', method: 'notifications/initialized' }) });
  assert.equal(note.status, 202);
  const ping = await rpc('ping');
  assert.deepEqual(ping.result, {});
  const list = await rpc('tools/list');
  const names = list.result.tools.map((t) => t.name);
  for (const n of ['movej', 'movel', 'gripper_close', 'run_urscript', 'get_robot_status', 'set_appearance']) assert.ok(names.includes(n), n);
  const movej = list.result.tools.find((t) => t.name === 'movej');
  assert.deepEqual(movej.inputSchema.required, []);
  assert.deepEqual(movej.inputSchema.properties.units.enum, ['rad', 'deg']);
});

test('appearance comes from instance options', async () => {
  const s = await fetch(base + '/state').then((r) => r.json());
  assert.equal(s.state.appearance.name, 'TestBot');
  assert.equal(s.state.appearance.accent, '#7b4fd6');
  const again = await fetch(base + '/state?since=' + s.rev).then((r) => r.json());
  assert.equal(again.unchanged, true);
});

test('tools/call movej, status and errors', async () => {
  const r = await call('movej', { q: [10, -95, 95, -90, -90, 0], units: 'deg' });
  assert.equal(r.isError, false);
  assert.equal(JSON.parse(r.text).accepted, true);
  const st = JSON.parse((await call('get_robot_status')).text);
  assert.equal(st.queued_moves >= 1 || st.is_moving, true);
  const bad = await call('movel', { pose: [3, 0, 0, 3.14, 0, 0] });
  assert.equal(bad.isError, true);
  assert.match(bad.text, /out of reach/);
  const missing = await rpc('tools/call', { name: 'movel', arguments: {} });
  assert.match(missing.error.message, /Missing required parameter: pose/);
});

test('URScript TCP port (30002 style) queues motion', async () => {
  await call('stop');
  const before = JSON.parse((await call('get_robot_status')).text).queued_moves;
  await new Promise((resolve) => {
    const s = net.connect(srv.urscriptPort, '127.0.0.1', () => {
      s.end('def p():\n  movej([0, -1.6, 1.6, -1.57, -1.57, 0], a=1.4, v=1.05)\n  rq_close()\nend\n');
    });
    s.on('close', resolve);
  });
  await new Promise((r) => setTimeout(r, 150));
  const after = JSON.parse((await call('get_robot_status')).text).queued_moves;
  assert.ok(after >= before + 1, `queued ${before} -> ${after}`);
});

test('Dashboard server answers like a UR', async () => {
  const lines = await new Promise((resolve) => {
    const out = [];
    const s = net.connect(srv.dashboardPort, '127.0.0.1');
    s.on('data', (d) => {
      out.push(...d.toString().trim().split('\n'));
      if (out.length === 1) s.write('robotmode\n');
      else if (out.length === 2) s.write('safetystatus\n');
      else if (out.length >= 3) { s.end(); resolve(out); }
    });
  });
  assert.match(lines[0], /Dashboard Server/);
  assert.match(lines[1], /^Robotmode: /);
  assert.match(lines[2], /^Safetystatus: NORMAL/);
});
