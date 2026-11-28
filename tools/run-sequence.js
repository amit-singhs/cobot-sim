#!/usr/bin/env node
/**
 * Run a sequence of MCP tool calls from a JSON file — a simple way to script
 * coordinated robot actions and to check that tools behave as expected.
 *
 *   npm run sequence -- examples/sequences/wave.json
 *   npm run sequence -- examples/sequences/pick-and-place.json --url http://localhost:8083/api/cobot-sim/v1/mcp
 *   npm run sequence -- examples/sequences/joint-tour.json --loop
 *
 * File format:
 * {
 *   "name": "My sequence",
 *   "steps": [
 *     { "tool": "movej", "args": { "q": [0,-90,90,-90,-90,0], "units": "deg" } },
 *     { "tool": "gripper_close", "expect": { "object_detected": true } },   // check fields of the result
 *     { "wait": "idle" },                                                   // until the arm has stopped
 *     { "sleep": 0.5 },                                                     // seconds, client side
 *     { "repeat": 3, "steps": [ ... ] },
 *     { "log": "Some text to print" }
 *   ]
 * }
 * A step with "expect_error": true passes only if the tool returns an error
 * (useful for testing safety limits). Use "$scene.<id>.x" / ".y" / ".z" / ".top_z" / ".yaw"
 * in args to refer to live object positions from get_scene.
 */
import fs from 'node:fs';

const argv = process.argv.slice(2);
const opt = (k) => { const i = argv.indexOf('--' + k); if (i < 0) return undefined; const v = argv[i + 1]; argv.splice(i, v && !v.startsWith('--') ? 2 : 1); return v && !v.startsWith('--') ? v : true; };
const url = opt('url') || process.env.COBOT_MCP_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp';
const loop = !!opt('loop');
const file = argv[0];
if (!file) {
  console.log('Usage: npm run sequence -- <file.json> [--url <mcp url>] [--loop]\nExamples are in examples/sequences/.');
  process.exit(1);
}
const seq = JSON.parse(fs.readFileSync(file, 'utf8'));

const C = { g: (s) => `\x1b[32m${s}\x1b[0m`, r: (s) => `\x1b[31m${s}\x1b[0m`, d: (s) => `\x1b[2m${s}\x1b[0m`, b: (s) => `\x1b[1m${s}\x1b[0m` };
let id = 1;
let passed = 0, failed = 0;

async function tool(name, args = {}) {
  const resp = await fetch(url, {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ jsonrpc: '2.0', id: id++, method: 'tools/call', params: { name, arguments: args } }),
  });
  const msg = await resp.json();
  if (msg.error) return { isError: true, text: msg.error.message + (msg.error.data ? ': ' + msg.error.data : '') };
  const text = msg.result.content.map((c) => c.text).join('\n');
  let data = null;
  try { data = JSON.parse(text); } catch (e) { /* plain text */ }
  return { isError: !!msg.result.isError, text, data };
}

let scene = null;
async function resolveRefs(v) {
  if (typeof v === 'string' && v.startsWith('$scene.')) {
    if (!scene) scene = (await tool('get_scene')).data;
    const [, oid, field] = v.split('.');
    const ob = scene.objects.find((o) => o.id === oid);
    if (!ob) throw new Error(`No object "${oid}" in the scene`);
    const map = { x: ob.position[0], y: ob.position[1], z: ob.position[2], top_z: ob.top_z, yaw: ob.yaw_deg, height: ob.size_m[2] };
    if (!(field in map)) throw new Error(`Unknown field ${field} (use x, y, z, top_z, yaw, height)`);
    return map[field];
  }
  if (Array.isArray(v)) return Promise.all(v.map(resolveRefs));
  if (v && typeof v === 'object') {
    const o = {};
    for (const [k, x] of Object.entries(v)) o[k] = await resolveRefs(x);
    return o;
  }
  return v;
}

/** Allow simple arithmetic like "$scene.cube-1.z+0.15" */
async function resolveExpr(v) {
  if (typeof v === 'string') {
    const m = /^(\$scene\.[\w-]+\.\w+)\s*([+-])\s*([\d.]+)$/.exec(v);
    if (m) {
      const base = await resolveRefs(m[1]);
      return Math.round((m[2] === '+' ? base + Number(m[3]) : base - Number(m[3])) * 10000) / 10000;
    }
    return resolveRefs(v);
  }
  if (Array.isArray(v)) return Promise.all(v.map(resolveExpr));
  if (v && typeof v === 'object') {
    const o = {};
    for (const [k, x] of Object.entries(v)) o[k] = await resolveExpr(x);
    return o;
  }
  return v;
}

async function waitIdle(timeoutS = 120) {
  const t0 = Date.now();
  for (;;) {
    const s = (await tool('get_robot_status')).data;
    if (!s.is_moving && s.queued_moves === 0) return s;
    if ((Date.now() - t0) / 1000 > timeoutS) throw new Error('timed out waiting for the arm to stop');
    await new Promise((r) => setTimeout(r, Math.min(500, Math.max(100, s.time_to_idle_s * 1000))));
  }
}

function check(expect, data) {
  const problems = [];
  for (const [k, want] of Object.entries(expect || {})) {
    const got = k.split('.').reduce((o, p) => (o == null ? undefined : o[p]), data);
    if (JSON.stringify(got) !== JSON.stringify(want)) problems.push(`${k}: expected ${JSON.stringify(want)}, got ${JSON.stringify(got)}`);
  }
  return problems;
}

async function runSteps(steps, depth = 0) {
  const pad = '  '.repeat(depth);
  for (const step of steps) {
    if (step.log) { console.log(pad + C.b(step.log)); continue; }
    if (step.sleep !== undefined) { await new Promise((r) => setTimeout(r, step.sleep * 1000)); continue; }
    if (step.wait) {
      process.stdout.write(pad + C.d('… waiting until idle'));
      const s = await waitIdle(step.timeout || 120);
      console.log(C.d(` (${s.safety_status})`));
      if (step.expect) report(pad, 'robot status', check(step.expect, s), '');
      scene = null;
      continue;
    }
    if (step.repeat) {
      for (let i = 0; i < step.repeat; i++) {
        console.log(pad + C.d(`repeat ${i + 1}/${step.repeat}`));
        await runSteps(step.steps, depth + 1);
      }
      continue;
    }
    if (step.tool) {
      const args = await resolveExpr(step.args || {});
      const res = await tool(step.tool, args);
      const label = `${step.tool} ${JSON.stringify(args)}`.slice(0, 96);
      let problems = [];
      if (step.expect_error) {
        if (!res.isError) problems.push('expected an error, but the tool succeeded');
      } else if (res.isError) {
        problems.push(res.text.slice(0, 200));
      } else {
        problems = check(step.expect, res.data || {});
      }
      const extra = res.data && res.data.duration_s !== undefined ? C.d(` ${res.data.duration_s}s`) : '';
      const warn = res.data && res.data.warning ? C.r('  ⚠ ' + res.data.warning) : '';
      report(pad, label, problems, extra + warn);
      if (problems.length && step.stop_on_fail !== false && !step.expect_error) {
        if (!seq.continue_on_error) throw new Error('sequence stopped');
      }
      if (/reset_simulation|spawn_object|remove_object/.test(step.tool)) scene = null;
    }
  }
}

function report(pad, label, problems, extra) {
  if (problems.length) {
    failed++;
    console.log(`${pad}${C.r('✗')} ${label}${extra}`);
    problems.forEach((p) => console.log(`${pad}    ${C.r(p)}`));
  } else {
    passed++;
    console.log(`${pad}${C.g('✓')} ${label}${extra}`);
  }
}

(async () => {
  console.log(C.b(seq.name || file) + C.d(`  →  ${url}`));
  if (seq.description) console.log(C.d(seq.description));
  do {
    try {
      await runSteps(seq.steps || []);
    } catch (e) {
      if (e.message !== 'sequence stopped') {
        console.error(C.r('Error: ' + e.message));
        if (/fetch failed|ECONNREFUSED/.test(e.message)) console.error('Is the simulator running? Start it with: npm start');
      }
      failed++;
      break;
    }
  } while (loop);
  console.log(`\n${passed} passed, ${failed} failed`);
  process.exit(failed ? 1 : 0);
})();
