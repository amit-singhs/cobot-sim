#!/usr/bin/env node
/**
 * Demo: a scripted "agent" that uses the MCP tools to pick up the teal cube
 * and stack it on the orange one. Watch it in the 3D viewer.
 *
 *   npm start            (terminal 1)
 *   npm run demo         (terminal 2)
 *
 * Optional: --url http://localhost:8083/api/cobot-sim/v1/mcp   (mim on mimOE)
 */
const argv = process.argv.slice(2);
const ui = argv.indexOf('--url');
const url = ui >= 0 ? argv[ui + 1] : (process.env.COBOT_MCP_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp');

let id = 1;
async function tool(name, args = {}, quiet = false) {
  const resp = await fetch(url, {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ jsonrpc: '2.0', id: id++, method: 'tools/call', params: { name, arguments: args } }),
  });
  const msg = await resp.json();
  if (msg.error) throw new Error(msg.error.message);
  const text = msg.result.content[0].text;
  if (msg.result.isError) throw new Error(text);
  const data = JSON.parse(text);
  if (quiet) return data;
  const short = data.duration_s !== undefined ? `${data.duration_s}s` : '';
  console.log(`  → ${name.padEnd(22)} ${JSON.stringify(args).slice(0, 70).padEnd(72)} ${short}${data.warning ? '  ⚠ ' + data.warning : ''}${data.grasped_object ? '  ✓ grasped ' + data.grasped_object : ''}`);
  return data;
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function waitIdle() {
  for (;;) {
    const s = await tool('get_robot_status', {}, true);
    if (!s.is_moving && s.queued_moves === 0) return s;
    await sleep(Math.min(1000, Math.max(150, s.time_to_idle_s * 1000)));
  }
}

async function main() {
  console.log(`cobot-sim demo — MCP endpoint ${url}\n`);
  await tool('reset_simulation');
  // the demo scene has only the green cube; add a second cube to stack on
  await tool('spawn_object', { id: 'cube-2', size: 0.04, color: '#ff6a13', x: -0.30, y: 0.30, yaw_deg: 30 });
  const scene = await tool('get_scene');
  const src = scene.objects.find((o) => o.id === 'cube-1');
  const dst = scene.objects.find((o) => o.id === 'cube-2');
  if (!src || !dst) throw new Error('Expected cube-1 and cube-2 in the scene.');

  const [sx, sy, sz] = src.position;
  const [dx, dy] = dst.position;
  const dstTop = dst.top_z;
  const srcHalf = src.size_m[2] / 2;

  console.log('\n1) approach and grasp cube-1');
  await tool('gripper_open', {});
  await tool('move_to_position', { x: sx, y: sy, z: sz + 0.15, orientation: 'down', yaw_deg: src.yaw_deg, motion: 'joint' });
  await tool('move_to_position', { x: sx, y: sy, z: sz + 0.002, orientation: 'down', yaw_deg: src.yaw_deg, speed: 0.15 });
  const grip = await tool('gripper_close', { force_pct: 40 });
  if (!grip.object_detected) throw new Error('Gripper did not detect the cube');

  console.log('\n2) lift, carry and stack it on cube-2');
  await tool('move_relative', { dz: 0.15 });
  await tool('move_to_position', { x: dx, y: dy, z: dstTop + srcHalf + 0.12, orientation: 'down', yaw_deg: dst.yaw_deg, motion: 'joint' });
  await tool('move_to_position', { x: dx, y: dy, z: dstTop + srcHalf + 0.003, orientation: 'down', yaw_deg: dst.yaw_deg, speed: 0.1 });
  await tool('gripper_open', {});
  await tool('move_relative', { dz: 0.12 });

  console.log('\n3) back home');
  await tool('move_to_named_position', { name: 'home' });

  const st = await tool('get_robot_status');
  console.log(`\nQueued — the arm will be busy for ${st.time_to_idle_s}s. Waiting…`);
  await waitIdle();
  const after = await tool('get_scene');
  const moved = after.objects.find((o) => o.id === 'cube-1');
  console.log(`\nDone. cube-1 is now at [${moved.position.join(', ')}] (top of cube-2 is z=${dstTop}).`);
}

main().catch((e) => {
  console.error('\nDemo failed:', e.message);
  if (/fetch failed|ECONNREFUSED/.test(e.message)) console.error('Start the simulator first: npm start');
  process.exit(1);
});
