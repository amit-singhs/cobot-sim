#!/usr/bin/env node
/**
 * Tiny MCP client for trying the cobot-sim tools from a terminal.
 *
 *   npm run mcp -- list                         # list all tools with their parameters
 *   npm run mcp -- describe movej               # full schema of one tool
 *   npm run mcp -- call get_robot_status
 *   npm run mcp -- call movej '{"q":[0,-90,90,-90,-90,0],"units":"deg"}'
 *   npm run mcp -- call move_to_position x=-0.45 y=0.18 z=0.2 orientation=down
 *   npm run mcp -- watch                        # live status until the arm is idle
 *   npm run mcp -- script "movej([0,-1.57,1.57,-1.57,-1.57,0])"
 *
 * Target another instance / mimOE:  --url http://localhost:8083/api/cobot-sim/v1/mcp
 * or set COBOT_MCP_URL.
 */
const argv = process.argv.slice(2);
let url = process.env.COBOT_MCP_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp';
const ui = argv.indexOf('--url');
if (ui >= 0) { url = argv[ui + 1]; argv.splice(ui, 2); }
const tok = argv.indexOf('--token');
let token = process.env.COBOT_MCP_TOKEN || '';
if (tok >= 0) { token = argv[tok + 1]; argv.splice(tok, 2); }

let id = 1;
async function rpc(method, params) {
  const resp = await fetch(url, {
    method: 'POST',
    headers: Object.assign({ 'Content-Type': 'application/json' }, token ? { Authorization: 'Bearer ' + token } : {}),
    body: JSON.stringify({ jsonrpc: '2.0', id: id++, method, params }),
  });
  const text = await resp.text();
  const msg = JSON.parse(text);
  if (msg.error) throw new Error(`${msg.error.message}${msg.error.data ? ': ' + msg.error.data : ''}`);
  return msg.result;
}

function parseArgsList(list) {
  if (!list.length) return {};
  if (list.length === 1 && list[0].trim().startsWith('{')) return JSON.parse(list[0]);
  const out = {};
  for (const kv of list) {
    const i = kv.indexOf('=');
    if (i < 0) throw new Error(`Bad argument "${kv}". Use key=value or a JSON object.`);
    const k = kv.slice(0, i);
    const v = kv.slice(i + 1);
    try { out[k] = JSON.parse(v); } catch (e) { out[k] = v; }
  }
  return out;
}

function printResult(result) {
  for (const c of result.content || []) {
    if (c.type === 'text') console.log(c.text);
  }
  if (result.isError) process.exitCode = 1;
}

const C = { dim: (s) => `\x1b[2m${s}\x1b[0m`, b: (s) => `\x1b[1m${s}\x1b[0m`, c: (s) => `\x1b[36m${s}\x1b[0m` };

async function main() {
  const cmd = argv[0] || 'help';
  if (cmd === 'help' || cmd === '--help') {
    console.log(`Usage:
  npm run mcp -- list
  npm run mcp -- describe <tool>
  npm run mcp -- call <tool> [JSON | key=value ...]
  npm run mcp -- script "<URScript>"
  npm run mcp -- watch
  options: --url <mcp endpoint> (default ${url})`);
    return;
  }
  const init = await rpc('initialize', { protocolVersion: '2025-06-18', capabilities: {}, clientInfo: { name: 'cobot-sim-cli', version: '1.0.0' } });
  if (cmd === 'init') { console.log(JSON.stringify(init, null, 2)); return; }
  if (cmd === 'list') {
    const { tools } = await rpc('tools/list');
    console.log(C.dim(`${tools.length} tools on ${init.serverInfo.name} ${init.serverInfo.version} (${url})\n`));
    for (const t of tools) {
      const props = t.inputSchema.properties || {};
      const req = new Set(t.inputSchema.required || []);
      const sig = Object.keys(props).map((k) => (req.has(k) ? k : k + '?')).join(', ');
      console.log(`${C.b(C.c(t.name))}(${sig})`);
      console.log('  ' + C.dim(t.description.slice(0, 150) + (t.description.length > 150 ? '…' : '')));
    }
    return;
  }
  if (cmd === 'describe') {
    const { tools } = await rpc('tools/list');
    const t = tools.find((x) => x.name === argv[1]);
    if (!t) throw new Error('No tool named ' + argv[1]);
    console.log(JSON.stringify(t, null, 2));
    return;
  }
  if (cmd === 'call') {
    const name = argv[1];
    if (!name) throw new Error('call needs a tool name');
    const result = await rpc('tools/call', { name, arguments: parseArgsList(argv.slice(2)) });
    printResult(result);
    return;
  }
  if (cmd === 'script') {
    const result = await rpc('tools/call', { name: 'run_urscript', arguments: { script: argv.slice(1).join(' ') } });
    printResult(result);
    return;
  }
  if (cmd === 'watch') {
    for (;;) {
      const r = await rpc('tools/call', { name: 'get_robot_status', arguments: {} });
      const s = JSON.parse(r.content[0].text);
      process.stdout.write(`\r${s.robot_mode.padEnd(9)} ${s.safety_status.padEnd(15)} q=[${s.joints_deg.map((v) => v.toFixed(1).padStart(7)).join(',')}] ` +
        `grip=${String(s.gripper.width_mm).padStart(5)}mm ${s.gripper.holding ? 'holding ' + s.gripper.holding : ''}   `);
      if (!s.is_moving && s.queued_moves === 0) { process.stdout.write('\n'); break; }
      await new Promise((r2) => setTimeout(r2, 200));
    }
    return;
  }
  throw new Error('Unknown command ' + cmd + ' (try: list, describe, call, script, watch)');
}

main().catch((e) => {
  console.error('Error:', e.message);
  if (/fetch failed|ECONNREFUSED/.test(e.message)) console.error(`Is the simulator running? Start it with "npm start". (URL: ${url})`);
  process.exit(1);
});
