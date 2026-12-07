#!/usr/bin/env node
/**
 * Try task-skills from a terminal.
 *   npm run task -- "pick the gray cylinder and place it on the orange cube"
 *   npm run tool -- look
 *   npm run tool -- move_object object="teal cube" destination="left"
 *   npm run tool -- list
 * Options: --url http://localhost:8095/api/task-skills/v1/mcp
 */
const argv = process.argv.slice(2);
let url = process.env.TASK_SKILLS_URL || 'http://localhost:8095/api/task-skills/v1/mcp';
const ui = argv.indexOf('--url');
if (ui >= 0) { url = argv[ui + 1]; argv.splice(ui, 2); }
const mode = argv.shift();

async function rpc(method, params) {
  const r = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ jsonrpc: '2.0', id: 1, method, params }) });
  const m = await r.json();
  if (m.error) throw new Error(m.error.message + (m.error.data ? ': ' + m.error.data : ''));
  return m.result;
}

(async () => {
  if (mode === 'task') {
    const res = await rpc('tools/call', { name: 'do_task', arguments: { request: argv.join(' ') } });
    console.log(res.content[0].text);
    process.exitCode = res.isError ? 1 : 0;
    return;
  }
  const name = argv.shift();
  if (!name || name === 'list') {
    const { tools } = await rpc('tools/list', {});
    for (const t of tools) console.log(`${t.name}(${Object.keys(t.inputSchema.properties || {}).join(', ')})\n  ${t.description}\n`);
    return;
  }
  const a = {};
  for (const kv of argv) {
    if (kv.trim().startsWith('{')) { Object.assign(a, JSON.parse(kv)); continue; }
    const i = kv.indexOf('=');
    const k = kv.slice(0, i), v = kv.slice(i + 1);
    try { a[k] = JSON.parse(v); } catch (e) { a[k] = v; }
  }
  const res = await rpc('tools/call', { name, arguments: a });
  console.log(res.content[0].text);
  process.exitCode = res.isError ? 1 : 0;
})().catch((e) => {
  console.error('Error:', e.message);
  if (/fetch failed|ECONNREFUSED/.test(e.message)) console.error('Is task-skills running? Start it with: npm start');
  process.exit(1);
});
