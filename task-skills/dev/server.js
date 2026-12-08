#!/usr/bin/env node
/**
 * Local runner for the task-skills mim (no mimOE needed): hosts src/index.js in a
 * mimOE-compatible context at http://localhost:8095/api/task-skills/v1/mcp
 *
 *   node dev/server.js [--port 8095] [--robot http://localhost:8090/api/cobot-sim/v1/mcp]
 *                      [--adapter cobot-sim|ur] [--workcell cobot-sim|ur-table] [--toolset minimal|standard|full] [--fresh]
 */
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { createContext, invokeMim, loadMimHandler } from './mimoe-context.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const PREFIX = '/api/task-skills/v1';

function args(argv) {
  const o = {};
  for (let i = 0; i < argv.length; i++) {
    if (!argv[i].startsWith('--')) continue;
    const k = argv[i].slice(2), v = argv[i + 1];
    if (v === undefined || v.startsWith('--')) o[k] = true; else { o[k] = v; i++; }
  }
  return o;
}

export async function startServer(opts = {}) {
  const port = Number(opts.port ?? process.env.PORT ?? 8095);
  const env = {
    ROBOT_MCP_URL: opts.robot || process.env.ROBOT_MCP_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp',
    ROBOT_ADAPTER: opts.adapter || process.env.ROBOT_ADAPTER || 'cobot-sim',
    TOOLSET: opts.toolset || process.env.TOOLSET || 'standard',
  };
  const wc = opts.workcell || process.env.WORKCELL;
  if (wc) env.WORKCELL = wc;
  if (process.env.WORKCELL_JSON) env.WORKCELL_JSON = process.env.WORKCELL_JSON;
  if (process.env.ROBOT_MCP_TOKEN) env.ROBOT_MCP_TOKEN = process.env.ROBOT_MCP_TOKEN;
  const storageFile = path.join(opts.dataDir || path.join(ROOT, '.data'), `task-skills-${opts.instance || port}.json`);
  if (opts.workcell) env.WORKCELL = opts.workcell;
  if (opts.fresh) { try { fs.unlinkSync(storageFile); } catch (e) { /* none */ } }
  const context = createContext({ env, storageFile, httpPort: port });
  const handler = await loadMimHandler(pathToFileURL(path.join(ROOT, 'src/index.js')).href);

  const server = http.createServer((req, res) => {
    const chunks = [];
    req.on('data', (c) => chunks.push(c));
    req.on('end', async () => {
      const url = req.url || '/';
      if (!url.startsWith(PREFIX) && url !== '/mcp') {
        res.writeHead(404, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ error: 'Use ' + PREFIX + '/mcp' }));
        return;
      }
      const sub = url === '/mcp' ? '/mcp' : url.slice(PREFIX.length) || '/';
      const body = Buffer.concat(chunks).toString('utf8');
      const r = await invokeMim(handler, context, { method: req.method, url: PREFIX + sub, headers: req.headers, body });
      res.writeHead(r.status, r.headers);
      res.end(r.body);
      if (!opts.quiet && req.method === 'POST') {
        try {
          const m = JSON.parse(body);
          if (m.method === 'tools/call') console.log(`[task-skills] ${m.params.name} ${JSON.stringify(m.params.arguments || {}).slice(0, 140)}`);
        } catch (e) { /* ignore */ }
      }
    });
  });
  await new Promise((resolve, reject) => { server.once('error', reject); server.listen(port, opts.host || '0.0.0.0', resolve); });
  const actual = server.address().port;
  if (!opts.quiet) {
    console.log('');
    console.log('  task-skills  ·  high-level robot skills over MCP (mimik mim)');
    console.log(`  MCP endpoint : http://localhost:${actual}${PREFIX}/mcp   (toolset: ${env.TOOLSET})`);
    console.log(`  Robot        : ${env.ROBOT_MCP_URL}   (adapter: ${env.ROBOT_ADAPTER}${wc ? ', workcell: ' + wc : ''})`);
    console.log('');
  }
  return { port: actual, close: () => new Promise((r) => server.close(() => { context.storage.flush && context.storage.flush(); r(); })) };
}

const isMain = process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isMain) {
  const a = args(process.argv.slice(2));
  startServer({ port: a.port, robot: a.robot, adapter: a.adapter, workcell: a.workcell, toolset: a.toolset, fresh: !!a.fresh }).catch((e) => {
    console.error('Failed to start task-skills:', e.message);
    process.exit(1);
  });
}
