#!/usr/bin/env node
/**
 * cobot-sim local runtime
 *
 *  - Hosts the cobot-sim mim (mim/src) in a mimOE-compatible context, so the
 *    MCP server is reachable at  http://localhost:<port>/api/cobot-sim/v1/mcp
 *    (the same path it has on mimOE: /api/<mim>/v1/mcp).
 *  - Serves the photoreal 3D viewer at http://localhost:<port>/
 *  - Opens the classic UR controller ports:
 *      30002  URScript (primary/secondary client interface) - send program text
 *      29999  Dashboard server (power on, brake release, unlock protective stop, ...)
 *  - Proxy mode (--api <url>): instead of hosting the mim, forward everything
 *    to a mim already deployed on mimOE, and just serve the viewer.
 *
 * Usage: node dev-server/server.js [--port 8090] [--name "Cell A"] [--color safety_orange]
 *                                 [--body white] [--urscript-port 30002] [--dashboard-port 29999]
 *                                 [--api http://localhost:8083/api/cobot-sim/v1] [--fresh]
 *                                 [--maintenance]   (scenario 2: shows the joint-wear panel in the viewer)
 */
import http from 'node:http';
import net from 'node:net';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { createContext, invokeMim, loadMimHandler } from './mimoe-context.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const API_PREFIX = '/api/cobot-sim/v1';

const MIME = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8',
  '.json': 'application/json', '.png': 'image/png', '.jpg': 'image/jpeg', '.svg': 'image/svg+xml',
  '.hdr': 'application/octet-stream', '.ico': 'image/x-icon', '.woff2': 'font/woff2', '.glb': 'model/gltf-binary',
};

export function parseArgs(argv) {
  const out = {};
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (!a.startsWith('--')) continue;
    const key = a.slice(2);
    const next = argv[i + 1];
    if (next === undefined || next.startsWith('--')) out[key] = true;
    else { out[key] = next; i++; }
  }
  return out;
}

function readBody(req) {
  return new Promise((resolve) => {
    const chunks = [];
    req.on('data', (c) => chunks.push(c));
    req.on('end', () => resolve(Buffer.concat(chunks).toString('utf8')));
  });
}

export async function startServer(options = {}) {
  const port = Number(options.port ?? process.env.PORT ?? 8090);
  const host = options.host || process.env.HOST || '0.0.0.0';
  const remoteApi = options.api ? String(options.api).replace(/\/$/, '') : null;
  const urPort = options.urscriptPort ?? Number(process.env.URSCRIPT_PORT ?? 30002);
  const dashPort = options.dashboardPort ?? Number(process.env.DASHBOARD_PORT ?? 29999);
  const quiet = !!options.quiet;
  const maintenance = !!options.maintenance;
  const log = (...a) => { if (!quiet) console.log(...a); };

  /* ---------------------------------------------- mim (local or remote) */
  let call; // (method, subPath, body, headers) -> {status, headers, body}
  let context = null;
  if (!remoteApi) {
    const dataDir = options.dataDir || path.join(ROOT, '.data');
    const storageFile = path.join(dataDir, `state-${options.instance || port}.json`);
    if (options.fresh) { try { fs.unlinkSync(storageFile); } catch (e) { /* none */ } }
    context = createContext({
      env: {
        ROBOT_NAME: options.name || process.env.ROBOT_NAME || 'Cobot-1',
        ROBOT_COLOR: options.color || process.env.ROBOT_COLOR || 'teal',
        ROBOT_BODY_COLOR: options.body || process.env.ROBOT_BODY_COLOR || 'white',
      },
      storageFile,
      httpPort: port,
    });
    const handler = await loadMimHandler(pathToFileURL(path.join(ROOT, 'mim/src/index.js')).href);
    call = (method, sub, body = '', headers = {}) => invokeMim(handler, context, { method, url: API_PREFIX + sub, headers, body });
  } else {
    call = async (method, sub, body = '', headers = {}) => {
      const resp = await fetch(remoteApi + sub, {
        method, headers: { 'Content-Type': headers['content-type'] || 'application/json', Authorization: headers.authorization || '' },
        body: method === 'GET' || method === 'HEAD' ? undefined : body,
      });
      const text = await resp.text();
      return { status: resp.status, headers: { 'Content-Type': resp.headers.get('content-type') || 'application/json' }, body: text };
    };
  }

  const callTool = async (name, args = {}) => {
    const r = await call('POST', '/mcp', JSON.stringify({ jsonrpc: '2.0', id: Date.now(), method: 'tools/call', params: { name, arguments: args } }));
    const msg = JSON.parse(r.body);
    if (msg.error) throw new Error(msg.error.message + (msg.error.data ? ': ' + msg.error.data : ''));
    const text = msg.result.content.map((c) => c.text).join('\n');
    if (msg.result.isError) throw new Error(text.replace(/^Error:\s*/, ''));
    try { return JSON.parse(text); } catch (e) { return text; }
  };

  /* ------------------------------------------------------- HTTP server */
  const distDir = path.join(ROOT, 'viewer', 'dist');
  const server = http.createServer(async (req, res) => {
    try {
      const url = req.url || '/';
      const pathname = url.split('?')[0];
      if (pathname.startsWith(API_PREFIX) || pathname === '/mcp') {
        const sub = pathname === '/mcp' ? '/mcp' + url.slice(4) : url.slice(API_PREFIX.length) || '/';
        const body = await readBody(req);
        const r = await call(req.method, sub, body, req.headers);
        const headers = Object.assign({ 'Cache-Control': 'no-store' }, r.headers);
        res.writeHead(r.status, headers);
        res.end(r.body);
        if (pathname.endsWith('/mcp') && req.method === 'POST' && !quiet && process.env.LOG_MCP !== '0') {
          try {
            const m = JSON.parse(body);
            if (m.method === 'tools/call') log(`[mcp] ${m.params.name} ${JSON.stringify(m.params.arguments || {}).slice(0, 120)}`);
          } catch (e) { /* ignore */ }
        }
        return;
      }
      if (pathname === '/viewer-config.json') {
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ api: API_PREFIX, mode: remoteApi ? 'mimoe-proxy' : 'local', remote: remoteApi, maintenance }));
        return;
      }
      // static viewer
      let file = path.normalize(path.join(distDir, decodeURIComponent(pathname)));
      if (!file.startsWith(distDir)) { res.writeHead(403); res.end(); return; }
      if (fs.existsSync(file) && fs.statSync(file).isDirectory()) file = path.join(file, 'index.html');
      if (!fs.existsSync(file)) file = path.join(distDir, 'index.html');
      if (!fs.existsSync(file)) {
        res.writeHead(200, { 'Content-Type': 'text/html' });
        res.end('<h2>cobot-sim</h2><p>The 3D viewer has not been built yet. Run <code>npm start</code> (or <code>npm run build:viewer</code>).</p>' +
          `<p>MCP endpoint is live at <code>${API_PREFIX}/mcp</code>.</p>`);
        return;
      }
      res.writeHead(200, { 'Content-Type': MIME[path.extname(file)] || 'application/octet-stream', 'Cache-Control': file.endsWith('index.html') ? 'no-store' : 'public, max-age=3600' });
      fs.createReadStream(file).pipe(res);
    } catch (e) {
      res.writeHead(500, { 'Content-Type': 'application/json' });
      res.end(JSON.stringify({ error: e.message }));
    }
  });

  await new Promise((resolve, reject) => {
    server.once('error', reject);
    server.listen(port, host, resolve);
  });
  const actualPort = server.address().port;

  /* ------------------------------------ URScript port (like UR 30002) */
  const servers = [server];
  const listenTcp = (p, name, onConn) => new Promise((resolve) => {
    if (!p && p !== 0) return resolve(null);
    if (p < 0) return resolve(null);
    const s = net.createServer(onConn);
    s.once('error', (e) => { log(`[${name}] port ${p} unavailable (${e.code}); ${name} interface disabled.`); resolve(null); });
    s.listen(p, host, () => { servers.push(s); resolve(s); });
  });

  const urServer = urPort === false ? null : await listenTcp(urPort, 'urscript', (sock) => {
    let buf = '';
    let block = null;
    const runScript = async (script) => {
      try {
        const r = await call('POST', '/urscript', script, { 'content-type': 'text/plain' });
        const j = JSON.parse(r.body);
        if (r.status >= 400) log(`[urscript] ERROR ${j.error}`);
        else log(`[urscript] program ok: ${j.queued_actions} actions, ${j.time_to_complete_s}s`);
      } catch (e) { log('[urscript] ' + e.message); }
    };
    sock.on('data', (d) => {
      buf += d.toString('utf8');
      let idx;
      while ((idx = buf.indexOf('\n')) >= 0) {
        const line = buf.slice(0, idx).replace(/\r$/, '');
        buf = buf.slice(idx + 1);
        if (block !== null) {
          block.push(line);
          if (/^end\s*$/.test(line)) { const s = block.join('\n'); block = null; runScript(s); }
        } else if (/^\s*def\s+\w+\s*\(\s*\)\s*:/.test(line)) {
          block = [line];
        } else if (line.trim()) {
          runScript(line);
        }
      }
    });
    sock.on('error', () => {});
  });

  /* --------------------------------------- Dashboard server (UR 29999) */
  const dashServer = dashPort === false ? null : await listenTcp(dashPort, 'dashboard', (sock) => {
    sock.write('Connected: Universal Robots Dashboard Server (cobot-sim)\n');
    let buf = '';
    const reply = (s) => sock.write(s + '\n');
    const handle = async (cmdRaw) => {
      const cmd = cmdRaw.trim().toLowerCase();
      try {
        if (cmd === 'power on') { await callTool('power', { action: 'on' }); return reply('Powering on'); }
        if (cmd === 'power off') { await callTool('power', { action: 'off' }); return reply('Powering off'); }
        if (cmd === 'brake release') { await callTool('power', { action: 'on' }); return reply('Brake releasing'); }
        if (cmd === 'unlock protective stop') { await callTool('unlock_protective_stop'); return reply('Protective stop releasing'); }
        if (cmd === 'close safety popup' || cmd === 'close popup') return reply('closing safety popup');
        if (cmd === 'stop') { await callTool('stop'); return reply('Stopped'); }
        if (cmd === 'pause') { await callTool('stop'); return reply('Pausing program'); }
        if (cmd === 'play') return reply('Starting program');
        const st = await callTool('get_robot_status');
        if (cmd === 'robotmode') return reply('Robotmode: ' + st.robot_mode);
        if (cmd === 'safetystatus' || cmd === 'safetymode') return reply('Safetystatus: ' + st.safety_status);
        if (cmd === 'running') return reply('Program running: ' + (st.is_moving || st.queued_moves > 0 ? 'true' : 'false'));
        if (cmd === 'programstate') return reply((st.is_moving || st.queued_moves > 0 ? 'PLAYING' : 'STOPPED') + ' cobot-sim');
        if (cmd === 'get robot model') return reply('UR5');
        if (cmd === 'get serial number') return reply('20265000001');
        if (cmd === 'polyscopeversion') return reply('URSoftware 5.15.0 (cobot-sim)');
        if (cmd === 'is in remote control') return reply('true');
        if (cmd === 'quit') { reply('Disconnected'); return sock.end(); }
        if (cmd === 'shutdown') return reply('Shutting down (ignored by simulator)');
        return reply(`could not understand: '${cmdRaw.trim()}'`);
      } catch (e) { return reply('Error: ' + e.message); }
    };
    sock.on('data', (d) => {
      buf += d.toString('utf8');
      let idx;
      while ((idx = buf.indexOf('\n')) >= 0) {
        const line = buf.slice(0, idx);
        buf = buf.slice(idx + 1);
        if (line.trim()) handle(line);
      }
    });
    sock.on('error', () => {});
  });

  const base = `http://localhost:${actualPort}`;
  log('');
  log('  ┌──────────────────────────────────────────────────────────────┐');
  log('  │  cobot-sim  ·  6-DOF cobot simulator (mimik mim + MCP)       │');
  log('  └──────────────────────────────────────────────────────────────┘');
  log(`  Mode          : ${remoteApi ? 'viewer + proxy to mimOE mim at ' + remoteApi : 'local mimOE emulation (mim/src running in Node)'}`);
  log(`  3D viewer     : ${base}/`);
  log(`  MCP endpoint  : ${base}${API_PREFIX}/mcp   (POST, JSON-RPC 2.0)`);
  log(`  Read-only MCP : ${base}${API_PREFIX}/observe/mcp   (telemetry + status, cannot move the arm)`);
  if (maintenance) log('  Maintenance   : joint-wear panel ON in the viewer (scenario 2)');
  if (urServer) log(`  URScript port : tcp://localhost:${urServer.address().port}`);
  if (dashServer) log(`  Dashboard     : tcp://localhost:${dashServer.address().port}`);
  log('');

  return {
    port: actualPort,
    urscriptPort: urServer ? urServer.address().port : null,
    dashboardPort: dashServer ? dashServer.address().port : null,
    call,
    callTool,
    context,
    close: () => Promise.all(servers.map((s) => new Promise((r) => s.close(() => r())))).then(() => {
      if (context && context.storage.flush) context.storage.flush();
    }),
  };
}

const isMain = process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isMain) {
  const a = parseArgs(process.argv.slice(2));
  startServer({
    port: a.port,
    host: a.host,
    name: a.name,
    color: a.color,
    body: a.body,
    api: a.api,
    fresh: !!a.fresh,
    maintenance: !!a.maintenance,
    instance: a.instance,
    urscriptPort: a['urscript-port'] !== undefined ? (a['urscript-port'] === 'off' ? false : Number(a['urscript-port'])) : undefined,
    dashboardPort: a['dashboard-port'] !== undefined ? (a['dashboard-port'] === 'off' ? false : Number(a['dashboard-port'])) : undefined,
  }).catch((e) => {
    console.error('Failed to start cobot-sim:', e.message);
    if (e.code === 'EADDRINUSE') console.error('Port in use. Try: npm start -- --port 8091');
    process.exit(1);
  });
}
