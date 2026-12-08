/**
 * Request handling for the task-skills mim (mimOE) — also used unchanged by
 * the local runner in dev/server.js.
 *
 * Configuration (mim env on mimOE, environment variables locally):
 *   ROBOT_MCP_URL   robot's MCP endpoint (default http://localhost:8090/api/cobot-sim/v1/mcp)
 *   ROBOT_ADAPTER   cobot-sim | ur                      (default cobot-sim)
 *   ROBOT_MCP_TOKEN optional bearer token for the robot's MCP server
 *   WORKCELL        cobot-sim | ur-table, or WORKCELL_JSON with a full workcell object
 *   TOOLSET         minimal | standard | full            (default standard)
 *
 * Routes:  POST /mcp   GET /status   GET /healthcheck   GET /
 */
import { McpClient } from './mcp-client.js';
import { createAdapter } from './adapters/index.js';
import { loadConfig } from './config.js';
import { Skills } from './skills.js';
import { OperationLock } from './executor.js';
import { parseRequest } from './intents.js';
import { createMcpServer, TOOLS, TOOLSETS, SERVER_INFO } from './mcp.js';

let kitCache = null;
let currentContext = null;
let servers = {};

function env(context) { return (context && context.env) || {}; }

function buildKit(context) {
  const e = env(context);
  const key = JSON.stringify([e.ROBOT_MCP_URL, e.ROBOT_ADAPTER, e.WORKCELL, e.WORKCELL_JSON, e.ROBOT_MCP_TOKEN]);
  if (kitCache && kitCache.key === key && kitCache.context === context) return kitCache.kit;
  const cfg = loadConfig(e);
  const url = e.ROBOT_MCP_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp';
  const useFetch = typeof fetch === 'function';
  const client = new McpClient(url, useFetch ? null : context.http, e.ROBOT_MCP_TOKEN);
  const adapter = createAdapter(e.ROBOT_ADAPTER || 'cobot-sim', client, cfg);
  const lock = new OperationLock(context.storage);
  const skills = new Skills({ adapter, lock, storage: context.storage, cfg });
  const kit = {
    skills, cfg, url,
    async doTask(request) {
      const p = parseRequest(request || '');
      const tool = TOOLS[p.skill];
      const res = await tool.call(kit, p.args);
      const understood = `Understood as ${p.skill}(${Object.keys(p.args).filter((k) => p.args[k] !== undefined).map((k) => `${k}: ${JSON.stringify(p.args[k])}`).join(', ')}).`;
      return Object.assign({}, res, { summary: (res.summary || 'Done.'), understood_as: understood });
    },
  };
  kitCache = { key, context, kit };
  return kit;
}

function send(res, status, body) {
  res.statusCode = status;
  if (res.setHeader) {
    res.setHeader('Content-Type', 'application/json');
    res.setHeader('Access-Control-Allow-Origin', '*');
    res.setHeader('Access-Control-Allow-Headers', 'Content-Type, Authorization, Accept, Mcp-Session-Id, Mcp-Protocol-Version');
    res.setHeader('Access-Control-Allow-Methods', 'GET, POST, OPTIONS');
  }
  res.end(body === null || body === undefined ? '' : (typeof body === 'string' ? body : JSON.stringify(body)));
}

function routeOf(url) {
  let p = String(url || '/').split('?')[0].replace(/^.*\/task-skills\/v1/, '');
  if (p.length > 1 && p.endsWith('/')) p = p.slice(0, -1);
  return p || '/';
}

async function handleMcp(context, req, res) {
  let msg;
  try { msg = JSON.parse(typeof req.body === 'string' ? req.body : JSON.stringify(req.body)); } catch (e) {
    return send(res, 400, { jsonrpc: '2.0', id: null, error: { code: -32700, message: 'Parse error' } });
  }
  currentContext = context;
  const toolset = env(context).TOOLSET || 'standard';
  if (!servers[toolset]) servers[toolset] = createMcpServer(() => Promise.resolve(buildKit(currentContext)), toolset);
  const server = servers[toolset];
  const list = Array.isArray(msg) ? msg : [msg];
  const out = [];
  for (const m of list) {
    if (m && m.method === 'ping' && m.id !== undefined) { out.push({ jsonrpc: '2.0', id: m.id, result: {} }); continue; }
    if (m && m.method && m.method.indexOf('notifications/') === 0) continue;
    const r = await server.handleMcpRequest(m);
    if (r) out.push(r);
  }
  if (!out.length) return send(res, 202, null);
  return send(res, 200, Array.isArray(msg) ? out : out[0]);
}

export async function handle(context, req, res) {
  const method = String(req.method || 'GET').toUpperCase();
  const route = routeOf(req.url);
  try {
    if (method === 'OPTIONS') return send(res, 204, null);
    if (route === '/mcp' && method === 'POST') return await handleMcp(context, req, res);
    if (route === '/mcp') return send(res, 405, { error: 'Use POST for MCP JSON-RPC requests.' });
    if (route === '/gesture/pick-place' && method === 'POST') {
      // plain HTTP shortcut for the gesture component (same as the MCP tool gesture_pick_place)
      let body = {};
      try { body = typeof req.body === 'string' ? (req.body ? JSON.parse(req.body) : {}) : (req.body || {}); } catch (e) { body = {}; }
      try {
        return send(res, 200, await buildKit(context).skills.gesturePickPlace(body.object));
      } catch (e) {
        const busy = /^Busy/.test(e.message);
        return send(res, busy ? 409 : 422, { ok: false, busy, summary: e.message, steps: e.steps || [] });
      }
    }
    if (route === '/status') return send(res, 200, await buildKit(context).skills.status());
    if (route === '/healthcheck') return send(res, 200, { status: 'ok', service: SERVER_INFO.name, version: SERVER_INFO.version, robot: buildKit(context).url });
    if (route === '/') {
      return send(res, 200, {
        service: 'task-skills — high-level, robot-agnostic manipulation skills over MCP (mimik @mimik/mcp-kit)',
        mcp: 'POST ./mcp',
        gesture: 'POST ./gesture/pick-place  (pick the cube and put it somewhere nearby)',
        toolsets: TOOLSETS,
        robot: buildKit(context).url,
      });
    }
    return send(res, 404, { error: 'Not found: ' + method + ' ' + route });
  } catch (e) {
    return send(res, 500, { error: e.message });
  }
}
