/**
 * Request handling for the cobot-sim mim.
 *
 * mimOE invokes the mim per HTTP request (serverless). The robot state lives
 * in context.storage (mimOE key/value store) so it survives between requests;
 * motion is time-based, so no background loop is needed.
 *
 * Routes (relative to the mim base path, e.g. /api/cobot-sim/v1):
 *   POST /mcp          MCP JSON-RPC 2.0 endpoint (tools/list, tools/call, ...)
 *   GET  /state        Full simulator state for the 3D viewer (?since=<rev>)
 *   POST /urscript     Run a URScript program (text/plain body)
 *   GET  /healthcheck  Liveness + basic info
 *   GET  /             Service description
 */
import {
  createInitialState, advance, executeCommand, nowSec, describeStatus, COMMANDS,
} from '../../core/src/index.js';
import { createMcpServer, SERVER_INFO } from './mcp.js';

var STATE_KEY = 'cobot-sim-state';
var currentContext = null;
var currentSource = 'mcp';
var mcpServer = null;

/* ------------------------------------------------------------ helpers */

function toPromise(v) { return Promise.resolve(v); }

var chain = Promise.resolve();
/** Serialise state mutations (avoid lost updates when requests overlap). */
function serialize(fn) {
  var p = chain.then(fn, fn);
  chain = p.then(function () {}, function () {});
  return p;
}

function envOf(context) { return (context && context.env) || {}; }

function loadState(context) {
  return toPromise(context.storage.getItem(STATE_KEY)).then(function (raw) {
    if (raw) {
      try {
        var s = JSON.parse(raw);
        if (s && s.schema === 3) return s;
        if (s && s.schema === 2) {
          // older saved scene (three objects): start fresh with the demo scene, keep the look
          var up = createInitialState({});
          up.appearance = s.appearance || up.appearance;
          up.rev = (s.rev || 0) + 1;
          return up;
        }
      } catch (e) { /* fall through: re-initialise */ }
    }
    var env = envOf(context);
    return createInitialState({
      name: env.ROBOT_NAME,
      accent: env.ROBOT_COLOR,
      body: env.ROBOT_BODY_COLOR,
    });
  });
}

function saveState(context, state) {
  return toPromise(context.storage.setItem(STATE_KEY, JSON.stringify(state)));
}

/** Load state, run fn(state, t), save if it changed. */
function withState(context, fn) {
  return serialize(function () {
    return loadState(context).then(function (state) {
      var t = nowSec();
      var rev0 = state.rev;
      advance(state, t);
      var out;
      var error = null;
      try { out = fn(state, t); } catch (e) { error = e; }
      var save = state.rev !== rev0 ? saveState(context, state) : Promise.resolve();
      return save.then(function () {
        if (error) throw error;
        return out;
      });
    });
  });
}

function invokeCommand(name, args) {
  return withState(currentContext, function (state, t) {
    return executeCommand(state, name, args, t, currentSource);
  });
}

function getMcp() {
  if (!mcpServer) mcpServer = createMcpServer(invokeCommand);
  return mcpServer;
}

function send(res, status, body, contentType) {
  res.statusCode = status;
  if (res.setHeader) {
    res.setHeader('Content-Type', contentType || 'application/json');
    res.setHeader('Access-Control-Allow-Origin', '*');
    res.setHeader('Access-Control-Allow-Headers', 'Content-Type, Authorization, Accept, Mcp-Session-Id, Mcp-Protocol-Version, X-Cobot-Source');
    res.setHeader('Access-Control-Allow-Methods', 'GET, POST, OPTIONS');
    res.setHeader('Access-Control-Expose-Headers', 'Mcp-Session-Id');
  }
  if (body === undefined || body === null) { res.end(''); return; }
  res.end(typeof body === 'string' ? body : JSON.stringify(body));
}

function routeOf(url) {
  var path = String(url || '/').split('?')[0];
  path = path.replace(/^.*\/cobot-sim\/v1/, '');
  if (path.length > 1 && path.charAt(path.length - 1) === '/') path = path.slice(0, -1);
  return path || '/';
}

function queryOf(url) {
  var q = {};
  var s = String(url || '').split('?')[1];
  if (!s) return q;
  s.split('&').forEach(function (kv) {
    var i = kv.indexOf('=');
    if (i > 0) q[decodeURIComponent(kv.slice(0, i))] = decodeURIComponent(kv.slice(i + 1));
  });
  return q;
}

function bodyText(req) {
  var b = req.body;
  if (b === undefined || b === null) return '';
  return typeof b === 'string' ? b : JSON.stringify(b);
}

/* ------------------------------------------------------------- routes */

function handleMcp(context, req, res) {
  var text = bodyText(req);
  var msg;
  try { msg = JSON.parse(text); } catch (e) {
    send(res, 400, { jsonrpc: '2.0', id: null, error: { code: -32700, message: 'Parse error' } });
    return Promise.resolve();
  }
  var messages = Array.isArray(msg) ? msg : [msg];
  var isBatch = Array.isArray(msg);
  currentContext = context;
  var h = req.headers || {};
  currentSource = (h['x-cobot-source'] || h['X-Cobot-Source']) === 'panel' ? 'panel' : 'mcp';

  var handleOne = function (m) {
    if (m && m.method === 'ping' && m.id !== undefined) {
      return Promise.resolve({ jsonrpc: '2.0', id: m.id, result: {} });
    }
    if (m && m.method && m.method.indexOf('notifications/') === 0) return Promise.resolve(null);
    return getMcp().handleMcpRequest(m);
  };

  var results = [];
  var p = Promise.resolve();
  messages.forEach(function (m) {
    p = p.then(function () {
      return handleOne(m).then(function (r) { if (r) results.push(r); });
    });
  });
  return p.then(function () {
    if (!results.length) { send(res, 202, null); return; }
    send(res, 200, isBatch ? results : results[0]);
  }, function (err) {
    send(res, 500, { jsonrpc: '2.0', id: messages[0] && messages[0].id, error: { code: -32603, message: 'Internal error', data: String(err && err.message) } });
  });
}

function handleState(context, req, res) {
  var since = queryOf(req.url).since;
  return loadState(context).then(function (state) {
    var t = nowSec();
    advance(state, t); // read-only view: not saved here
    // change token: stored revision + remaining queue length (advancing time shortens the queue)
    var etag = state.rev + '.' + state.segments.length + '.' + state.safety;
    if (since !== undefined && since === etag) {
      send(res, 200, { serverTime: t, rev: etag, unchanged: true });
      return;
    }
    send(res, 200, { serverTime: t, rev: etag, state: state });
  });
}

function handleUrscript(context, req, res) {
  var text = bodyText(req);
  try {
    var asJson = JSON.parse(text);
    if (asJson && typeof asJson.script === 'string') text = asJson.script;
  } catch (e) { /* plain text body */ }
  return withState(context, function (state, t) {
    return executeCommand(state, 'run_urscript', { script: text }, t, 'urscript');
  }).then(function (r) { send(res, 200, r); }, function (e) { send(res, 400, { error: e.message }); });
}

export function handle(context, req, res) {
  var method = String(req.method || 'GET').toUpperCase();
  var route = routeOf(req.url);
  var p;
  try {
    if (method === 'OPTIONS') { send(res, 204, null); return Promise.resolve(); }
    if (route === '/mcp' && method === 'POST') p = handleMcp(context, req, res);
    else if (route === '/mcp') { send(res, 405, { error: 'Use POST for MCP JSON-RPC requests (Streamable HTTP, JSON responses).' }); p = Promise.resolve(); }
    else if (route === '/state' && method === 'GET') p = handleState(context, req, res);
    else if (route === '/urscript' && method === 'POST') p = handleUrscript(context, req, res);
    else if (route === '/healthcheck') {
      p = loadState(context).then(function (s) {
        send(res, 200, { status: 'ok', service: SERVER_INFO.name, version: SERVER_INFO.version, robot: s.appearance.name, rev: s.rev, info: context.info || null });
      });
    } else if (route === '/status' && method === 'GET') {
      p = loadState(context).then(function (s) {
        var t = nowSec(); advance(s, t); send(res, 200, describeStatus(s, t));
      });
    } else if (route === '/' && method === 'GET') {
      send(res, 200, {
        service: 'cobot-sim — 6-DOF collaborative robot arm simulator (UR5e + Robotiq 2F-85 class)',
        mcp: { endpoint: 'POST ./mcp', protocol: 'MCP JSON-RPC 2.0 over HTTP (mimik @mimik/mcp-kit)', tools: Object.keys(COMMANDS) },
        endpoints: ['POST ./mcp', 'GET ./state', 'GET ./status', 'POST ./urscript', 'GET ./healthcheck'],
      });
      p = Promise.resolve();
    } else {
      send(res, 404, { code: 404, message: 'Not Found: ' + method + ' ' + route });
      p = Promise.resolve();
    }
  } catch (e) {
    send(res, 500, { error: e.message });
    p = Promise.resolve();
  }
  return p.then(null, function (e) {
    try { send(res, 500, { error: e && e.message ? e.message : String(e) }); } catch (x) { /* already sent */ }
  });
}
