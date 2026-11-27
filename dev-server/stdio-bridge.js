#!/usr/bin/env node
/**
 * MCP stdio <-> HTTP bridge.
 *
 * Desktop MCP clients that only launch local "command" servers (stdio
 * transport) can use this to talk to the cobot-sim MCP endpoint, whether it is
 * running locally or as a mim on mimOE.
 *
 *   node dev-server/stdio-bridge.js --url http://localhost:8090/api/cobot-sim/v1/mcp
 *   node dev-server/stdio-bridge.js --url http://192.168.1.20:8083/api/cobot-sim/v1/mcp --token <key>
 *
 * Messages are newline-delimited JSON-RPC (MCP stdio transport). Logs go to stderr.
 */
import readline from 'node:readline';

const args = process.argv.slice(2);
const get = (k, d) => { const i = args.indexOf('--' + k); return i >= 0 && args[i + 1] ? args[i + 1] : d; };
const URL_ = get('url', process.env.COBOT_MCP_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp');
const TOKEN = get('token', process.env.COBOT_MCP_TOKEN || '');

const rl = readline.createInterface({ input: process.stdin, terminal: false });
let chain = Promise.resolve();

function write(obj) { process.stdout.write(JSON.stringify(obj) + '\n'); }

rl.on('line', (line) => {
  const text = line.trim();
  if (!text) return;
  chain = chain.then(async () => {
    let msg;
    try { msg = JSON.parse(text); } catch (e) {
      write({ jsonrpc: '2.0', id: null, error: { code: -32700, message: 'Parse error' } });
      return;
    }
    try {
      const resp = await fetch(URL_, {
        method: 'POST',
        headers: Object.assign({ 'Content-Type': 'application/json', Accept: 'application/json, text/event-stream' }, TOKEN ? { Authorization: 'Bearer ' + TOKEN } : {}),
        body: text,
      });
      const body = await resp.text();
      if (!body) return; // notification acknowledged (202)
      write(JSON.parse(body));
    } catch (e) {
      process.stderr.write(`[cobot-sim bridge] ${e.message} (is the simulator running at ${URL_}?)\n`);
      if (msg && msg.id !== undefined) {
        write({ jsonrpc: '2.0', id: msg.id, error: { code: -32000, message: 'cobot-sim not reachable at ' + URL_ + ': ' + e.message } });
      }
    }
  });
});

rl.on('close', () => { chain.then(() => process.exit(0)); });
process.stderr.write(`[cobot-sim bridge] forwarding MCP stdio to ${URL_}\n`);
