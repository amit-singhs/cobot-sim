/**
 * Minimal MCP (JSON-RPC over HTTP POST) client used to talk to the robot's MCP server.
 * Works with Node's fetch and with mimOE's context.http.request.
 */

export class McpClient {
  /**
   * @param url   robot MCP endpoint, e.g. http://localhost:8090/api/cobot-sim/v1/mcp
   * @param http  optional mimOE-style http client ({ request({url,type,headers,data,success,error}) })
   */
  constructor(url, http, token) {
    this.url = url;
    this.http = http;
    this.token = token || '';
    this.id = 1;
  }

  post(body) {
    const headers = { 'Content-Type': 'application/json', Accept: 'application/json' };
    if (this.token) headers.Authorization = 'Bearer ' + this.token;
    if (typeof fetch === 'function' && !this.http) {
      return fetch(this.url, { method: 'POST', headers, body: JSON.stringify(body) }).then((r) => r.text());
    }
    const http = this.http;
    return new Promise((resolve, reject) => {
      http.request({
        url: this.url, type: 'POST', headers, data: JSON.stringify(body),
        success: (res) => resolve(typeof res === 'string' ? res : (res && res.data !== undefined ? res.data : res)),
        error: (err) => reject(new Error('Robot MCP server not reachable at ' + this.url + ': ' + (err && (err.message || err.content) || err))),
      });
    });
  }

  async rpc(method, params) {
    let text;
    try {
      text = await this.post({ jsonrpc: '2.0', id: this.id++, method, params });
    } catch (e) {
      throw new Error('Robot MCP server not reachable at ' + this.url + ' (' + e.message + ')');
    }
    const msg = typeof text === 'string' ? JSON.parse(text) : text;
    if (msg.error) throw new Error(msg.error.message + (msg.error.data ? ': ' + msg.error.data : ''));
    return msg.result;
  }

  /** Call a tool; returns parsed JSON (or text). Throws Error(text) when the tool reports an error. */
  async call(name, args) {
    const res = await this.rpc('tools/call', { name, arguments: args || {} });
    const text = (res.content || []).map((c) => c.text || '').join('\n');
    if (res.isError) throw new Error(text.replace(/^Error:\s*/, ''));
    try { return JSON.parse(text); } catch (e) { return text; }
  }

  async listTools() {
    const res = await this.rpc('tools/list', {});
    return res.tools || [];
  }
}
