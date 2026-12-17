/**
 * Talks to the cobot-sim mim: polls GET /state and calls MCP tools.
 * Works the same against the local runtime and a mim running on mimOE.
 */
export class SimLink {
  constructor(base) {
    this.base = base.replace(/\/$/, '');
    this.state = null;
    this.rev = null;
    this.offset = 0;      // serverTime - localTime (seconds)
    this.bestRtt = Infinity;
    this.online = false;
    this.listeners = [];
    this.id = 1;
  }

  onChange(fn) { this.listeners.push(fn); }

  now() { return Date.now() / 1000 + this.offset; }

  async poll() {
    const sent = Date.now();
    try {
      const url = this.base + '/state' + (this.rev !== null ? '?since=' + this.rev : '');
      const resp = await fetch(url, { cache: 'no-store' });
      const recv = Date.now();
      const data = await resp.json();
      const rtt = (recv - sent) / 1000;
      const est = data.serverTime - (sent + recv) / 2000;
      // keep the estimate from the fastest round trips (most accurate)
      if (rtt <= this.bestRtt * 1.5 || !this.online) {
        this.offset = this.online ? this.offset * 0.7 + est * 0.3 : est;
        this.bestRtt = Math.min(this.bestRtt, rtt);
      }
      const wasOnline = this.online;
      this.online = true;
      if (!data.unchanged) {
        this.state = data.state;
        this.rev = data.rev;
        this.listeners.forEach((fn) => fn(this.state));
      } else if (!wasOnline) {
        this.listeners.forEach((fn) => fn(this.state));
      }
    } catch (e) {
      if (this.online) { this.online = false; this.listeners.forEach((fn) => fn(this.state)); }
      this.online = false;
    }
  }

  start(intervalMs = 120) {
    const loop = async () => {
      await this.poll();
      setTimeout(loop, this.online ? intervalMs : 1000);
    };
    loop();
  }

  /** Read-only MCP endpoint (same tools a monitoring agent gets). */
  async observe(name, args = {}) {
    const resp = await fetch(this.base + '/observe/mcp', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ jsonrpc: '2.0', id: this.id++, method: 'tools/call', params: { name, arguments: args } }),
    });
    const msg = await resp.json();
    if (msg.error) throw new Error(msg.error.message);
    const text = msg.result.content.map((c) => c.text).join('\n');
    if (msg.result.isError) throw new Error(text.replace(/^Error:\s*/, ''));
    return JSON.parse(text);
  }

  /** Simulator-only wear control (scenario 2). No body = read; body = set/ramp/reset. */
  async wear(body) {
    const resp = await fetch(this.base + '/sim/wear', body ? {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    } : { cache: 'no-store' });
    const data = await resp.json();
    if (!resp.ok) throw new Error(data.error || ('HTTP ' + resp.status));
    return data;
  }

  /** Call an MCP tool; resolves to the parsed result, rejects with the tool's error text. */
  async tool(name, args = {}) {
    const resp = await fetch(this.base + '/mcp', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'x-cobot-source': 'panel' },
      body: JSON.stringify({ jsonrpc: '2.0', id: this.id++, method: 'tools/call', params: { name, arguments: args } }),
    });
    const msg = await resp.json();
    if (msg.error) throw new Error(msg.error.message);
    const text = msg.result.content.map((c) => c.text).join('\n');
    if (msg.result.isError) throw new Error(text.replace(/^Error:\s*/, ''));
    this.rev = null; // force a full refresh on next poll
    this.poll();
    try { return JSON.parse(text); } catch (e) { return text; }
  }
}
