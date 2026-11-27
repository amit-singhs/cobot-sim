#!/usr/bin/env node
/**
 * Development mode: runs the local runtime (API + MCP on :8090) and the Vite
 * dev server for the viewer with hot reload (http://localhost:5173).
 */
import { spawn } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const extra = process.argv.slice(2);
const procs = [
  spawn(process.execPath, [path.join(root, 'dev-server/server.js'), ...extra], { stdio: 'inherit', cwd: root }),
  spawn(process.platform === 'win32' ? 'npx.cmd' : 'npx', ['vite', '--open'], { stdio: 'inherit', cwd: path.join(root, 'viewer'), shell: process.platform === 'win32' }),
];
const stop = () => { procs.forEach((p) => p.kill()); process.exit(0); };
process.on('SIGINT', stop);
process.on('SIGTERM', stop);
procs.forEach((p) => p.on('exit', (code) => { if (code) stop(); }));
