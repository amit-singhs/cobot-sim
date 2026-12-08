#!/usr/bin/env node
/**
 * Drive the simulated arm with a natural-language agent built on mimik's
 * @mimik/agent-kit — the same library an agent mim uses inside mimOE.
 *
 *   npm install @mimik/agent-kit           (once, at the repo root)
 *   npm start                              (simulator, other terminal)
 *   node examples/agent-kit-agent.js "Pick up the teal cube and put it on the orange one"
 *
 * LLM endpoint (OpenAI-compatible chat completions with streaming + tools):
 *   LLM_ENDPOINT  default http://localhost:8083/mimik-ai/openai/v1/chat/completions  (mimOE AI Foundation)
 *   LLM_API_KEY   default "1234" (mimOE default); for OpenAI use your key
 *   LLM_MODEL     default qwen3-1.7b  (a model with tool calling; larger models plan far better)
 *   COBOT_MCP_URL default http://localhost:8090/api/cobot-sim/v1/mcp
 *
 * agent-kit calls HTTP through mimOE's `context.http.request` API; outside
 * mimOE we pass the compatible client from dev-server/mimoe-context.js.
 */
import { createRequire } from 'node:module';
import { createHttpClient } from '../dev-server/mimoe-context.js';

const require = createRequire(import.meta.url);
let agentKit;
try {
  agentKit = require('@mimik/agent-kit');
} catch (e) {
  console.error('This example needs @mimik/agent-kit. Install it with:  npm install @mimik/agent-kit');
  process.exit(1);
}
const { Agent, AGENT_EVENT } = agentKit;

const prompt = process.argv.slice(2).join(' ') || 'Look at the scene, then pick up the green cube (cube-1) and place it at x=-0.45, y=0.04. Go home when finished.';
const http = createHttpClient();
globalThis.http = http;

const agent = new Agent({
  name: 'Cobot operator',
  instructions: [
    'You control a 6-axis collaborative robot arm with a parallel gripper through tools.',
    'Units are metres and degrees unless a tool says otherwise. The table surface is z = 0.',
    'Always call get_scene before picking. To pick: gripper_open, move_to_position above the object (z + 0.15, orientation "down", motion "joint"),',
    'descend with move_to_position to the object centre height, gripper_close (check object_detected), then move_relative dz 0.15.',
    'To place on another object, lower the TCP to (top_z of the target + half the held object height) and gripper_open.',
    'Motions are queued; you do not need to wait between commands. Report what you did briefly.',
  ].join(' '),
  maxIterations: 12,
  llm: {
    endpoint: process.env.LLM_ENDPOINT || 'http://localhost:8083/mimik-ai/openai/v1/chat/completions',
    apiKey: 'Bearer ' + (process.env.LLM_API_KEY || '1234'),
    model: process.env.LLM_MODEL || 'qwen3-1.7b',
    temperature: 0.1,
    max_tokens: 2048,
  },
  mcpEndpoints: [process.env.COBOT_MCP_URL || 'http://localhost:8090/api/cobot-sim/v1/mcp'],
  httpClient: http,
});

await agent.initialize();
console.log(`> ${prompt}\n`);
const stream = await agent.run(prompt);
for await (const ev of stream) {
  if (ev.type === AGENT_EVENT.CONTENT_DELTA) process.stdout.write(ev.data.content);
  else if (ev.type === AGENT_EVENT.TOOL_CALLS_DETECTED) {
    for (const c of ev.data.toolCalls) console.log(`\n[tool] ${c.function.name} ${c.function.arguments}`);
  } else if (ev.type === AGENT_EVENT.CONVERSATION_COMPLETE) {
    console.log('\n\n[done]');
    break;
  } else if (ev.type === AGENT_EVENT.MAX_ITERATIONS_REACHED) {
    console.log('\n[max iterations reached]');
    break;
  }
}
