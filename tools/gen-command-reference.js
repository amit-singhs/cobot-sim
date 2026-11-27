#!/usr/bin/env node
/**
 * Prints the MCP tool reference (markdown) straight from the command definitions.
 * With --write: regenerates docs/HOW-IT-WORKS.md (docs/how-it-works-intro.md + reference).
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { COMMANDS, createInitialState, executeCommand } from '../core/src/index.js';

const examples = {
  get_robot_status: {},
  movej: { q: [0, -90, 90, -90, -90, 0], units: 'deg' },
  movel: { pose: [-0.45, 0.18, 0.2, 3.1416, 0, 0] },
  move_to_position: { x: -0.45, y: 0.18, z: 0.15, orientation: 'down', motion: 'joint' },
  move_relative: { dz: 0.1 },
  move_joint: { joint: 'base', angle: 30 },
  move_to_named_position: { name: 'home' },
  sleep: { seconds: 1 },
  set_speed_slider: { fraction: 0.5 },
  gripper_close: { force_pct: 40 },
  gripper_move: { width_mm: 40 },
  forward_kinematics: { q: [0, -90, 90, -90, -90, 0], units: 'deg' },
  inverse_kinematics: { pose: [-0.45, 0.18, 0.2, 3.1416, 0, 0] },
  run_urscript: { script: 'movej([0, -1.57, 1.57, -1.57, -1.57, 0], a=1.4, v=1.05)\nrq_close_and_wait()' },
  spawn_object: { x: -0.35, y: -0.25, shape: 'cube', size: 0.04, color: '#d7263d' },
  set_appearance: { accent_color: 'safety_orange', name: 'Cell B' },
  power: { action: 'on' },
};

const groups = [
  ['Robot information', ['get_robot_info', 'get_robot_status', 'get_joint_positions', 'get_tcp_pose']],
  ['Motion', ['movej', 'movel', 'move_to_position', 'move_relative', 'move_joint', 'move_to_named_position', 'stop', 'sleep', 'set_speed_slider']],
  ['Gripper', ['gripper_activate', 'gripper_open', 'gripper_close', 'gripper_move', 'set_gripper_settings']],
  ['Kinematics', ['forward_kinematics', 'inverse_kinematics']],
  ['Programs', ['run_urscript']],
  ['Scene', ['get_scene', 'spawn_object', 'remove_object', 'reset_simulation']],
  ['Safety and power', ['unlock_protective_stop', 'power']],
  ['Appearance', ['set_appearance']],
];

const listed = new Set(groups.flatMap((g) => g[1]));
const missing = Object.keys(COMMANDS).filter((k) => !listed.has(k));
if (missing.length) groups.push(['Other', missing]);

const T = 1000;
let out = '';
for (const [title, names] of groups) {
  out += `### ${title}\n\n`;
  for (const name of names) {
    const c = COMMANDS[name];
    out += `#### \`${name}\`\n\n${c.description}\n\n`;
    const ps = Object.entries(c.params || {});
    if (ps.length) {
      out += '| Parameter | Type | Required | Description |\n|---|---|---|---|\n';
      for (const [k, s] of ps) {
        const type = Array.isArray(s.type) ? s.type.join(' or ') : (s.type === 'array' ? 'number[6]' : s.type) + (s.enum ? ` (${s.enum.map((e) => '`' + e + '`').join(', ')})` : '');
        const req = !s.optional && s.default === undefined ? 'yes' : (s.default !== undefined ? `no (default \`${JSON.stringify(s.default)}\`)` : 'no');
        out += `| \`${k}\` | ${type} | ${req} | ${(s.description || '').replace(/\|/g, '\\|').replace(/\n/g, ' ')} |\n`;
      }
      out += '\n';
    } else {
      out += '_No parameters._\n\n';
    }
    if (examples[name]) {
      const st = createInitialState({ time: T });
      let result;
      try { result = executeCommand(st, name, examples[name], T); } catch (e) { result = { error: e.message }; }
      let txt = JSON.stringify(result, null, 2).replace(/\[\s+([^\[\]{}]*?)\s+\]/g, (m, inner) => '[' + inner.split(/,\s+/).join(', ') + ']');
      const lines = txt.split('\n');
      if (lines.length > 28) txt = lines.slice(0, 26).join('\n') + '\n  …';
      out += `Example arguments:\n\n\`\`\`json\n${JSON.stringify(examples[name])}\n\`\`\`\n\nExample result:\n\n\`\`\`json\n${txt}\n\`\`\`\n\n`;
    }
  }
}
if (process.argv.includes('--write')) {
  const docs = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'docs');
  const intro = fs.readFileSync(path.join(docs, 'how-it-works-intro.md'), 'utf8');
  fs.writeFileSync(path.join(docs, 'HOW-IT-WORKS.md'), intro + out);
  console.log('wrote docs/HOW-IT-WORKS.md');
} else {
  process.stdout.write(out);
}
