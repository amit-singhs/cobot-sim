/**
 * The task-skills MCP server, built with mimik's @mimik/mcp-kit.
 * A small set of high-level tools that a small local LLM can use reliably.
 */
import { McpServer } from '@mimik/mcp-kit';

export const SERVER_INFO = { name: 'task-skills', version: '1.0.0' };

const S = (type, description, extra) => Object.assign({ type, description }, extra || {});
const OBJ = 'Object name as a person would say it: "gray cylinder", "orange cube", "the big cube", "cube-1", or "it".';
const DEST = 'Where to put it: an object to put it on ("orange cube"), a place ("left", "front right", "center", "back"), relative ("left of the teal cube", "next to cylinder-1"), "where it was", or coordinates "x=-40 y=10" (cm).';

/** Tool catalogue: name → { description, schema, call(skills, args) } */
export const TOOLS = {
  do_task: {
    description: 'Do a robot task described in plain English, e.g. "pick the gray cylinder and place it on the orange cube", "stack cube-1 on cube-2", "swap the two cubes", "move the cylinder 10 cm left", "wave". Pass the user\'s request as it is. Use this when unsure which tool fits.',
    schema: { request: S('string', 'The user\'s request in plain English.') },
    required: ['request'],
    call: (k, a) => k.doTask(a.request),
  },
  gesture_pick_place: {
    description: 'Gesture trigger (pinch or "grip"): pick the object up from wherever it is now and put it down at a new spot close by. ' +
      'Safe to call repeatedly: each call re-reads the object position, picks a fresh nearby spot and stays inside the demo area. ' +
      'If a move is already running the call returns "Busy" at once and does nothing.',
    schema: { object: S('string', 'Optional. Which object to move; defaults to the only object on the table (the green cube).') },
    required: [],
    call: (k, a) => k.skills.gesturePickPlace(a.object),
  },
  look: {
    description: 'See what is on the table: every object with its name, colour, size and position, and what the gripper holds. Call this before acting if you are not sure what is there.',
    schema: {}, required: [],
    call: (k) => k.skills.look(),
  },
  pick: {
    description: 'Pick up one object and hold it (moves anything stacked on it out of the way first).',
    schema: { object: S('string', OBJ) }, required: ['object'],
    call: (k, a) => k.skills.pick(a.object),
  },
  place: {
    description: 'Put down the object the gripper is holding.',
    schema: { destination: S('string', DEST), x_cm: S('number', 'Optional exact X in cm (with y_cm).'), y_cm: S('number', 'Optional exact Y in cm (with x_cm).') },
    required: [],
    call: (k, a) => k.skills.place(a.destination, a.x_cm, a.y_cm),
  },
  move_object: {
    description: 'Pick an object and put it somewhere else in one go. Give a destination, OR a direction + distance to slide it (e.g. direction "left", distance_cm 10).',
    schema: {
      object: S('string', OBJ),
      destination: S('string', DEST),
      direction: S('string', 'Instead of destination: left, right, front or back.', { enum: ['left', 'right', 'front', 'back'] }),
      distance_cm: S('number', 'Distance for direction moves (default 10).'),
      x_cm: S('number', 'Optional exact X in cm.'), y_cm: S('number', 'Optional exact Y in cm.'),
    },
    required: ['object'],
    call: (k, a) => (a.direction ? k.skills.shiftObject(a.object, a.direction, a.distance_cm) : k.skills.moveObject(a.object, a.destination, a.x_cm, a.y_cm)),
  },
  stack: {
    description: 'Stack objects into a tower. objects is listed bottom to top ("orange cube, teal cube"); the first one stays as the base unless base is given.',
    schema: { objects: S('string', 'Comma-separated objects, bottom to top.'), base: S('string', 'Optional object to build the tower on.') },
    required: ['objects'],
    call: (k, a) => k.skills.stack(a.objects, a.base),
  },
  swap: {
    description: 'Swap the places of two objects.',
    schema: { object_a: S('string', OBJ), object_b: S('string', OBJ) }, required: ['object_a', 'object_b'],
    call: (k, a) => k.skills.swap(a.object_a, a.object_b),
  },
  rotate_object: {
    description: 'Turn an object in place about the vertical axis.',
    schema: { object: S('string', OBJ), degrees: S('number', 'Rotation in degrees; positive = counter-clockwise seen from above.') },
    required: ['object', 'degrees'],
    call: (k, a) => k.skills.rotateObject(a.object, a.degrees),
  },
  arrange: {
    description: 'Line objects up in a row (left to right) or a column (front to back).',
    schema: {
      objects: S('string', 'Comma-separated objects, or "all" (default).'),
      pattern: S('string', 'row or column (default row).', { enum: ['row', 'column'] }),
      location: S('string', 'Where to build it: center (default), back, front, left, right…'),
      spacing_cm: S('number', 'Optional distance between object centres.'),
    },
    required: [],
    call: (k, a) => k.skills.arrange(a.objects, a.pattern, a.location, a.spacing_cm),
  },
  move_arm: {
    description: 'Move the arm without picking anything: to "home", above an object or a place, or by a distance in a direction (up, down, left, right, front, back).',
    schema: {
      to: S('string', '"home", an object ("orange cube") or a place ("left", "center").'),
      direction: S('string', 'up, down, left, right, front or back.', { enum: ['up', 'down', 'left', 'right', 'front', 'back'] }),
      distance_cm: S('number', 'Distance for direction moves (default 10).'),
    },
    required: [],
    call: (k, a) => k.skills.moveArm(a.to, a.direction, a.distance_cm),
  },
  gripper: {
    description: 'Open or close the gripper. Opening while holding something releases it.',
    schema: { action: S('string', 'open or close', { enum: ['open', 'close'] }) }, required: ['action'],
    call: (k, a) => k.skills.gripper(a.action),
  },
  gesture: {
    description: 'Expressive moves: wave (hello), nod (yes), shake (no), point (at an object), present (hold toward the viewer).',
    schema: { name: S('string', 'wave, nod, shake, point or present', { enum: ['wave', 'nod', 'shake', 'point', 'present'] }), object: S('string', 'Object to point at (for point).') },
    required: ['name'],
    call: (k, a) => k.skills.gesture(a.name, a.object),
  },
  status: {
    description: 'Is the robot busy, what is it doing, what is it holding, and how did the last task end.',
    schema: {}, required: [],
    call: (k) => k.skills.status(),
  },
  stop: {
    description: 'Stop immediately: cancels the running task and halts the arm. Always allowed.',
    schema: {}, required: [],
    call: (k) => k.skills.stop(),
  },
  recover: {
    description: 'After a protective stop or power-off: clear it, back off upward and go home.',
    schema: {}, required: [],
    call: (k) => k.skills.recover(),
  },
  // setup tools (for robots that cannot see objects)
  set_object: {
    setup: true,
    description: 'Setup: tell task-skills where an object is (needed for real arms without a camera).',
    schema: {
      id: S('string', 'Object id, e.g. "cube-1".'), shape: S('string', 'cube or cylinder', { enum: ['cube', 'cylinder'] }),
      size_cm: S('number', 'Width (cube edge or cylinder diameter) in cm.'), height_cm: S('number', 'Height in cm (default = size).'),
      x_cm: S('number', 'X in cm (robot base frame).'), y_cm: S('number', 'Y in cm.'), yaw_deg: S('number', 'Rotation about vertical.'),
      color: S('string', 'Hex colour like "#ff6a13".'),
    },
    required: ['id', 'size_cm', 'x_cm', 'y_cm'],
    call: (k, a) => k.skills.setObject(a),
  },
  reset_memory: {
    setup: true,
    description: 'Setup: reset the remembered object positions to the workcell configuration.',
    schema: {}, required: [],
    call: (k) => k.skills.resetMemory(),
  },
};

export const TOOLSETS = {
  minimal: ['gesture_pick_place', 'do_task', 'look', 'status', 'stop', 'recover'],
  standard: Object.keys(TOOLS).filter((n) => !TOOLS[n].setup),
  full: Object.keys(TOOLS),
};

function format(result) {
  if (!result) return 'Done.';
  const lines = [result.summary || 'Done.'];
  const rest = Object.assign({}, result);
  delete rest.summary;
  delete rest.ok;
  if (Object.keys(rest).length) lines.push(JSON.stringify(rest, null, 1));
  return lines.join('\n');
}

/** @param kit { skills, doTask } */
export function createMcpServer(getKit, toolset) {
  const names = TOOLSETS[toolset] || TOOLSETS.standard;
  const server = new McpServer(SERVER_INFO);
  names.forEach((name) => {
    const t = TOOLS[name];
    const schema = { type: 'object', properties: t.schema, required: t.required };
    server.tool(name, t.description, schema, (args) => getKit()
      .then((kit) => t.call(kit, args || {}))
      .then((r) => ({ content: [{ type: 'text', text: format(r) }] }),
        (e) => ({ content: [{ type: 'text', text: (/^Busy/.test(e.message) ? '' : 'Failed: ') + e.message + (e.steps && e.steps.length ? '\nSteps completed: ' + e.steps.join(' → ') : '') }], isError: true })));
  });
  return server;
}
