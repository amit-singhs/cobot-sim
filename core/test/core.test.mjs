import test from 'node:test';
import assert from 'node:assert/strict';
import {
  createInitialState, executeCommand, sampleAt, planEnd, describeScene, fkTcp,
  inverseKinematics, queueRemaining, COMMANDS, advance,
} from '../src/index.js';

const T0 = 1000;

function settle(state, t) {
  const end = t + queueRemaining(state, t) + 0.001;
  advance(state, end);
  return end;
}

test('IK round-trips random configurations', () => {
  for (let n = 0; n < 500; n++) {
    const q = Array.from({ length: 6 }, () => (Math.random() * 2 - 1) * Math.PI);
    const r = inverseKinematics(fkTcp(q), q);
    assert.ok(r.solutions.length > 0);
    const err = Math.max(...r.solutions[0].map((v, i) => Math.abs(v - q[i])));
    assert.ok(err < 1e-4, 'closest IK solution should equal the input');
  }
});

test('unreachable pose gives a clear reason', () => {
  const state = createInitialState({ time: T0 });
  assert.throws(() => executeCommand(state, 'movel', { pose: [1.5, 0, 0.3, Math.PI, 0, 0] }, T0), /unreachable|out of reach/i);
});

test('movej is queued, timed and reaches its target', () => {
  const state = createInitialState({ time: T0 });
  const r = executeCommand(state, 'movej', { q: [30, -100, 100, -90, -90, 0], units: 'deg' }, T0);
  assert.equal(r.accepted, true);
  assert.ok(r.duration_s > 0.3 && r.duration_s < 3);
  const mid = sampleAt(state, T0 + r.duration_s / 2);
  assert.equal(mid.moving, true);
  const end = sampleAt(state, T0 + r.duration_s + 0.01);
  assert.ok(Math.abs(end.q[0] - 30 * Math.PI / 180) < 1e-6);
  assert.equal(end.moving, false);
});

test('second motion starts after the first one', () => {
  const state = createInitialState({ time: T0 });
  const a = executeCommand(state, 'move_joint', { joint: 'base', angle: 45 }, T0);
  const b = executeCommand(state, 'move_joint', { joint: 'base', angle: -45 }, T0);
  assert.ok(Math.abs(b.starts_in_s - a.duration_s) < 1e-6);
});

test('pick and place moves the cube', () => {
  const state = createInitialState({ time: T0 });
  let t = T0;
  const cube = describeScene(state, t).objects.find(o => o.id === 'cube-1');
  const [x, y, z] = cube.position;
  executeCommand(state, 'gripper_open', {}, t);
  executeCommand(state, 'move_to_position', { x, y, z: z + 0.15, orientation: 'down', yaw_deg: 0, motion: 'joint' }, t);
  executeCommand(state, 'move_to_position', { x, y, z, orientation: 'down', yaw_deg: 0 }, t);
  const close = executeCommand(state, 'gripper_close', {}, t);
  assert.equal(close.object_detected, true);
  assert.equal(close.grasped_object, 'cube-1');
  assert.ok(Math.abs(close.final_width_mm - 50) < 0.5, 'fingers stop on the 50 mm cube');
  executeCommand(state, 'move_relative', { dz: 0.15 }, t);
  executeCommand(state, 'move_to_position', { x: -0.45, y: -0.2, z: 0.2, orientation: 'down', yaw_deg: 0, motion: 'joint' }, t);
  executeCommand(state, 'move_relative', { dz: -0.12 }, t);
  executeCommand(state, 'gripper_open', {}, t);
  executeCommand(state, 'move_relative', { dz: 0.1 }, t);
  assert.equal(planEnd(state).pendingFault, null);
  t = settle(state, t);
  const moved = describeScene(state, t).objects.find(o => o.id === 'cube-1');
  assert.ok(Math.abs(moved.position[0] + 0.45) < 0.002, 'x');
  assert.ok(Math.abs(moved.position[1] + 0.2) < 0.002, 'y');
  assert.ok(Math.abs(moved.position[2] - 0.025) < 0.001, 'cube rests on the table');
  assert.equal(state.safety, 'NORMAL');
});

test('driving into the table triggers a protective stop', () => {
  const state = createInitialState({ time: T0 });
  const r = executeCommand(state, 'move_relative', { dz: -0.5 }, T0);
  assert.match(r.warning, /PROTECTIVE STOP predicted/);
  const end = planEnd(state);
  assert.ok(end.pendingFault && /table/.test(end.pendingFault));
  const t = settle(state, T0);
  assert.equal(state.safety, 'PROTECTIVE_STOP');
  assert.throws(() => executeCommand(state, 'move_relative', { dz: 0.1 }, t), /PROTECTIVE_STOP/);
  executeCommand(state, 'unlock_protective_stop', {}, t);
  executeCommand(state, 'move_relative', { dz: 0.1 }, t);
});

test('URScript program with Robotiq calls runs atomically', () => {
  const state = createInitialState({ time: T0 });
  const prog = [
    'def prog():',
    '  home = [0, d2r(-90), d2r(90), d2r(-90), d2r(-90), 0]',
    '  movej(home, a=1.4, v=1.05)',
    '  rq_activate_and_wait()',
    '  p1 = get_actual_tcp_pose()',
    '  movel(pose_trans(p1, p[0, 0, 0.05, 0, 0, 0]), a=1.2, v=0.25)',
    '  rq_move_and_wait_mm(40)',
    '  sleep(0.5)',
    '  textmsg("done ", 42)',
    'end',
  ].join('\n');
  const r = executeCommand(state, 'run_urscript', { script: prog }, T0);
  assert.equal(r.program_ok, true);
  assert.deepEqual(r.messages, ['done 42']);
  const before = state.segments.length;
  assert.throws(() => executeCommand(state, 'run_urscript', { script: 'movej([0,0,0,0,0,0])\nmovel(p[3,0,0,0,0,0])' }, T0), /aborted/);
  assert.equal(state.segments.length, before, 'failed program must not leave motions queued');
});

test('every command has a description and param specs', () => {
  for (const [name, c] of Object.entries(COMMANDS)) {
    assert.ok(c.description && c.description.length > 20, name);
    assert.equal(typeof c.run, 'function');
  }
});

test('state survives JSON round trip (mimOE storage)', () => {
  const state = createInitialState({ time: T0 });
  executeCommand(state, 'movej', { q: [10, -80, 80, -90, -90, 0], units: 'deg' }, T0);
  executeCommand(state, 'gripper_close', {}, T0);
  const copy = JSON.parse(JSON.stringify(state));
  const a = sampleAt(state, T0 + 0.7), b = sampleAt(copy, T0 + 0.7);
  assert.deepEqual(a.q, b.q);
});
