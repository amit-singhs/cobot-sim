/**
 * Command layer: every action the simulated robot understands, described once
 * and shared by the MCP server (each command becomes an MCP tool), the URScript
 * interpreter and the viewer's control panel.
 *
 * Each command: { description, params: {name: spec}, mutates, run(state, args, t) }
 * Param spec: { type: 'number'|'string'|'boolean'|'array', items?, enum?, optional?, default?, description }
 */
import {
  DEG, round, roundArr, toDeg, toRad, rotZ, rotX, mMul, mT, mCol,
  poseToT, tToPose, rpyToMat, matToRpy, tCompose, matToRotvec,
} from './math.js';
import { ROBOT_MODEL } from './model.js';
import { fkTcp, inverseKinematics } from './kinematics.js';
import {
  planMoveJ, planMoveL, planWait, planGripper, planEnd, haltNow, setPower,
  unlockProtectiveStop, spawnObject, removeObject, describeStatus, describeScene,
  createInitialState, pushLog, advance, resolveColor, COLOR_PRESETS, BODY_PRESETS,
  gripperPosition255, gripperSpeed, gripperForce,
} from './robot.js';
import { runUrscript } from './urscript.js';
import { jointTelemetry, jointIndexOf } from './telemetry.js';

var M = ROBOT_MODEL;
var JOINT_NAMES = ['base', 'shoulder', 'elbow', 'wrist1', 'wrist2', 'wrist3'];

/* --------------------------------------------------------------- helpers */

function num(v, name) {
  if (typeof v === 'string' && v.trim() !== '' && !isNaN(Number(v))) v = Number(v);
  if (typeof v !== 'number' || !isFinite(v)) throw new Error('Parameter "' + name + '" must be a number.');
  return v;
}

function numArray(v, n, name) {
  if (typeof v === 'string') {
    try { v = JSON.parse(v); } catch (e) { throw new Error('Parameter "' + name + '" must be an array of ' + n + ' numbers.'); }
  }
  if (!v || v.length !== n) throw new Error('Parameter "' + name + '" must be an array of exactly ' + n + ' numbers.');
  var out = [];
  for (var i = 0; i < n; i++) out.push(num(v[i], name + '[' + i + ']'));
  return out;
}

function opt(args, key, def) {
  return args[key] === undefined || args[key] === null ? def : args[key];
}

/** R for a tool pointing straight down, rotated about world Z by yaw. Fingers close along R*y. */
export function downOrientation(yaw) {
  return mMul(rotZ(yaw), rotX(Math.PI));
}

/** Yaw of the tool's x axis projected on the table plane. */
function toolYaw(R) {
  var x = mCol(R, 0);
  return Math.atan2(x[1], x[0]);
}

/** Parse a 6-element pose with the chosen orientation format into a transform. */
export function parsePose(pose, format) {
  var p = numArray(pose, 6, 'pose');
  var f = format || 'rotvec';
  if (f === 'rpy_deg') {
    return { R: rpyToMat(p[3] * DEG, p[4] * DEG, p[5] * DEG), p: [p[0], p[1], p[2]] };
  }
  if (f === 'rpy_rad') {
    return { R: rpyToMat(p[3], p[4], p[5]), p: [p[0], p[1], p[2]] };
  }
  return poseToT(p);
}

function jointsFromArgs(args, key) {
  var q = numArray(args[key], 6, key);
  return (opt(args, 'units', 'rad') === 'deg') ? toRad(q) : q;
}

function jointIndex(j) {
  if (typeof j === 'number') {
    if (j >= 0 && j <= 5 && Math.floor(j) === j) return j;
  } else if (typeof j === 'string') {
    var s = j.toLowerCase().replace(/[\s_-]/g, '');
    for (var i = 0; i < 6; i++) if (JOINT_NAMES[i] === s) return i;
    if (/^[0-5]$/.test(s)) return Number(s);
  }
  throw new Error('joint must be 0-5 or one of ' + JOINT_NAMES.join(', '));
}

function tcpSummary(q) {
  var T = fkTcp(q);
  return { pose: roundArr(tToPose(T), 4), rpy_deg: roundArr(toDeg(matToRpy(T.R)), 2) };
}

function moveToTransform(state, T, args, t, motion) {
  var mv = motion || opt(args, 'motion', 'linear');
  var o = { a: opt(args, 'a', undefined), v: opt(args, 'v', undefined), t: opt(args, 't', undefined) };
  if (opt(args, 'speed', undefined) !== undefined) {
    var sp = num(args.speed, 'speed');
    if (mv === 'joint') o.v = sp; else o.v = sp;
  }
  if (mv === 'joint') {
    var end = planEnd(state);
    var ik = inverseKinematics(T, end.q);
    if (!ik.solutions.length) throw new Error('Pose unreachable: ' + ik.reason);
    return planMoveJ(state, ik.solutions[0], o, t);
  }
  return planMoveL(state, T, o, t);
}

/* ------------------------------------------------------- common schemas */

var P_A = { type: 'number', optional: true, description: 'Acceleration (movej: rad/s², default 1.4; movel: m/s², default 1.2).' };
var P_V_J = { type: 'number', optional: true, description: 'Joint speed in rad/s (default 1.05, max 3.14).' };
var P_V_L = { type: 'number', optional: true, description: 'TCP speed in m/s (default 0.25, max 1.0).' };
var P_T = { type: 'number', optional: true, description: 'Optional move duration in seconds; overrides a and v (like URScript t=).' };
var P_ORIENT_FMT = {
  type: 'string', enum: ['rotvec', 'rpy_deg', 'rpy_rad'], optional: true, default: 'rotvec',
  description: 'How to read pose[3..5]: "rotvec" = UR rotation vector [rx,ry,rz] in rad (native UR format), "rpy_deg"/"rpy_rad" = roll, pitch, yaw (R = Rz(yaw)·Ry(pitch)·Rx(roll)).',
};

/* ============================================================== commands */

export var COMMANDS = {
  get_robot_info: {
    description: 'Describe the robot: model, 6 degrees of freedom, joint names and limits, DH parameters, reach, payload, gripper specs, coordinate conventions and named positions. Call this first to learn how to command the arm.',
    params: {},
    run: function () {
      return {
        model: M.name,
        style: M.manufacturerStyle,
        degrees_of_freedom: 6,
        joints: M.joints.map(function (j) {
          return {
            index: j.index, name: j.name, ur_name: j.urName, type: 'revolute',
            limit_deg: [round(j.min / DEG), round(j.max / DEG)],
            max_speed_deg_s: round(j.maxSpeed / DEG), max_accel_deg_s2: round(j.maxAccel / DEG),
          };
        }),
        dh_parameters: M.dh,
        reach_m: M.reach,
        payload_kg: M.payloadKg,
        repeatability_mm: M.repeatabilityMm,
        tcp_offset_from_flange_m: M.tcpOffset,
        gripper: {
          model: M.gripper.model,
          stroke_mm: M.gripper.strokeM * 1000,
          speed_mm_s: [M.gripper.minSpeed * 1000, M.gripper.maxSpeed * 1000],
          force_n: [M.gripper.minForceN, M.gripper.maxForceN],
          position_register: '0 = fully open (85 mm), 255 = fully closed (0 mm)',
        },
        conventions: {
          units: 'metres, radians (degrees where a parameter says so), seconds',
          base_frame: 'Origin at the centre of the robot base on the table top. Z points up. The table surface is z = 0.',
          tcp_pose: '[x, y, z, rx, ry, rz] where rx,ry,rz is a rotation vector (axis·angle) exactly like a real UR controller.',
          tool_frame: 'Tool Z points out of the gripper (approach direction). The fingers open/close along tool Y.',
          tool_down: 'A tool pointing straight down has rotation vector [π, 0, 0] (≈[3.1416, 0, 0]) when yaw is 0.',
          motion_queue: 'Motion commands are queued and executed in order (like a URScript program). They return immediately with starts_in_s and duration_s. Use get_robot_status to see progress.',
        },
        named_positions_deg: M.namedPositions,
      };
    },
  },

  get_robot_status: {
    description: 'Current robot state: mode (IDLE/RUNNING/POWER_OFF), safety status (NORMAL/PROTECTIVE_STOP), whether it is moving, queued moves and time until idle, joint angles, TCP pose and gripper state (width, object detected, held object).',
    params: {},
    run: function (state, args, t) { return describeStatus(state, t); },
  },

  get_joint_positions: {
    description: 'Actual joint angles (URScript get_actual_joint_positions). Order: base, shoulder, elbow, wrist1, wrist2, wrist3.',
    params: { units: { type: 'string', enum: ['rad', 'deg'], optional: true, default: 'rad', description: 'Units of the returned angles.' } },
    run: function (state, args, t) {
      var s = describeStatus(state, t);
      return opt(args, 'units', 'rad') === 'deg'
        ? { joints_deg: s.joints_deg, names: JOINT_NAMES }
        : { joints_rad: s.joints_rad, names: JOINT_NAMES };
    },
  },

  get_tcp_pose: {
    description: 'Actual TCP pose (URScript get_actual_tcp_pose): [x, y, z, rx, ry, rz] in metres + rotation vector, plus the same orientation as roll/pitch/yaw in degrees.',
    params: {},
    run: function (state, args, t) {
      var s = describeStatus(state, t);
      return { tcp_pose: s.tcp_pose, rpy_deg: s.tcp_rpy_deg, frame: 'base' };
    },
  },

  get_joint_telemetry: {
    description: 'Motor telemetry per joint, like a real UR controller reports over RTDE: actual and target (expected) current in A, torque in Nm, temperature in °C, plus angle and speed. A healthy joint draws about its target current; a gap that keeps growing means extra friction (wear). Read-only. Optionally pass one joint.',
    params: {
      joint: { type: 'string', optional: true, description: 'Only this joint: base, shoulder, elbow, wrist1, wrist2, wrist3 (or 0-5). Leave out for all six.' },
    },
    run: function (state, args, t) {
      var all = jointTelemetry(state, t);
      if (args.joint === undefined || args.joint === null || args.joint === '') return all;
      var i = jointIndexOf(args.joint);
      all.joints = [all.joints[i]];
      return all;
    },
  },

  movej: {
    mutates: true,
    description: 'Joint-space move (URScript movej). Give either q (6 joint angles) or pose (TCP target, solved with inverse kinematics near the current configuration). All joints start and stop together. Queued after any running motion.',
    params: {
      q: { type: 'array', items: 'number', optional: true, description: 'Target joint angles [base, shoulder, elbow, wrist1, wrist2, wrist3].' },
      pose: { type: 'array', items: 'number', optional: true, description: 'Alternative to q: TCP target [x, y, z, rx, ry, rz] (metres + orientation, see orientation_format).' },
      units: { type: 'string', enum: ['rad', 'deg'], optional: true, default: 'rad', description: 'Units of q.' },
      orientation_format: P_ORIENT_FMT,
      a: P_A, v: P_V_J, t: P_T,
    },
    run: function (state, args, t) {
      var o = { a: opt(args, 'a', undefined), v: opt(args, 'v', undefined), t: opt(args, 't', undefined) };
      if (args.q !== undefined && args.q !== null) return planMoveJ(state, jointsFromArgs(args, 'q'), o, t);
      if (args.pose !== undefined && args.pose !== null) {
        var T = parsePose(args.pose, opt(args, 'orientation_format', 'rotvec'));
        var ik = inverseKinematics(T, planEnd(state).q);
        if (!ik.solutions.length) throw new Error('Pose unreachable: ' + ik.reason);
        return planMoveJ(state, ik.solutions[0], o, t);
      }
      throw new Error('movej needs either q or pose.');
    },
  },

  movel: {
    mutates: true,
    description: 'Linear move in tool space (URScript movel): the TCP travels in a straight line to the target pose while orientation is interpolated. Use for precise approach/retreat (e.g. descending onto an object). Fails with an explanation if the line leaves the workspace or crosses a singularity.',
    params: {
      pose: { type: 'array', items: 'number', description: 'TCP target [x, y, z, rx, ry, rz] in the base frame.' },
      orientation_format: P_ORIENT_FMT,
      a: P_A, v: P_V_L, t: P_T,
    },
    run: function (state, args, t) {
      var T = parsePose(args.pose, opt(args, 'orientation_format', 'rotvec'));
      return planMoveL(state, T, { a: opt(args, 'a', undefined), v: opt(args, 'v', undefined), t: opt(args, 't', undefined) }, t);
    },
  },

  move_to_position: {
    mutates: true,
    description: 'Convenience move: put the TCP at (x, y, z) in metres. orientation "keep" keeps the current tool orientation; "down" points the gripper straight down (best for picking from the table), optionally rotated by yaw_deg about vertical. motion "linear" (movel) or "joint" (movej).',
    params: {
      x: { type: 'number', description: 'Target X in metres (base frame).' },
      y: { type: 'number', description: 'Target Y in metres (base frame).' },
      z: { type: 'number', description: 'Target Z in metres above the table.' },
      orientation: { type: 'string', enum: ['keep', 'down'], optional: true, default: 'keep', description: 'Tool orientation at the target.' },
      yaw_deg: { type: 'number', optional: true, description: 'Gripper rotation about vertical when orientation is "down" (fingers close along the rotated Y axis). Default: keep current yaw.' },
      motion: { type: 'string', enum: ['linear', 'joint'], optional: true, default: 'linear', description: 'linear = straight line (movel), joint = joint-space (movej).' },
      speed: { type: 'number', optional: true, description: 'Speed: m/s for linear (default 0.25), rad/s for joint (default 1.05).' },
    },
    run: function (state, args, t) {
      var end = planEnd(state);
      var Tc = fkTcp(end.q);
      var R = Tc.R;
      if (opt(args, 'orientation', 'keep') === 'down') {
        var yaw = args.yaw_deg !== undefined && args.yaw_deg !== null ? num(args.yaw_deg, 'yaw_deg') * DEG : null;
        if (yaw === null) {
          // keep current yaw if the tool is roughly vertical, else 0
          yaw = Math.abs(R[2][2]) > 0.5 ? toolYaw(R) : 0;
        }
        R = downOrientation(yaw);
      }
      var T = { R: R, p: [num(args.x, 'x'), num(args.y, 'y'), num(args.z, 'z')] };
      return moveToTransform(state, T, args, t, opt(args, 'motion', 'linear'));
    },
  },

  move_relative: {
    mutates: true,
    description: 'Move the TCP relative to where it will be after queued motions. Offsets in metres (dx, dy, dz) and degrees (drx, dry, drz), expressed in the base frame or the tool frame (tool Z = approach direction, so dz>0 in tool frame moves "forward" into the gripper direction).',
    params: {
      dx: { type: 'number', optional: true, default: 0, description: 'Offset along X in metres.' },
      dy: { type: 'number', optional: true, default: 0, description: 'Offset along Y in metres.' },
      dz: { type: 'number', optional: true, default: 0, description: 'Offset along Z in metres.' },
      drx: { type: 'number', optional: true, default: 0, description: 'Rotation about X in degrees.' },
      dry: { type: 'number', optional: true, default: 0, description: 'Rotation about Y in degrees.' },
      drz: { type: 'number', optional: true, default: 0, description: 'Rotation about Z in degrees.' },
      frame: { type: 'string', enum: ['base', 'tool'], optional: true, default: 'base', description: 'Frame the offsets are expressed in.' },
      motion: { type: 'string', enum: ['linear', 'joint'], optional: true, default: 'linear', description: 'linear (movel) or joint (movej).' },
      speed: { type: 'number', optional: true, description: 'm/s for linear, rad/s for joint.' },
    },
    run: function (state, args, t) {
      var end = planEnd(state);
      var Tc = fkTcp(end.q);
      var d = [num(opt(args, 'dx', 0), 'dx'), num(opt(args, 'dy', 0), 'dy'), num(opt(args, 'dz', 0), 'dz')];
      var dR = rpyToMat(num(opt(args, 'drx', 0), 'drx') * DEG, num(opt(args, 'dry', 0), 'dry') * DEG, num(opt(args, 'drz', 0), 'drz') * DEG);
      var T;
      if (opt(args, 'frame', 'base') === 'tool') {
        T = tCompose(Tc, { R: dR, p: d });
      } else {
        T = { R: mMul(dR, Tc.R), p: [Tc.p[0] + d[0], Tc.p[1] + d[1], Tc.p[2] + d[2]] };
      }
      return moveToTransform(state, T, args, t, opt(args, 'motion', 'linear'));
    },
  },

  move_joint: {
    mutates: true,
    description: 'Rotate a single joint (others stay put). joint is 0-5 or base/shoulder/elbow/wrist1/wrist2/wrist3. angle is absolute, or a delta when relative=true.',
    params: {
      joint: { type: ['string', 'integer'], description: 'Joint index 0-5 or name (base, shoulder, elbow, wrist1, wrist2, wrist3).' },
      angle: { type: 'number', description: 'Target angle (or delta if relative).' },
      relative: { type: 'boolean', optional: true, default: false, description: 'Treat angle as an offset from the current angle.' },
      units: { type: 'string', enum: ['deg', 'rad'], optional: true, default: 'deg', description: 'Units of angle.' },
      v: P_V_J, a: P_A,
    },
    run: function (state, args, t) {
      var j = jointIndex(typeof args.joint === 'number' ? args.joint : String(args.joint));
      var ang = num(args.angle, 'angle');
      if (opt(args, 'units', 'deg') === 'deg') ang *= DEG;
      var q = planEnd(state).q.slice();
      q[j] = opt(args, 'relative', false) ? q[j] + ang : ang;
      return planMoveJ(state, q, { a: opt(args, 'a', undefined), v: opt(args, 'v', undefined) }, t);
    },
  },

  move_to_named_position: {
    mutates: true,
    description: 'Joint move to a stored position: home (tool down, ready), zero (all joints 0, arm stretched horizontally), upright (arm pointing straight up), pick_ready, transport.',
    params: {
      name: { type: 'string', enum: Object.keys(M.namedPositions), description: 'Named position.' },
      v: P_V_J, a: P_A,
    },
    run: function (state, args, t) {
      var qd = M.namedPositions[args.name];
      if (!qd) throw new Error('Unknown position "' + args.name + '". Options: ' + Object.keys(M.namedPositions).join(', '));
      return planMoveJ(state, toRad(qd), { a: opt(args, 'a', undefined), v: opt(args, 'v', undefined) }, t);
    },
  },

  stop: {
    mutates: true,
    description: 'Stop immediately (URScript stopj/stopl): the arm halts where it is and all queued moves are cancelled.',
    params: {},
    run: function (state, args, t) {
      var n = haltNow(state, t);
      return { stopped: true, cancelled_moves: n, joints_deg: roundArr(toDeg(state.base.q), 2) };
    },
  },

  sleep: {
    mutates: true,
    description: 'Insert a pause into the motion queue (URScript sleep).',
    params: { seconds: { type: 'number', description: 'Pause length in seconds (max 120).' } },
    run: function (state, args, t) { return planWait(state, num(args.seconds, 'seconds'), t); },
  },

  set_speed_slider: {
    mutates: true,
    description: 'Set the global speed scaling (teach-pendant speed slider), 0.01-1.0. Applies to motions planned after the call.',
    params: { fraction: { type: 'number', description: 'Speed fraction 0.01-1.0 (1.0 = 100%).' } },
    run: function (state, args) {
      var f = num(args.fraction, 'fraction');
      if (f > 1.0 && f <= 100) f = f / 100;
      state.speedSlider = Math.max(0.01, Math.min(1, f));
      state.rev++;
      return { speed_slider: state.speedSlider };
    },
  },

  gripper_activate: {
    mutates: true,
    description: 'Activate the Robotiq-style gripper (rq_activate). Required after power-up; the gripper does a full open/close calibration.',
    params: {},
    run: function (state, args, t) {
      if (state.power !== 'on') throw new Error('Robot is powered off.');
      var already = state.gripperCfg.activated;
      state.gripperCfg.activated = true;
      state.rev++;
      if (!already) planGripper(state, M.gripper.strokeM, { speedPct: 100 }, t);
      return { activated: true, was_already_active: already };
    },
  },

  gripper_open: {
    mutates: true,
    description: 'Open the gripper fully (85 mm). Releases any held object, which drops onto whatever is below it.',
    params: {
      speed_pct: { type: 'number', optional: true, description: 'Finger speed 0-100% (20-150 mm/s).' },
      force_pct: { type: 'number', optional: true, description: 'Grip force 0-100% (20-235 N).' },
    },
    run: function (state, args, t) {
      return planGripper(state, M.gripper.strokeM, { speedPct: args.speed_pct, forcePct: args.force_pct }, t);
    },
  },

  gripper_close: {
    mutates: true,
    description: 'Close the gripper. If an object is between the finger pads the fingers stop on it, object_detected becomes true and the object moves with the gripper.',
    params: {
      speed_pct: { type: 'number', optional: true, description: 'Finger speed 0-100% (20-150 mm/s).' },
      force_pct: { type: 'number', optional: true, description: 'Grip force 0-100% (20-235 N).' },
    },
    run: function (state, args, t) {
      return planGripper(state, 0, { speedPct: args.speed_pct, forcePct: args.force_pct }, t);
    },
  },

  gripper_move: {
    mutates: true,
    description: 'Move the fingers to an opening width in mm (0-85), or to a Robotiq position register value 0-255 (0 = open, 255 = closed).',
    params: {
      width_mm: { type: 'number', optional: true, description: 'Target opening between the pads in mm (0-85).' },
      position: { type: 'number', optional: true, description: 'Alternative: Robotiq position 0-255.' },
      speed_pct: { type: 'number', optional: true, description: 'Finger speed 0-100%.' },
      force_pct: { type: 'number', optional: true, description: 'Grip force 0-100%.' },
    },
    run: function (state, args, t) {
      var w;
      if (args.width_mm !== undefined && args.width_mm !== null) w = num(args.width_mm, 'width_mm') / 1000;
      else if (args.position !== undefined && args.position !== null) w = (1 - Math.max(0, Math.min(255, num(args.position, 'position'))) / 255) * M.gripper.strokeM;
      else throw new Error('Give width_mm or position.');
      return planGripper(state, w, { speedPct: args.speed_pct, forcePct: args.force_pct }, t);
    },
  },

  set_gripper_settings: {
    mutates: true,
    description: 'Set default gripper speed and force (rq_set_speed_norm / rq_set_force_norm) used by later gripper commands.',
    params: {
      speed_pct: { type: 'number', optional: true, description: '0-100%.' },
      force_pct: { type: 'number', optional: true, description: '0-100%.' },
    },
    run: function (state, args) {
      if (args.speed_pct !== undefined) state.gripperCfg.speedPct = Math.max(0, Math.min(100, num(args.speed_pct, 'speed_pct')));
      if (args.force_pct !== undefined) state.gripperCfg.forcePct = Math.max(0, Math.min(100, num(args.force_pct, 'force_pct')));
      state.rev++;
      return {
        speed_pct: state.gripperCfg.speedPct, speed_mm_s: round(gripperSpeed(state.gripperCfg.speedPct) * 1000, 1),
        force_pct: state.gripperCfg.forcePct, force_n: round(gripperForce(state.gripperCfg.forcePct), 1),
      };
    },
  },

  forward_kinematics: {
    description: 'Compute the TCP pose for a joint configuration without moving (URScript get_forward_kin).',
    params: {
      q: { type: 'array', items: 'number', description: 'Joint angles (6).' },
      units: { type: 'string', enum: ['rad', 'deg'], optional: true, default: 'rad', description: 'Units of q.' },
    },
    run: function (state, args) {
      var q = jointsFromArgs(args, 'q');
      return tcpSummary(q);
    },
  },

  inverse_kinematics: {
    description: 'Compute joint angles that reach a TCP pose without moving (URScript get_inverse_kin). Returns the solution closest to the current configuration plus how many of the up to 8 solutions exist.',
    params: {
      pose: { type: 'array', items: 'number', description: 'TCP pose [x, y, z, rx, ry, rz].' },
      orientation_format: P_ORIENT_FMT,
    },
    run: function (state, args, t) {
      var T = parsePose(args.pose, opt(args, 'orientation_format', 'rotvec'));
      var ref = planEnd(state).q;
      var ik = inverseKinematics(T, ref);
      if (!ik.solutions.length) return { reachable: false, reason: ik.reason };
      return {
        reachable: true,
        solutions_found: ik.solutions.length,
        best_joints_rad: roundArr(ik.solutions[0], 5),
        best_joints_deg: roundArr(toDeg(ik.solutions[0]), 2),
        all_solutions_deg: ik.solutions.map(function (s) { return roundArr(toDeg(s), 1); }),
      };
    },
  },

  run_urscript: {
    mutates: true,
    description: 'Execute a URScript program (subset) exactly as you would send it to a real UR controller on port 30002. Supported: movej, movel, movep, sleep, stopj/stopl, textmsg, set_speed_slider, get_inverse_kin, pose_trans, pose_add, d2r/r2d, variables, def/end, and Robotiq URCap calls rq_activate[_and_wait], rq_open[_and_wait], rq_close[_and_wait], rq_move[_and_wait](0-255), rq_move[_and_wait]_mm(mm), rq_set_speed_norm, rq_set_force_norm.',
    params: { script: { type: 'string', description: 'URScript source, e.g. "movej([0,-1.57,1.57,-1.57,-1.57,0], a=1.4, v=1.05)\\nrq_close_and_wait()".' } },
    run: function (state, args, t) { return runUrscript(state, String(args.script || ''), t, executeCommand); },
  },

  get_scene: {
    description: 'List the objects on the table (id, shape, size, colour, position, yaw, top height) with a suggested grasp for each. Use the positions to plan pick and place.',
    params: {},
    run: function (state, args, t) { return describeScene(state, t); },
  },

  spawn_object: {
    mutates: true,
    description: 'Place a new object on the table (or on top of another object at that x, y). Robot must be idle.',
    params: {
      x: { type: 'number', description: 'X position in metres.' },
      y: { type: 'number', description: 'Y position in metres.' },
      shape: { type: 'string', enum: ['cube', 'cylinder'], optional: true, default: 'cube', description: 'Object shape.' },
      size: { type: 'number', optional: true, default: 0.05, description: 'Edge length (cube) or diameter (cylinder) in metres, 0.01-0.08.' },
      height: { type: 'number', optional: true, description: 'Height in metres (default: size for cubes, 1.4×size for cylinders).' },
      yaw_deg: { type: 'number', optional: true, default: 0, description: 'Rotation about vertical.' },
      color: { type: 'string', optional: true, description: 'Hex colour like "#ff6a13".' },
      id: { type: 'string', optional: true, description: 'Optional unique id.' },
    },
    run: function (state, args, t) {
      var size = num(opt(args, 'size', 0.05), 'size');
      if (size < 0.01 || size > 0.12) throw new Error('size must be between 0.01 and 0.12 m.');
      return spawnObject(state, {
        x: num(args.x, 'x'), y: num(args.y, 'y'), shape: opt(args, 'shape', 'cube'), size: size,
        height: args.height !== undefined ? num(args.height, 'height') : undefined,
        yaw_deg: num(opt(args, 'yaw_deg', 0), 'yaw_deg'), color: args.color, id: args.id,
      }, t);
    },
  },

  remove_object: {
    mutates: true,
    description: 'Remove an object from the scene by id.',
    params: { id: { type: 'string', description: 'Object id from get_scene.' } },
    run: function (state, args, t) { return removeObject(state, String(args.id), t); },
  },

  reset_simulation: {
    mutates: true,
    description: 'Reset the robot to home, clear faults and the queue, and restore the default scene. Appearance (name/colours) is kept.',
    params: {},
    run: function (state, args, t) {
      var fresh = createInitialState({ time: t, name: state.appearance.name });
      fresh.appearance = state.appearance;
      fresh.rev = state.rev + 1;
      fresh.log = state.log;
      for (var k in fresh) if (Object.prototype.hasOwnProperty.call(fresh, k)) state[k] = fresh[k];
      return { reset: true };
    },
  },

  unlock_protective_stop: {
    mutates: true,
    description: 'Clear a PROTECTIVE_STOP after a collision (dashboard "unlock protective stop"). Move the arm away from the obstacle afterwards.',
    params: {},
    run: function (state, args, t) { return unlockProtectiveStop(state, t); },
  },

  power: {
    mutates: true,
    description: 'Power the arm on or off (dashboard "power on"/"power off" + brake release). Powering off cancels motion and deactivates the gripper.',
    params: { action: { type: 'string', enum: ['on', 'off'], description: 'on or off.' } },
    run: function (state, args, t) {
      if (args.action !== 'on' && args.action !== 'off') throw new Error('action must be "on" or "off".');
      return setPower(state, args.action === 'on', t);
    },
  },

  set_appearance: {
    mutates: true,
    description: 'Change how this simulated robot looks in the 3D view so several instances can be told apart: accent colour of the joint caps, body colour and display name. Colours accept a preset name or a hex value.',
    params: {
      accent_color: { type: 'string', optional: true, description: 'Joint-cap colour: ' + Object.keys(COLOR_PRESETS).join(', ') + ' or hex like "#ff6a13".' },
      body_color: { type: 'string', optional: true, description: 'Arm body colour: ' + Object.keys(BODY_PRESETS).join(', ') + ' or hex.' },
      name: { type: 'string', optional: true, description: 'Display name, e.g. "Cell A".' },
    },
    run: function (state, args) {
      if (args.accent_color) {
        var a = resolveColor(args.accent_color, COLOR_PRESETS, null);
        if (!a) throw new Error('Unknown accent colour "' + args.accent_color + '".');
        state.appearance.accent = a;
      }
      if (args.body_color) {
        var b = resolveColor(args.body_color, BODY_PRESETS, null);
        if (!b) throw new Error('Unknown body colour "' + args.body_color + '".');
        state.appearance.body = b;
      }
      if (args.name) state.appearance.name = String(args.name).slice(0, 40);
      state.rev++;
      return { appearance: state.appearance };
    },
  },
};

/* ============================================================ dispatcher */

function shortArgs(args) {
  try {
    var s = JSON.stringify(args || {}, function (k, v) {
      return typeof v === 'number' ? Math.round(v * 10000) / 10000 : v;
    });
    return s.length > 160 ? s.slice(0, 157) + '...' : s;
  } catch (e) { return ''; }
}

/**
 * Execute a command against the state at time t.
 * Returns the result object; throws Error with a human readable message.
 */
export function executeCommand(state, name, args, t, source) {
  var cmd = COMMANDS[name];
  if (!cmd) throw new Error('Unknown command "' + name + '".');
  advance(state, t);
  var a = args || {};
  try {
    var res = cmd.run(state, a, t);
    if (cmd.mutates && name !== 'run_urscript') pushLog(state, source || 'api', name + ' ' + shortArgs(a), true, res && res.warning ? res.warning : '');
    return res;
  } catch (e) {
    if (cmd.mutates && name !== 'run_urscript') pushLog(state, source || 'api', name + ' ' + shortArgs(a), false, e.message);
    throw e;
  }
}

export { JOINT_NAMES, gripperPosition255, matToRotvec };
