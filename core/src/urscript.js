/**
 * A small URScript interpreter covering the statements an external agent
 * typically streams to a UR controller (primary/secondary interface, port
 * 30002): motion, sleep, poses, variables, maths helpers and the Robotiq
 * gripper URCap functions.
 *
 * The program is parsed completely first (syntax errors run nothing), then
 * executed statement by statement. Motions are appended to the motion queue.
 * A runtime error cancels every motion queued by this program (atomic).
 */
import { DEG, round, roundArr, toDeg, tCompose, tInverse, poseToT, tToPose, mMul, vAdd } from './math.js';
import { fkTcp, inverseKinematics } from './kinematics.js';
import { planEnd, pushLog, queueRemaining } from './robot.js';

/* -------------------------------------------------------------- lexer */

function tokenize(src, lineNo) {
  var toks = [];
  var i = 0;
  while (i < src.length) {
    var c = src.charAt(i);
    if (c === ' ' || c === '\t' || c === '\r') { i++; continue; }
    if (c === '#') break;
    if (/[0-9.]/.test(c) && (c !== '.' || /[0-9]/.test(src.charAt(i + 1)))) {
      var m = /^(\d+\.?\d*([eE][+-]?\d+)?|\.\d+([eE][+-]?\d+)?)/.exec(src.slice(i));
      toks.push({ t: 'num', v: parseFloat(m[0]) });
      i += m[0].length;
      continue;
    }
    if (/[A-Za-z_]/.test(c)) {
      var id = /^[A-Za-z_][A-Za-z0-9_]*/.exec(src.slice(i))[0];
      toks.push({ t: 'id', v: id });
      i += id.length;
      continue;
    }
    if (c === '"' || c === '\'') {
      var j = i + 1;
      while (j < src.length && src.charAt(j) !== c) j++;
      toks.push({ t: 'str', v: src.slice(i + 1, j) });
      i = j + 1;
      continue;
    }
    if ('()[],=+-*/:'.indexOf(c) >= 0) {
      toks.push({ t: c });
      i++;
      continue;
    }
    throw new Error('Line ' + lineNo + ': unexpected character "' + c + '"');
  }
  toks.push({ t: 'eof' });
  return toks;
}

/* ------------------------------------------------------------- parser */

function Parser(toks, lineNo) { this.toks = toks; this.i = 0; this.line = lineNo; }
Parser.prototype.peek = function () { return this.toks[this.i]; };
Parser.prototype.next = function () { return this.toks[this.i++]; };
Parser.prototype.expect = function (t) {
  var k = this.next();
  if (k.t !== t) throw new Error('Line ' + this.line + ': expected "' + t + '"');
  return k;
};
Parser.prototype.statement = function () {
  var a = this.peek();
  if (a.t === 'id' && (a.v === 'local' || a.v === 'global')) { this.next(); a = this.peek(); }
  if (a.t === 'id' && this.toks[this.i + 1].t === '=') {
    this.next(); this.next();
    var e = this.expr();
    this.end();
    return { kind: 'assign', name: a.v, expr: e, line: this.line };
  }
  var ex = this.expr();
  this.end();
  return { kind: 'expr', expr: ex, line: this.line };
};
Parser.prototype.end = function () {
  if (this.peek().t !== 'eof') throw new Error('Line ' + this.line + ': unexpected tokens at end of statement');
};
Parser.prototype.expr = function () {
  var l = this.term();
  while (this.peek().t === '+' || this.peek().t === '-') {
    var op = this.next().t;
    l = { k: 'bin', op: op, l: l, r: this.term() };
  }
  return l;
};
Parser.prototype.term = function () {
  var l = this.unary();
  while (this.peek().t === '*' || this.peek().t === '/') {
    var op = this.next().t;
    l = { k: 'bin', op: op, l: l, r: this.unary() };
  }
  return l;
};
Parser.prototype.unary = function () {
  if (this.peek().t === '-') { this.next(); return { k: 'neg', e: this.unary() }; }
  if (this.peek().t === '+') { this.next(); return this.unary(); }
  return this.primary();
};
Parser.prototype.list = function () {
  this.expect('[');
  var items = [];
  if (this.peek().t !== ']') {
    items.push(this.expr());
    while (this.peek().t === ',') { this.next(); items.push(this.expr()); }
  }
  this.expect(']');
  return items;
};
Parser.prototype.primary = function () {
  var k = this.peek();
  if (k.t === 'num') { this.next(); return { k: 'num', v: k.v }; }
  if (k.t === 'str') { this.next(); return { k: 'str', v: k.v }; }
  if (k.t === '(') { this.next(); var e = this.expr(); this.expect(')'); return e; }
  if (k.t === '[') return { k: 'list', items: this.list() };
  if (k.t === 'id') {
    this.next();
    if (k.v === 'p' && this.peek().t === '[') return { k: 'pose', items: this.list() };
    if (k.v === 'True') return { k: 'num', v: 1, bool: true };
    if (k.v === 'False') return { k: 'num', v: 0, bool: true };
    if (this.peek().t === '(') {
      this.next();
      var args = [], kw = {};
      if (this.peek().t !== ')') {
        do {
          if (this.peek().t === ',') this.next();
          var a = this.peek();
          if (a.t === 'id' && this.toks[this.i + 1].t === '=') {
            this.next(); this.next();
            kw[a.v] = this.expr();
          } else {
            args.push(this.expr());
          }
        } while (this.peek().t === ',');
      }
      this.expect(')');
      return { k: 'call', name: k.v, args: args, kw: kw };
    }
    return { k: 'var', name: k.v };
  }
  throw new Error('Line ' + this.line + ': unexpected "' + (k.v || k.t) + '"');
};

export function parseUrscript(src) {
  var lines = String(src).replace(/\\n/g, '\n').split('\n');
  var stmts = [];
  for (var i = 0; i < lines.length; i++) {
    var raw = lines[i];
    var line = raw.replace(/#.*$/, '').trim();
    if (!line) continue;
    if (/^def\s+\w+\s*\(\s*\)\s*:$/.test(line) || line === 'end' || line === 'pass') continue;
    if (/^(while|if|elif|else|for|thread|run|join|return)\b/.test(line)) {
      throw new Error('Line ' + (i + 1) + ': "' + line.split(/[\s(:]/)[0] + '" blocks are not supported by the simulator (send straight-line programs).');
    }
    var p = new Parser(tokenize(line, i + 1), i + 1);
    stmts.push(p.statement());
  }
  return stmts;
}

/* ---------------------------------------------------------- evaluation */

function isPose(v) { return v && v.pose !== undefined; }
function asNum(v, line, what) {
  if (typeof v !== 'number') throw new Error('Line ' + line + ': ' + what + ' must be a number');
  return v;
}
function asList(v, n, line, what) {
  var arr = isPose(v) ? v.pose : v;
  if (!arr || arr.length !== n) throw new Error('Line ' + line + ': ' + what + ' must have ' + n + ' elements');
  return arr;
}

function evalExpr(e, env, ctx, line) {
  switch (e.k) {
    case 'num': return e.v;
    case 'str': return e.v;
    case 'neg': {
      var v = evalExpr(e.e, env, ctx, line);
      if (typeof v === 'number') return -v;
      if (v && v.length) return v.map(function (x) { return -x; });
      throw new Error('Line ' + line + ': cannot negate value');
    }
    case 'bin': {
      var l = evalExpr(e.l, env, ctx, line), r = evalExpr(e.r, env, ctx, line);
      if (typeof l !== 'number' || typeof r !== 'number') throw new Error('Line ' + line + ': arithmetic only works on numbers');
      if (e.op === '+') return l + r;
      if (e.op === '-') return l - r;
      if (e.op === '*') return l * r;
      return l / r;
    }
    case 'list': return e.items.map(function (x) { return asNum(evalExpr(x, env, ctx, line), line, 'list element'); });
    case 'pose': {
      var items = e.items.map(function (x) { return asNum(evalExpr(x, env, ctx, line), line, 'pose element'); });
      if (items.length !== 6) throw new Error('Line ' + line + ': a pose p[...] needs 6 numbers');
      return { pose: items };
    }
    case 'var': {
      if (e.name === 'pi') return Math.PI;
      if (Object.prototype.hasOwnProperty.call(env, e.name)) return env[e.name];
      throw new Error('Line ' + line + ': unknown variable "' + e.name + '"');
    }
    case 'call': return callFn(e, env, ctx, line);
  }
  throw new Error('Line ' + line + ': bad expression');
}

function kwNum(e, name, env, ctx, line) {
  return e.kw[name] ? asNum(evalExpr(e.kw[name], env, ctx, line), line, name) : undefined;
}

function callFn(e, env, ctx, line) {
  var A = function (i) { return e.args[i] ? evalExpr(e.args[i], env, ctx, line) : undefined; };
  var n = e.name;
  var state = ctx.state;
  switch (n) {
    case 'd2r': return asNum(A(0), line, 'd2r argument') * DEG;
    case 'r2d': return asNum(A(0), line, 'r2d argument') / DEG;
    case 'sqrt': return Math.sqrt(asNum(A(0), line, 'sqrt argument'));
    case 'sin': return Math.sin(asNum(A(0), line, 'sin argument'));
    case 'cos': return Math.cos(asNum(A(0), line, 'cos argument'));
    case 'norm': {
      var v = A(0);
      if (typeof v === 'number') return Math.abs(v);
      var arr = isPose(v) ? v.pose.slice(0, 3) : v;
      return Math.sqrt(arr.reduce(function (s, x) { return s + x * x; }, 0));
    }
    case 'get_actual_tcp_pose':
    case 'get_target_tcp_pose':
      return { pose: tToPose(fkTcp(planEnd(state).q)) };
    case 'get_actual_joint_positions':
    case 'get_target_joint_positions':
      return planEnd(state).q.slice();
    case 'get_forward_kin': {
      var q = e.args.length ? asList(A(0), 6, line, 'get_forward_kin q') : planEnd(state).q;
      return { pose: tToPose(fkTcp(q)) };
    }
    case 'get_inverse_kin': {
      var p = asList(A(0), 6, line, 'get_inverse_kin pose');
      var near = e.args[1] ? asList(A(1), 6, line, 'qnear') : (e.kw.qnear ? asList(evalExpr(e.kw.qnear, env, ctx, line), 6, line, 'qnear') : planEnd(state).q);
      var ik = inverseKinematics(poseToT(p), near);
      if (!ik.solutions.length) throw new Error('Line ' + line + ': get_inverse_kin failed: ' + ik.reason);
      return ik.solutions[0];
    }
    case 'pose_trans': {
      var a = poseToT(asList(A(0), 6, line, 'pose_trans p_from'));
      var b = poseToT(asList(A(1), 6, line, 'pose_trans p_from_to'));
      return { pose: tToPose(tCompose(a, b)) };
    }
    case 'pose_inv': return { pose: tToPose(tInverse(poseToT(asList(A(0), 6, line, 'pose_inv')))) };
    case 'pose_add': {
      var p1 = poseToT(asList(A(0), 6, line, 'pose_add p_1'));
      var p2 = poseToT(asList(A(1), 6, line, 'pose_add p_2'));
      return { pose: tToPose({ R: mMul(p2.R, p1.R), p: vAdd(p1.p, p2.p) }) };
    }
  }
  return doAction(e, env, ctx, line, A);
}

function doAction(e, env, ctx, line, A) {
  var n = e.name;
  var run = function (cmd, args) {
    var r = ctx.exec(ctx.state, cmd, args, ctx.t, 'urscript');
    ctx.results.push({ line: line, call: n, result: r });
    return r;
  };
  var motionOpts = function () {
    return { a: kwNum(e, 'a', env, ctx, line), v: kwNum(e, 'v', env, ctx, line), t: kwNum(e, 't', env, ctx, line) };
  };
  var target = function () {
    var v = A(0);
    if (v === undefined) throw new Error('Line ' + line + ': ' + n + ' needs a target');
    return v;
  };
  var gr = function (cmd, extra) {
    var args = extra || {};
    return run(cmd, args);
  };

  switch (n) {
    case 'movej': {
      var tg = target(), o = motionOpts();
      if (isPose(tg)) return run('movej', { pose: tg.pose, a: o.a, v: o.v, t: o.t });
      return run('movej', { q: asList(tg, 6, line, 'movej q'), units: 'rad', a: o.a, v: o.v, t: o.t });
    }
    case 'movel':
    case 'movep': {
      var tl = target(), ol = motionOpts();
      var pose = isPose(tl) ? tl.pose : tToPose(fkTcp(asList(tl, 6, line, n + ' q')));
      return run('movel', { pose: pose, a: ol.a, v: ol.v, t: ol.t });
    }
    case 'sleep': return run('sleep', { seconds: asNum(A(0), line, 'sleep time') });
    case 'stopj': case 'stopl': case 'halt': return run('stop', {});
    case 'sync': return null;
    case 'textmsg': case 'popup': {
      var parts = e.args.map(function (x) {
        var v = evalExpr(x, env, ctx, line);
        if (isPose(v)) return 'p' + JSON.stringify(roundArr(v.pose, 4));
        if (v && v.length !== undefined && typeof v !== 'string') return JSON.stringify(roundArr(v, 4));
        return String(v);
      });
      var msg = parts.join('');
      ctx.messages.push(msg);
      pushLog(ctx.state, 'urscript', 'textmsg', true, msg);
      return null;
    }
    case 'set_speed_slider': return run('set_speed_slider', { fraction: asNum(A(0), line, 'fraction') });
    case 'rq_activate': case 'rq_activate_and_wait': case 'rq_reset_and_activate': return gr('gripper_activate');
    case 'rq_open': case 'rq_open_and_wait': return gr('gripper_open');
    case 'rq_close': case 'rq_close_and_wait': return gr('gripper_close');
    case 'rq_move': case 'rq_move_and_wait': return gr('gripper_move', { position: asNum(A(0), line, 'position') });
    case 'rq_move_mm': case 'rq_move_and_wait_mm': return gr('gripper_move', { width_mm: asNum(A(0), line, 'width') });
    case 'rq_set_speed_norm': return gr('set_gripper_settings', { speed_pct: asNum(A(0), line, 'speed') });
    case 'rq_set_force_norm': return gr('set_gripper_settings', { force_pct: asNum(A(0), line, 'force') });
    case 'rq_set_speed': return gr('set_gripper_settings', { speed_pct: asNum(A(0), line, 'speed') / 255 * 100 });
    case 'rq_set_force': return gr('set_gripper_settings', { force_pct: asNum(A(0), line, 'force') / 255 * 100 });
    case 'rq_is_object_detected': return planEnd(ctx.state).detected ? 1 : 0;
    case 'rq_current_pos': return Math.round((1 - planEnd(ctx.state).width / 0.085) * 255);
  }
  throw new Error('Line ' + line + ': function "' + n + '" is not supported by the simulator.');
}

/**
 * Run a URScript program against the state.
 * @param exec executeCommand(state, name, args, t, source)
 */
export function runUrscript(state, src, t, exec) {
  var stmts = parseUrscript(src);
  if (!stmts.length) throw new Error('Empty program.');
  var queuedBefore = state.segments.length;
  var ctx = { state: state, t: t, exec: exec, results: [], messages: [] };
  var env = {};
  pushLog(state, 'urscript', 'program (' + stmts.length + ' statements)', true, '');
  for (var i = 0; i < stmts.length; i++) {
    var s = stmts[i];
    try {
      if (s.kind === 'assign') env[s.name] = evalExpr(s.expr, env, ctx, s.line);
      else evalExpr(s.expr, env, ctx, s.line);
    } catch (err) {
      var msg = String(err.message);
      if (msg.indexOf('Line ') !== 0) msg = 'Line ' + s.line + ': ' + msg;
      if (state.segments.length > queuedBefore) {
        state.segments.length = queuedBefore;
        state.rev++;
      }
      pushLog(state, 'urscript', 'program aborted', false, msg);
      throw new Error(msg + ' — program aborted, none of its motions were executed.');
    }
  }
  return {
    program_ok: true,
    statements: stmts.length,
    queued_actions: ctx.results.length,
    messages: ctx.messages,
    time_to_complete_s: round(queueRemaining(state, t), 3),
    steps: ctx.results.map(function (r) {
      var o = { line: r.line, call: r.call };
      if (r.result && r.result.duration_s !== undefined) o.duration_s = r.result.duration_s;
      if (r.result && r.result.warning) o.warning = r.result.warning;
      if (r.result && r.result.grasped_object) o.grasped_object = r.result.grasped_object;
      return o;
    }),
    final_joints_deg: roundArr(toDeg(planEnd(state).q), 2),
  };
}
