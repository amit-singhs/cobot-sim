#!/usr/bin/env python3
"""
Runs the built task-skills mim (build/index.js) inside Duktape — the JavaScript
engine mimOE uses — with a stand-in robot behind mimOE's context.http API.

    pip install dukpy
    npm run mim:build
    python3 tools/duktape-check.py
"""
import json, os, sys
try:
    import dukpy
except ImportError:
    sys.exit("Install dukpy first:  pip install dukpy")

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
bundle = os.path.join(root, 'build', 'index.js')
if not os.path.exists(bundle):
    sys.exit("Build the mim first:  npm run mim:build")

STATUS = {"robot_mode": "IDLE", "safety_status": "NORMAL", "is_moving": False, "queued_moves": 0, "time_to_idle_s": 0,
          "joints_deg": [0, -90, 90, -90, -90, 0], "tcp_pose": [-0.4919, -0.1333, 0.3281, 2.2214, -2.2214, 0], "tcp_rpy_deg": [180, 0, 90],
          "gripper": {"activated": True, "width_mm": 85, "object_detected": False, "holding": None}}
SCENE = {"objects": [
    {"id": "cube-1", "shape": "cube", "size_m": [0.05, 0.05, 0.05], "color": "#0e9aa7", "position": [-0.45, 0.18, 0.025], "yaw_deg": 0, "held": False},
    {"id": "cube-2", "shape": "cube", "size_m": [0.04, 0.04, 0.04], "color": "#ff6a13", "position": [-0.3, 0.3, 0.02], "yaw_deg": 30, "held": False},
    {"id": "cylinder-1", "shape": "cylinder", "size_m": [0.045, 0.045, 0.07], "color": "#8e9399", "position": [-0.55, -0.05, 0.035], "yaw_deg": 0, "held": False}]}

js = dukpy.JSInterpreter()
js.evaljs(r'''
var mimikModule = {};
var __store = {};
var __calls = [];
var STATUS = %s, SCENE = %s;
function __robot(name, args) {
  __calls.push(name);
  if (name === 'get_robot_status') return STATUS;
  if (name === 'get_scene') return SCENE;
  if (name === 'inverse_kinematics') return { reachable: true };
  if (name === 'gripper_close') return { object_detected: true, grasped_object: 'cube-2' };
  return { accepted: true, duration_s: 0.5 };
}
var __http = { request: function (o) {
  var m = JSON.parse(o.data);
  var out;
  if (m.method === 'tools/call') out = { jsonrpc: '2.0', id: m.id, result: { content: [{ type: 'text', text: JSON.stringify(__robot(m.params.name, m.params.arguments)) }] } };
  else out = { jsonrpc: '2.0', id: m.id, result: { tools: [] } };
  o.success({ data: JSON.stringify(out) });
} };
var __ctx = { env: { ROBOT_MCP_URL: 'http://robot/api/cobot-sim/v1/mcp', ROBOT_ADAPTER: 'cobot-sim' }, info: {}, http: __http,
  storage: { getItem: function (k) { return __store[k]; }, setItem: function (k, v) { __store[k] = v; } } };
var __out = [];
function __call(method, url, body) {
  var res = { statusCode: 200, setHeader: function () {}, end: function (b) { __out.push({ status: this.statusCode, body: b }); } };
  mimikModule.exports(__ctx, { method: method, url: url, body: body ? JSON.stringify(body) : '', headers: {} }, res);
}
''' % (json.dumps(STATUS), json.dumps(SCENE)) + open(bundle).read() + '\n;1')

def call(method, url, body=None):
    n0 = js.evaljs('__out.length')
    js.evaljs('__call(%s,%s,%s); 1' % (json.dumps(method), json.dumps(url), json.dumps(body)))
    for _ in range(3000):
        if js.evaljs('__out.length') > n0:
            break
    else:
        raise RuntimeError('no response for %s %s' % (method, url))
    return json.loads(js.evaljs('JSON.stringify(__out[__out.length-1])'))

def tool(name, args):
    r = call('POST', '/mcp', {'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call', 'params': {'name': name, 'arguments': args}})
    return json.loads(r['body'])['result']

ok = True
def check(label, cond):
    global ok
    ok = ok and bool(cond)
    print(('  ok   ' if cond else '  FAIL ') + label)

print('Duktape check of', bundle)
init = json.loads(call('POST', '/mcp', {'jsonrpc': '2.0', 'id': 1, 'method': 'initialize', 'params': {}})['body'])
check('initialize -> ' + init['result']['serverInfo']['name'], init['result']['serverInfo']['name'] == 'task-skills')
tools = json.loads(call('POST', '/mcp', {'jsonrpc': '2.0', 'id': 2, 'method': 'tools/list'})['body'])['result']['tools']
check('tools/list -> %d tools' % len(tools), len(tools) >= 14)
r = tool('look', {})
check('look sees the gray cylinder', 'gray cylinder' in r['content'][0]['text'])
r = tool('pick', {'object': 'orange cube'})
check('pick runs through the robot over context.http', not r.get('isError') and 'Picked up the orange cube' in r['content'][0]['text'])
calls = json.loads(js.evaljs('JSON.stringify(__calls)'))
check('robot received gripper + motion commands (%d calls)' % len(calls), 'gripper_close' in calls and 'move_to_position' in calls)
r = tool('do_task', {'request': 'make me a coffee'})
check('unknown request explained', r.get('isError') and 'could not map' in r['content'][0]['text'])
print('\nAll good — the bundle runs in Duktape.' if ok else '\nSome checks failed.')
sys.exit(0 if ok else 1)
