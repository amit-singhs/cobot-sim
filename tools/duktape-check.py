#!/usr/bin/env python3
"""
Runs the built mim bundle (mim/build/index.js) inside a real Duktape engine —
the JavaScript engine mimOE uses for mims — and exercises the MCP endpoint.
Useful before deploying to mimOE.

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
bundle_path = os.path.join(root, 'mim', 'build', 'index.js')
if not os.path.exists(bundle_path):
    sys.exit("Build the mim first:  npm run mim:build")

js = dukpy.JSInterpreter()
js.evaljs(r'''
// mimOE's Duktape is ES5: remove the ES2015 Math functions this test engine has, so using them fails here too.
(function () { var m = ['tanh','sinh','cosh','asinh','acosh','atanh','sign','hypot','cbrt','log2','log10','log1p','expm1','trunc','fround','clz32','imul']; for (var i = 0; i < m.length; i++) { try { delete Math[m[i]]; } catch (e) {} } })();
var mimikModule = {};
var __store = {};
var __ctx = { env: { ROBOT_NAME: 'DuktapeBot', ROBOT_COLOR: 'safety_orange' }, info: { httpPort: 8083 },
  storage: { getItem: function(k){ return __store[k]; }, setItem: function(k,v){ __store[k]=v; } } };
var __out = [];
function __call(method, url, body) {
  var res = { statusCode: 200, headers: {}, setHeader: function(k,v){ this.headers[k]=v; },
    end: function(b){ __out.push({ url: url, status: this.statusCode, body: b }); } };
  mimikModule.exports(__ctx, { method: method, url: url, body: body ? JSON.stringify(body) : '', headers: {} }, res);
}
''' + open(bundle_path).read() + '\n;1')

def call(method, url, body=None):
    n0 = js.evaljs('__out.length')
    js.evaljs('__call(%s,%s,%s); 1' % (json.dumps(method), json.dumps(url), json.dumps(body)))
    for _ in range(500):  # let promise jobs run
        if js.evaljs('__out.length') > n0:
            break
    else:
        raise RuntimeError('no response for %s %s' % (method, url))
    return json.loads(js.evaljs('JSON.stringify(__out[__out.length-1])'))

def tool(name, args):
    r = call('POST', '/mcp', {'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call', 'params': {'name': name, 'arguments': args}})
    body = json.loads(r['body'])
    if 'error' in body:
        raise RuntimeError(body['error'])
    return body['result']

ok = True
def check(label, cond):
    global ok
    ok = ok and cond
    print(('  ok   ' if cond else '  FAIL ') + label)

print('Duktape check of', bundle_path)
init = json.loads(call('POST', '/mcp', {'jsonrpc': '2.0', 'id': 1, 'method': 'initialize', 'params': {}})['body'])
check('initialize -> ' + init['result']['serverInfo']['name'], init['result']['serverInfo']['name'] == 'cobot-sim')
tools = json.loads(call('POST', '/mcp', {'jsonrpc': '2.0', 'id': 2, 'method': 'tools/list'})['body'])['result']['tools']
check('tools/list -> %d tools' % len(tools), len(tools) >= 25)
r = tool('movej', {'q': [20, -100, 100, -90, -90, 0], 'units': 'deg'})
check('movej accepted', not r.get('isError') and json.loads(r['content'][0]['text'])['accepted'])
r = tool('run_urscript', {'script': 'rq_close_and_wait()\nmovel(pose_trans(get_actual_tcp_pose(), p[0,0,0.05,0,0,0]))'})
check('run_urscript', json.loads(r['content'][0]['text'])['program_ok'])
r = tool('movel', {'pose': [2, 0, 0.3, 3.14, 0, 0]})
check('unreachable pose reported as tool error', r.get('isError') is True)
st = call('GET', '/state')
state = json.loads(st['body'])['state']
check('state persisted in storage (rev %d, %d queued)' % (state['rev'], len(state['segments'])), len(state['segments']) >= 2)
# joint telemetry, read-only door, simulated wear
r = tool('get_joint_telemetry', {'joint': 'shoulder'})
if r.get('isError'):
    check('get_joint_telemetry -> ' + r['content'][0]['text'][:120], False)
else:
    tj = json.loads(r['content'][0]['text'])['joints'][0]
    check('get_joint_telemetry -> shoulder %.2f A' % tj['actual_current_a'], isinstance(tj['actual_current_a'], (int, float)))
obs = json.loads(call('POST', '/observe/mcp', {'jsonrpc': '2.0', 'id': 3, 'method': 'tools/list'})['body'])['result']['tools']
obs_names = [t['name'] for t in obs]
check('read-only door: %d tools, no motion' % len(obs), 'get_joint_telemetry' in obs_names and 'movej' not in obs_names and 'gripper_close' not in obs_names)
bad = json.loads(call('POST', '/observe/mcp', {'jsonrpc': '2.0', 'id': 4, 'method': 'tools/call', 'params': {'name': 'movej', 'arguments': {'q': [0, 0, 0, 0, 0, 0]}}})['body'])
check('read-only door refuses movej', 'error' in bad or bad.get('result', {}).get('isError') is True)
w = call('POST', '/sim/wear', {'joint': 'shoulder', 'ramp_to': 50, 'over_s': 60})
check('POST /sim/wear', w['status'] == 200 and json.loads(w['body'])['joints'][1]['target_pct'] == 50)
print('\nAll good — the bundle runs in Duktape.' if ok else '\nSome checks failed.')
sys.exit(0 if ok else 1)
