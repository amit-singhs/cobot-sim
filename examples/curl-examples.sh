#!/usr/bin/env bash
# Ready-made MCP requests with curl. Usage: bash examples/curl-examples.sh [MCP_URL]
# Default URL is the local runtime; for mimOE use http://localhost:8083/api/cobot-sim/v1/mcp
URL="${1:-http://localhost:8090/api/cobot-sim/v1/mcp}"
call() { echo; echo "### $1"; curl -s "$URL" -H 'Content-Type: application/json' -d "$2"; echo; }

call "initialize" '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"curl","version":"1"}}}'
call "list tools" '{"jsonrpc":"2.0","id":2,"method":"tools/list"}'
call "robot status" '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"get_robot_status","arguments":{}}}'
call "scene" '{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"get_scene","arguments":{}}}'
call "movej (degrees)" '{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"movej","arguments":{"q":[30,-100,100,-90,-90,0],"units":"deg"}}}'
call "movel (TCP pose, tool down)" '{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"movel","arguments":{"pose":[-0.40,0.10,0.25,3.1416,0,0],"v":0.2}}}'
call "gripper close" '{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"gripper_close","arguments":{"force_pct":40}}}'
call "URScript program" '{"jsonrpc":"2.0","id":8,"method":"tools/call","params":{"name":"run_urscript","arguments":{"script":"rq_open()\nmovej([0,-1.5708,1.5708,-1.5708,-1.5708,0], a=1.4, v=1.05)"}}}'
call "inverse kinematics" '{"jsonrpc":"2.0","id":9,"method":"tools/call","params":{"name":"inverse_kinematics","arguments":{"pose":[-0.45,0.18,0.2,180,0,0],"orientation_format":"rpy_deg"}}}'
call "change colour" '{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"set_appearance","arguments":{"accent_color":"safety_orange","name":"Cell B"}}}'
