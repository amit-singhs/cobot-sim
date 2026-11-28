#!/usr/bin/env python3
"""
Minimal Python client for the cobot-sim MCP server (standard library only).

    python3 examples/python_client.py
    python3 examples/python_client.py http://localhost:8083/api/cobot-sim/v1/mcp   # mim on mimOE
"""
import json
import sys
import time
import urllib.request

URL = sys.argv[1] if len(sys.argv) > 1 else "http://localhost:8090/api/cobot-sim/v1/mcp"
_id = 0


def call(tool, **args):
    """Call one MCP tool and return its result as a dict (raises on tool errors)."""
    global _id
    _id += 1
    body = json.dumps({"jsonrpc": "2.0", "id": _id, "method": "tools/call",
                       "params": {"name": tool, "arguments": args}}).encode()
    req = urllib.request.Request(URL, data=body, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req) as r:
        msg = json.loads(r.read())
    if "error" in msg:
        raise RuntimeError(msg["error"]["message"])
    text = msg["result"]["content"][0]["text"]
    if msg["result"].get("isError"):
        raise RuntimeError(text)
    return json.loads(text)


def wait_idle():
    while True:
        s = call("get_robot_status")
        if not s["is_moving"] and s["queued_moves"] == 0:
            return s
        time.sleep(0.2)


if __name__ == "__main__":
    print("Robot:", call("get_robot_status")["robot"])

    # Trace a circle with the tool pointing down
    import math
    call("move_to_position", x=-0.45, y=0.0, z=0.30, orientation="down", yaw_deg=0, motion="joint")
    for k in range(13):
        a = 2 * math.pi * k / 12
        call("move_to_position", x=-0.45 + 0.12 * math.cos(a), y=0.12 * math.sin(a), z=0.30,
             orientation="down", yaw_deg=0, speed=0.2)
    call("move_to_named_position", name="home")

    s = wait_idle()
    print("Done. Joints (deg):", s["joints_deg"], " safety:", s["safety_status"])
