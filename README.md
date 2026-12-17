# cobot-sim

A photoreal simulator of a 6-axis collaborative robot arm (UR5e kinematics with a Robotiq 2F-85 style gripper) that AI agents control through an **MCP server built for the mimik mimOE ecosystem**.

![cobot-sim viewer](docs/screenshot.png)

- **Behaves like the real arm**:
  - real UR5e geometry and joint limits (6 revolute joints, ±360°, 850 mm reach)
  - `movej` / `movel` with trapezoidal speed profiles and a motion queue
  - inverse kinematics with all 8 solutions
  - singularity checks, and protective stops when the arm hits the table, its base or an object
  - a parallel gripper that detects and carries objects
- **Speaks the same commands**: 28 MCP tools named after URScript (`movej`, `movel`, `get_actual_tcp_pose`, …), a URScript interpreter (`run_urscript`), and the classic UR network ports: URScript on `30002` and the dashboard server on `29999`.
- **mimik native**: the MCP server is written with `@mimik/mcp-kit` and packaged as a **mim** (mimik's serverless microservice) that runs inside **mimOE**. The same code also runs locally in a built-in mimOE emulation, so you can develop without installing anything else.
- **Looks real**: Three.js with physically based materials (clear-coated paint, brushed aluminium, rubber pads), studio environment lighting and soft shadows.
- **One colour per robot**: change the joint-cap and body colours and the robot's name. Running several instances on different machines? Give each one its own colour.

---

## 1. Run it on your machine (2 minutes)

You need **Node.js 18 or newer**. Check with:

```bash
node -v
```

If that prints nothing or a version below 18, install Node from <https://nodejs.org> (the LTS button) and open a new terminal.

Then:

```bash
cd cobot-sim
npm install        # first time only
npm start
```

Open **<http://localhost:8090>** in Chrome, Edge, Safari or Firefox. You'll see the arm on its bench and a control panel on the left.

The terminal shows where everything is:

```
  3D viewer     : http://localhost:8090/
  MCP endpoint  : http://localhost:8090/api/cobot-sim/v1/mcp   (POST, JSON-RPC 2.0)
  URScript port : tcp://localhost:30002
  Dashboard     : tcp://localhost:29999
```

Stop it with `Ctrl + C`. The robot's state (pose, objects, colour) is saved in `.data/` and restored on the next start. To start from a clean scene, run `npm start -- --fresh`.

### Using the viewer

- **Rotate** the view with a left-drag, **pan** with a right-drag and **zoom** with the scroll wheel. The buttons at the top right switch between camera presets (*Gripper* follows the tool).
- **Joints**: drag a slider and release it. The arm moves to that angle with a real `movej`.
- **Gripper**: Open/Close. Closing on an object makes the arm pick it up.
- **Run pick and place** sends a real URScript program built from the live scene and moves the green cube to another spot on the mat (or stacks it on a second cube, if you add one).
- **Path** shows the dashed route of the moves that are queued but haven't run yet.
- **Activity** (bottom right) lists every command and where it came from: *MCP* (an agent), *URScript*, *Panel* or *Safety*.

---

## 2. Try the MCP tools yourself

Keep `npm start` running in one terminal and use a second terminal for any of these.

### a) The built-in MCP command line (easiest)

```bash
npm run mcp -- list                                   # every tool and its parameters
npm run mcp -- describe movel                         # full JSON schema of one tool
npm run mcp -- call get_robot_status
npm run mcp -- call get_scene
npm run mcp -- call movej '{"q":[30,-100,100,-90,-90,0],"units":"deg"}'
npm run mcp -- call move_to_position x=-0.45 y=0.18 z=0.15 orientation=down motion=joint
npm run mcp -- call gripper_open
npm run mcp -- call move_relative dz=-0.123
npm run mcp -- call gripper_close
npm run mcp -- call move_relative dz=0.15
npm run mcp -- watch                                  # live joint readout until the arm stops
npm run mcp -- script "movej([0,-1.57,1.57,-1.57,-1.57,0], a=1.4, v=1.05)"
```

Arguments can be a JSON object or `key=value` pairs. Watch the arm move in the browser as you go.

### b) The scripted demo

```bash
npm run demo
```

A small "agent" adds a second cube (`cube-2`), then calls the MCP tools to pick up the green `cube-1` and stack it on `cube-2`, printing every tool call.

### b2) Scripted sequences (coordinated moves + checks)

Write the tool calls in a JSON file and run them in order:

```bash
npm run sequence -- examples/sequences/hello-wave.json      # wave hello to the viewer
npm run sequence -- examples/sequences/wave.json
npm run sequence -- examples/sequences/draw-square.json
npm run sequence -- examples/sequences/pick-and-place.json
npm run sequence -- examples/sequences/joint-tour.json
npm run sequence -- examples/sequences/safety-check.json
```

A sequence file is a list of steps:

```json
{
  "name": "Lift and wave",
  "steps": [
    { "tool": "move_to_position", "args": { "x": -0.4, "y": 0, "z": 0.3, "orientation": "down", "motion": "joint" } },
    { "repeat": 3, "steps": [
      { "tool": "move_joint", "args": { "joint": "wrist1", "angle": 20, "relative": true } },
      { "tool": "move_joint", "args": { "joint": "wrist1", "angle": -20, "relative": true } }
    ] },
    { "tool": "gripper_close", "expect": { "object_detected": false } },
    { "wait": "idle", "expect": { "safety_status": "NORMAL" } }
  ]
}
```

- `expect` checks fields of the result, and the runner prints ✓ or ✗ for each step. `expect_error: true` passes only if the tool fails, which is handy for testing safety limits.
- `"$scene.cube-1.x"`, `"$scene.cube-1.z+0.15"` and similar refer to live object positions.
- Add `--loop` to repeat the sequence forever, or `--url` to target mimOE.

Prefer Python? `examples/python_client.py` is a 40-line client (standard library only) that traces a circle.

### c) Plain HTTP with curl

The MCP endpoint is ordinary JSON-RPC 2.0 over HTTP POST:

```bash
curl -s http://localhost:8090/api/cobot-sim/v1/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/list"}'

curl -s http://localhost:8090/api/cobot-sim/v1/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"move_joint","arguments":{"joint":"base","angle":45}}}'
```

There are more ready-made requests in `examples/curl-examples.sh`. `examples/requests.http` holds the same requests for the VS Code REST Client and JetBrains HTTP client.

### d) MCP Inspector (official visual test tool)

```bash
npx @modelcontextprotocol/inspector
```

1. A browser page opens (if not, open the `http://localhost:6274/...` link the command prints).
2. Set **Transport Type** to **Streamable HTTP** and **URL** to `http://localhost:8090/api/cobot-sim/v1/mcp`, then click **Connect**.
3. Open the **Tools** tab and click **List Tools**.
4. Click a tool, for example `move_joint`. Fill in the form (`joint` = `base`, `angle` = `45`) and click **Run Tool**.
5. The result appears below the form, and the arm moves in the viewer at the same time. **History** keeps every call you made.

Keep the viewer open next to the Inspector so you can see each call act on the arm.

### e) An LLM client (Claude Desktop, Claude Code, Cursor, …)

- **Clients that accept an HTTP MCP URL** (for example, Claude Code: `claude mcp add --transport http cobot-sim http://localhost:8090/api/cobot-sim/v1/mcp`): give them the endpoint above.
- **Clients that only launch local commands (stdio)** use the bridge in this repo. Copy the snippet from `examples/claude_desktop_config.json` into your client's MCP config and change the path to where this folder lives:

  ```json
  {
    "mcpServers": {
      "cobot-sim": {
        "command": "node",
        "args": ["/Users/you/dev/cobot-sim/dev-server/stdio-bridge.js", "--url", "http://localhost:8090/api/cobot-sim/v1/mcp"]
      }
    }
  }
  ```

Then ask the model something like *"Look at the scene and move the green cube 10 cm to the left."*

### f) Talk to it like a real UR controller

```bash
# URScript (primary interface): one line or a whole def...end program
printf 'movej([0,-1.2,1.4,-1.77,-1.57,0], a=1.4, v=1.05)\n' | nc localhost 30002

# Dashboard server
nc localhost 29999
> robotmode
> unlock protective stop
> power off
```

### g) A mimik agent-kit agent

`examples/agent-kit-agent.js` drives the arm in natural language with **@mimik/agent-kit**, the library mimik agents use inside mimOE.

```bash
npm install @mimik/agent-kit
node examples/agent-kit-agent.js "Pick up the green cube and put it 10 cm to the left"
```

The LLM comes from `LLM_ENDPOINT` (any OpenAI-compatible endpoint with tool calling). By default it uses mimOE's local inference at `http://localhost:8083/mimik-ai/openai/v1/chat/completions`. See the top of the file for the other settings.

### h) Automated tests

```bash
npm test
```

The tests cover kinematics, the motion queue, pick and place, protective stops, the URScript interpreter, MCP over HTTP, the URScript and dashboard ports, and joint telemetry with the read-only MCP door and simulated wear (section 4b).

---

## 3. Several robots, several colours

Each instance has a name and colours. You can set them when the instance starts:

```bash
npm start -- --name "Cell A" --color teal
npm start -- --name "Cell B" --color safety_orange --body graphite
npm start -- --name "Cell C" --color "#7b4fd6"
```

You can also change them at any time:

- in the viewer, with the swatches at the top right (the name is editable in the panel);
- or through MCP: `npm run mcp -- call set_appearance accent_color=industrial_yellow name="Cell D"`.

The colour presets are `teal`, `ur_blue`, `safety_orange`, `signal_red`, `industrial_yellow`, `lime`, `violet`, `magenta`, `graphite` and `white`, or any hex colour. Body presets are `white`, `pearl`, `graphite` and `black`.

**Two instances on the same computer** need different ports. Use `serve` here, which skips rebuilding the viewer:

```bash
npm run serve -- --port 8091 --urscript-port 30012 --dashboard-port 29989 --name "Cell B" --color signal_red
```

Each port keeps its own saved state.

![Second instance in orange and graphite](docs/screenshot-cell-b.png)

---

## 3b. Camera tracking scene (for the "mimic" demo)

When a webcam has to follow the arm (for example, robot B copies what robot A does), switch the viewer to the tracking look:

```
http://localhost:8090/?scene=tracking&view=tracking&ui=0
```

You can also click **Camera tracking**, then **Tracking cam**, then **Hide panels**. Press `H` to bring the panels back.

- **Backdrop**: the background and table become one flat colour. Chroma green is the default; blue, gray, black and white are also available. There are no shadows, fog or props, and the lighting is even.
- **Joint markers**: five flat colour patches that all face the camera:
  - red: shoulder
  - yellow: elbow
  - blue: wrist 1
  - magenta: wrist 2
  - orange: tool
- **Tracking cam**: looks straight at the arm's plane (with the base at 0°), which makes the angles easy to measure.

![Camera tracking scene](docs/screenshot-tracking.png)

`examples/track_arm.py` (Python + OpenCV) finds the markers in webcam frames, estimates the shoulder, elbow and wrist-1 angles, and can drive a second robot to copy them:

```bash
pip install opencv-python numpy
python3 examples/track_arm.py --image screenshot.png          # test on a screenshot
python3 examples/track_arm.py                                  # live webcam
python3 examples/track_arm.py --follow http://<robot-B>:8090/api/cobot-sim/v1/mcp   # robot B mimics robot A
```

Tested on rendered frames, the estimates come within about 0.5° (shoulder), 2° (elbow) and 4.5° (wrist 1). Base rotation and wrists 2 and 3 can't be seen from a single front camera.

---

## 4. Run it on mimOE (the mimik way)

On mimOE the simulator runs as a **mim** and its MCP endpoint lives at `http://<device>:8083/api/cobot-sim/v1/mcp`. That's where other mimik agents (for example, an agent mim built with `@mimik/agent-kit`) connect, on the same device or across the mimik mesh.

1. **Install and start mimOE** (once). This is mimik's quick installer for macOS and Linux:

   ```bash
   curl -L https://raw.githubusercontent.com/mimik-mimOE/mimOE-SE/main/install-mimOE-ai.sh | bash
   ```

   When it finishes, mimOE answers at `http://localhost:8083`. If your mimOE asks for an MCM API key (shown in mimOE Studio → Settings), save it once:

   ```bash
   mkdir -p ~/.mimoe && echo 'MCM_API_KEY=<your key>' >> ~/.mimoe/mimoe-api-key.env
   ```

2. **Build the mim image** (webpack → ES5 bundle → mimOE image with mimik's `edge-ms-packager`):

   ```bash
   npm run mim:build          # creates mim/deploy/cobot-sim-v1-1.0.0.tar
   ```

3. **Deploy it** through the mimOE MCM API:

   ```bash
   npm run mim:deploy
   # name and colour for this device's robot:
   ROBOT_NAME="Cell A" ROBOT_COLOR=safety_orange npm run mim:deploy -- --redeploy
   ```

   Other settings: `MIMOE_URL` (default `http://localhost:8083`) and `MCM_API_KEY`.

4. **Open the 3D viewer against the mim on mimOE**:

   ```bash
   npm run build:viewer       # once
   npm run viewer:mimoe       # serves the viewer on :8090 and forwards API, URScript and dashboard to mimOE
   ```

5. **Test the tools on mimOE**: everything in section 2 works with `--url`:

   ```bash
   npm run mcp -- --url http://localhost:8083/api/cobot-sim/v1/mcp list
   npm run demo -- --url http://localhost:8083/api/cobot-sim/v1/mcp
   ```

6. **Deploy task-skills and connect the gesture detector** (the demo):

   ```bash
   cd task-skills
   npm run mim:build
   npm run mim:deploy          # finds the simulator at localhost:8083/api/cobot-sim/v1/mcp by itself
   ```

   When the gesture detector sees a pinch (or hears "grip"), it calls task-skills. Use this computer's IP if it runs on another machine:

   - plain HTTP: `POST http://<computer-ip>:8083/api/task-skills/v1/gesture/pick-place`. You get `200` when the move is done (about 9 s), or `409` if the arm is still busy, in which case ignore that pinch;
   - or MCP: endpoint `http://<computer-ip>:8083/api/task-skills/v1/mcp`, tool `gesture_pick_place`, no arguments.

   Quick check (the cube should move in the 3D view):

   ```bash
   curl -X POST http://localhost:8083/api/task-skills/v1/gesture/pick-place
   ```

   If it works on this computer but not from another machine, check that mimOE accepts network connections and that the firewall allows port 8083.

Before deploying, you can check that the bundle runs in Duktape, the JavaScript engine mimOE uses for mims:

```bash
pip install dukpy && python3 tools/duktape-check.py
```

---

## 4b. Joint telemetry and the maintenance demo (scenario 2)

A real UR controller reports each joint's motor current, torque and temperature. The simulator does the same, so a
monitoring agent can spot a joint that starts working harder (wear) before it fails.

### What the simulator offers

| | Where | Who uses it |
|---|---|---|
| **`get_joint_telemetry`** MCP tool | both MCP doors | per joint: `actual_current_a`, `target_current_a` (what a healthy joint needs for this pose, load and motion), `torque_nm`, `temperature_c`, angle, speed. Like RTDE's `actual_current` / `target_current` |
| **Read-only MCP door** `POST …/observe/mcp` | `http://<device>:8083/api/cobot-sim/v1/observe/mcp` | monitoring agents (the phone). Only tools that can't move or change the robot: telemetry, status, joint positions, TCP pose, scene, kinematics. Motion tools are neither listed nor callable there |
| **Full MCP door** `POST …/mcp` | unchanged | everything else (agents that control the arm, task-skills, scenario 1) |
| **Simulated wear** `GET/POST …/sim/wear` | simulator only, not an MCP tool | the maintenance panel in the viewer. Raises one joint's current like a worn bearing. Agents never see this setting, only the current it causes |

How the numbers are made: gravity load from the arm's pose and the gripper and payload, plus inertia and friction from
the planned motion, divided by each joint's torque constant. They're realistic in size for a UR5e-class arm, not a
calibrated model. Wear adds friction (more at speed) and heat.

### Run the maintenance demo

The **Maintenance demo** panel appears in the viewer only when you start the simulator in maintenance mode. Normal
runs (and scenario 1) never show it.

**Locally (no mimOE):**

```bash
npm run start:maintenance          # simulator + viewer on http://localhost:8090, wear panel on
```

**On mimOE** (deploy the updated mim once, then open the viewer in maintenance mode):

```bash
npm run mim:build
npm run mim:deploy -- --redeploy   # replaces the running cobot-sim with this version
npm run viewer:mimoe:maintenance   # viewer on :8090 with the wear panel, talking to the mim on mimOE
```

You can also add `?maintenance=1` to any viewer URL.

**In the panel:** pick a joint (J2 Shoulder is preselected), choose a wear level, then press **Set now** (jump) or
**Ramp over** (rise slowly over 30 s to 5 min; best for the demo). It shows the joint's actual vs expected current
and temperature live. **Reset all joints** makes the arm healthy again.

The monitoring side, the `joint-health` mim that runs on a phone, is in the
[mimoe-robot-demos](https://github.com/amit-singhs/mimoe-robot-demos) repo under `scenario-2-maintenance/`.

### Try it with curl

```bash
B=http://localhost:8083/api/cobot-sim/v1        # or http://localhost:8090/api/cobot-sim/v1 locally

# telemetry through the read-only door
curl -s -X POST $B/observe/mcp -H 'content-type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"get_joint_telemetry","arguments":{"joint":"shoulder"}}}'

# the read-only door refuses motion
curl -s -X POST $B/observe/mcp -H 'content-type: application/json' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"movej","arguments":{"q":[0,0,0,0,0,0]}}}'

# simulated wear: ramp the shoulder to 80 % over 2 minutes, read it, reset
curl -s -X POST $B/sim/wear -H 'content-type: application/json' -d '{"joint":"shoulder","ramp_to":80,"over_s":120}'
curl -s $B/sim/wear
curl -s -X POST $B/sim/wear -H 'content-type: application/json' -d '{"reset":true}'
```

---

## 5. What's in the box

```
cobot-sim/
├── core/              Simulation engine, shared by the mim, the viewer and the tests
│   └── src/           kinematics (FK + analytic IK), motion planner, gripper, collisions,
│                      command definitions (one per MCP tool), URScript interpreter,
│                      joint telemetry + simulated wear (telemetry.js)
├── mim/               The mimik mim: MCP server built with @mimik/mcp-kit
│   ├── src/           mimOE entry point (mimikModule.exports), routes, MCP tools
│   │                  (full door /mcp and read-only door /observe/mcp)
│   ├── config/        mimOE packaging (default.yml) and start settings (start.json)
│   └── scripts/       deploy.sh (MCM API: upload image, start mim)
├── viewer/            Three.js 3D viewer and control panel (Vite)
├── dev-server/        Local runtime: mimOE context emulation, URScript and dashboard ports, stdio bridge
├── tools/             MCP command line, demo, sequence runner, Duktape check, doc generator
├── examples/          sequences/, camera tracker (OpenCV), Python client, agent-kit agent,
│                      Claude Desktop config, curl and .http requests
└── docs/HOW-IT-WORKS.md   Architecture, robot model and every command explained
```

How the pieces fit together, and what every command does: **[docs/HOW-IT-WORKS.md](docs/HOW-IT-WORKS.md)**.
The mimik ecosystem in plain words, with a demo script: **[docs/MIMIK-EXPLAINED.md](docs/MIMIK-EXPLAINED.md)**.

---

## Troubleshooting

- **The browser shows "Simulator offline".** The server isn't running, or it's running on another port. Start it with `npm start` and check the URL it prints.
- **`EADDRINUSE` when starting.** Something is already using that port. Use `npm start -- --port 8091`. If 30002 or 29999 are busy, the simulator disables that interface and tells you; it keeps running.
- **A command returns `Error: Robot is in PROTECTIVE_STOP`.** The arm hit something. Call `unlock_protective_stop`, or press *Unlock* in the panel, then move away from the obstacle.
- **`movel passes too close to a singularity`.** As on a real UR, a straight line through a wrist singularity isn't possible. Use `movej`, or approach with a different tool orientation.
- **The viewer feels slow.** Close other GPU-heavy tabs. On laptops, plug in power so the browser can use the faster GPU.
- **Windows.** Everything works in PowerShell. Use `npm start -- --name "Cell A"` (double quotes), and replace `nc` with any TCP client such as `ncat`.

## License

MIT
