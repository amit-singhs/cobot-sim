# How cobot-sim works

This document explains the architecture, the robot model, how motions are executed, and every command the simulator understands. For setup and day-to-day use, see the [README](../README.md).

## Contents

1. [Architecture](#1-architecture)
2. [The robot being simulated](#2-the-robot-being-simulated)
3. [Coordinates and units](#3-coordinates-and-units)
4. [How a command becomes motion](#4-how-a-command-becomes-motion)
5. [Gripper and objects](#5-gripper-and-objects)
6. [Safety: collisions and protective stop](#6-safety-collisions-and-protective-stop)
7. [The mimik pieces: mim, mcp-kit, mimOE](#7-the-mimik-pieces-mim-mcp-kit-mimoe)
8. [Other interfaces: URScript port, dashboard, REST](#8-other-interfaces-urscript-port-dashboard-rest)
9. [The 3D viewer](#9-the-3d-viewer)
10. [Typical agent workflows](#10-typical-agent-workflows)
11. [Command reference (all MCP tools)](#11-command-reference-all-mcp-tools)

---

## 1. Architecture

```
  AI agent (mimik agent-kit, Claude, Cursor, any MCP client)
        │  MCP: JSON-RPC 2.0 over HTTP POST   /api/cobot-sim/v1/mcp
        ▼
 ┌──────────────────────────── cobot-sim mim ────────────────────────────┐
 │  mim/src/index.js   mimikModule.exports = (context, req, res) => …    │
 │  mim/src/app.js     routes: /mcp  /state  /status  /urscript  /health │
 │  mim/src/mcp.js     @mimik/mcp-kit McpServer, one tool per command    │
 │         │                                                             │
 │         ▼                                                             │
 │  core/  (pure JS, no dependencies)                                    │
 │    commands.js   28 commands: params, description, run()              │
 │    robot.js      motion queue, gripper, objects, collisions           │
 │    kinematics.js forward + analytic inverse kinematics (UR5e)         │
 │    trajectory.js trapezoidal velocity profiles                        │
 │    urscript.js   URScript parser/interpreter                          │
 │         │                                                             │
 │  state ⇄ context.storage  (mimOE key/value store, JSON)               │
 └───────────────────────────────────────────────────────────────────────┘
        ▲ GET /state (10 Hz)                         ▲ TCP 30002 / 29999
        │                                            │
  3D viewer (Three.js)                     UR-style clients (URScript, dashboard)
  evaluates the same core at 60 fps        via dev-server (local or proxy to mimOE)
```

The mim runs in two places, unchanged:

| | mimOE (production) | Local runtime (`npm start`) |
|---|---|---|
| What runs the mim | mimOE's JavaScript engine (Duktape), webpack ES5 bundle | Node.js, loading `mim/src/index.js` directly |
| `context.storage` | mimOE storage | JSON file in `.data/` |
| `context.http` | mimOE HTTP client | Compatible `fetch`-based client |
| MCP URL | `http://<device>:8083/api/cobot-sim/v1/mcp` | `http://localhost:8090/api/cobot-sim/v1/mcp` |
| Viewer | `npm run viewer:mimoe` (proxy) | served at `/` |

### Why the simulation needs no running loop

A mim on mimOE is serverless: it runs once per HTTP request and then stops. A simulator normally needs a loop that steps physics many times a second. cobot-sim avoids that:

- Every command is **planned completely when it arrives**: the start time, duration, every joint angle along the way, which object the gripper will catch, and where a released object lands.
- The plan is stored as a list of time-stamped **segments**. The robot's pose at any instant is a pure function `sampleAt(state, time)`.
- The mim only needs to store the state. Any later request (from an agent, or the viewer polling `/state`) evaluates the pose at "now".
- The viewer runs the *same* `sampleAt` at 60 frames per second, so motion is perfectly smooth and exactly what the controller computed, even when it polls the server only 10 times a second.

---

## 2. The robot being simulated

A 6-degree-of-freedom collaborative arm with the dimensions, limits and controller behaviour of a **Universal Robots UR5e**, and a **Robotiq 2F-85** style two-finger adaptive gripper.

| Joint | Name | Axis | Range | Max speed |
|---|---|---|---|---|
| 0 | base | vertical, at the centre of the base | ±360° | 180°/s |
| 1 | shoulder | horizontal | ±360° | 180°/s |
| 2 | elbow | parallel to shoulder | ±360° | 180°/s |
| 3 | wrist 1 | parallel to shoulder | ±360° | 180°/s |
| 4 | wrist 2 | perpendicular to wrist 1 | ±360° | 180°/s |
| 5 | wrist 3 | tool flange rotation | ±360° | 180°/s |

All joints are revolute. Joints 1, 2 and 3 are parallel, which is what gives UR arms their closed-form inverse kinematics (up to 8 solutions for one tool pose).

Standard Denavit–Hartenberg parameters (official UR5e values), with `T_i = Rz(θi)·Tz(d_i)·Tx(a_i)·Rx(α_i)`:

| i | d (m) | a (m) | α (rad) |
|---|---|---|---|
| 1 | 0.1625 | 0 | π/2 |
| 2 | 0 | −0.425 | 0 |
| 3 | 0 | −0.3922 | 0 |
| 4 | 0.1333 | 0 | π/2 |
| 5 | 0.0997 | 0 | −π/2 |
| 6 | 0.0996 | 0 | 0 |

Other figures:

- Reach: 850 mm.
- Payload: 5 kg.
- TCP: 160 mm out from the flange, between the finger pads.
- Gripper: 0–85 mm stroke, 20–150 mm/s, 20–235 N.
- Controller defaults are the URScript ones:
  - `movej`: a = 1.4 rad/s², v = 1.05 rad/s
  - `movel`: a = 1.2 m/s², v = 0.25 m/s
  - maximum TCP speed: 1 m/s

The 3D model is built in each link's own DH frame and positioned with the simulator's forward kinematics, so the picture always matches the numbers.

## 3. Coordinates and units

- **Base frame**: origin at the centre of the robot base on the table. **Z up**, and the table surface is `z = 0`. At home the arm reaches towards −X.
- **Units**: metres, radians and seconds. Some tools accept degrees; their parameters say so (`units: "deg"`, `yaw_deg`, `drx`, …).
- **TCP pose** `[x, y, z, rx, ry, rz]`: position plus a **rotation vector** (axis × angle), exactly like `get_actual_tcp_pose()` on a UR. Tools that take a pose also accept `orientation_format: "rpy_deg"`, so the last three numbers can be roll/pitch/yaw in degrees (`R = Rz(yaw)·Ry(pitch)·Rx(roll)`, UR's `rpy2rotvec` convention).
- **Tool frame**: tool Z points out of the gripper (approach direction), and the fingers open and close along tool Y.
- **Tool pointing straight down**: the rotation vector is `[π, 0, 0]` (≈ `[3.1416, 0, 0]`). With `move_to_position orientation:"down"` you never have to compute this yourself.
- **Named positions** (degrees): `home` [0, −90, 90, −90, −90, 0], `zero`, `upright`, `pick_ready`, `transport`.

## 4. How a command becomes motion

1. **Validation.** The robot must be powered on and in NORMAL safety status, there must be no queued protective stop, the queue must not be full (64 moves), and targets must be inside joint limits.
2. **Planning.** Planning starts from where the robot *will be* after everything already queued, just like statements in a URScript program.
   - **movej**: each joint's distance gives a trapezoidal profile with the requested `v` and `a`. The slowest joint sets the duration, and every joint follows the same normalised profile, so all joints start and stop together. `t` forces a duration (never faster than the joints can physically go).
   - **movel**: the TCP follows a straight line while orientation is slerped. The path is sampled every ~20 ms and solved with inverse kinematics, always choosing the solution nearest the previous sample. Then:
     - if any joint would exceed its speed limit (near a singularity), the move is slowed down;
     - if it would need more than 6× the limit, or the line leaves the workspace, the command is rejected with an explanation. A real UR would protective-stop in this case.
   - **Pose targets for movej**: inverse kinematics finds up to 8 configurations and picks the one closest to the current joints, unwrapping ±2π to avoid needless full turns.
3. **Collision scan.** The planned motion is sampled. If the arm, the gripper or the held object would touch the table, the base or an object, the segment is cut at that moment and marked with a fault (see §6).
4. **Queueing.** The segment starts when the previous one ends (or now, if the robot is idle). The tool answers immediately with `starts_in_s`, `duration_s`, the target joints and the TCP pose.
5. **Execution.** Time passes and the segment plays. `get_robot_status` reports `RUNNING`, the remaining time and the live joints. `stop` freezes the arm where it is and clears the queue.

The **speed slider** (`set_speed_slider`) scales speed by *f* and acceleration by *f²* for moves planned afterwards, like the slider on the teach pendant.

## 5. Gripper and objects

- `gripper_close` closes the fingers. When it starts closing, the simulator looks for an object between the pads. To be caught, the object must:
  - lie between the fingers along tool Y and fit the current opening;
  - overlap the pads along tool X and Z (pads are 22 × 38 mm).
- When an object is caught:
  - the fingers stop on it, so the final width equals the object's width;
  - `object_detected` becomes true, like the Robotiq status bit;
  - the object is centred between the pads and from then on moves with the gripper.
- Opening while holding something releases it. The object falls under gravity onto whatever is directly below (the table or another object's top), comes to rest upright, and keeps its yaw. This is how stacking works.
- The finger linkage is animated like a 2F-85: the pads stay parallel and the fingertips move on an arc.
- The gripper has to be **activated** after `power off`/`power on`, as with a real Robotiq (`gripper_activate` or `rq_activate()`).
- The default scene is the demo scene: one green 5 cm cube (`cube-1`) on the mat. Add more with `spawn_object`; `reset_simulation` brings back the single green cube.
- Objects are cubes or cylinders (`spawn_object`). `get_scene` lists them with position, yaw, top height and a suggested grasp.

## 6. Safety: collisions and protective stop

The model checks spheres placed along the elbow, wrists, flange, gripper body and fingertips, plus the held object's box, against:

- **the table** (z < 0);
- **the robot base** (a cylinder around the base axis);
- **every object on the table** (oriented boxes).

When a planned motion would collide:

- The motion still runs **up to the moment of contact**, then the robot enters **`PROTECTIVE_STOP`** and the rest of the queue is discarded. The motion tool's response warns about this in advance (`"warning": "PROTECTIVE STOP predicted after 0.84 s: Collision: gripper finger contacted the table surface."`).
- While stopped, motion commands fail with a clear message. `unlock_protective_stop` (or the dashboard command `unlock protective stop`) clears the stop. Move away from the obstacle afterwards.
- `power off` stops the arm and cancels every queued move. `power on` releases the brakes.

## 7. The mimik pieces: mim, mcp-kit, mimOE

- **mimOE** (mimik Operating Environment) is the on-device runtime. It hosts **mims**: small serverless JavaScript modules, each reachable under `http://<device>:8083/api/<mim>/v1/...`. mimOE also provides on-device AI inference (`/mimik-ai/openai/v1`) and discovery across the device mesh.
- **cobot-sim is a mim.**
  - `mim/src/index.js` exports the request handler through `mimikModule.exports`, which is how mimOE loads a mim.
  - webpack and Babel compile it into one ES5 file (`mim/build/index.js`) for mimOE's Duktape engine.
  - mimik's `@mimik/edge-ms-packager` turns it into an image (`mim/deploy/cobot-sim-v1-1.0.0.tar`).
  - `mim/scripts/deploy.sh` uploads the image (`POST /mcm/v1/images`) and starts it (`POST /mcm/v1/mims`) through the mimOE MCM API. The start settings in `mim/config/start.json` set `MCM.BASE_API_PATH=/cobot-sim/v1` and the robot's name and colours.
- **@mimik/mcp-kit** provides the MCP server (`McpServer`, `server.tool(...)`, `handleMcpRequest`). Every entry of `core/src/commands.js` is registered as a tool, with a JSON Schema for its parameters. (Schemas are given in mcp-kit's plain JSON Schema form: in mcp-kit 1.1.1 the zod-style helpers mark every field as required and drop enums and defaults.)
  - Tool errors come back as `isError: true` results with a readable message, so the LLM can correct itself.
  - Missing or wrongly typed required parameters are rejected by mcp-kit with JSON-RPC error `-32602`.
- **@mimik/agent-kit** is mimik's agent library. Its `Agent` talks to MCP servers over plain HTTP POST, which is exactly what this mim serves. An agent mim on the same or another mimOE node only needs:

  ```js
  new Agent({ ..., mcpEndpoints: ['http://<robot-device>:8083/api/cobot-sim/v1/mcp'], httpClient: global.http })
  ```

  `examples/agent-kit-agent.js` shows this, running in Node.
- **State on mimOE.** The whole simulator state is one JSON document (a few kB) kept in `context.storage` under the key `cobot-sim-state`. Requests that change it are serialised, so overlapping calls never lose updates.

## 8. Other interfaces: URScript port, dashboard, REST

These are provided by the local runtime (`dev-server/server.js`). In `viewer:mimoe` proxy mode they forward to the mim on mimOE.

| Interface | Address | What it does |
|---|---|---|
| URScript | TCP 30002 | Send a single line, or a whole `def name(): … end` program, as you would to a UR's primary/secondary interface. The program is run with `run_urscript`. |
| Dashboard | TCP 29999 | Text commands with UR-style replies: `power on`, `power off`, `brake release`, `unlock protective stop`, `stop`, `pause`, `play`, `robotmode`, `safetystatus`, `running`, `programstate`, `get robot model`, `get serial number`, `polyscopeVersion`, `is in remote control`, `quit`. |
| `GET /api/cobot-sim/v1/state` | HTTP | Full simulator state plus server time. `?since=<rev>` returns `{unchanged:true}` if nothing changed. Used by the viewer. |
| `GET /api/cobot-sim/v1/status` | HTTP | Same content as `get_robot_status`. |
| `POST /api/cobot-sim/v1/urscript` | HTTP | Body: URScript text (or `{"script": "…"}`). |
| `GET /api/cobot-sim/v1/healthcheck` | HTTP | Liveness. |

### URScript subset

- **Motion and program control**: `movej(q|pose, a, v, t, r)`, `movel(pose|q, a, v, t, r)`, `movep` (treated as `movel`), `sleep(t)`, `stopj`/`stopl`/`halt`, `sync()`, `textmsg(...)`/`popup(...)`, `set_speed_slider(f)`.
- **Poses and kinematics**: `get_actual_tcp_pose()`, `get_actual_joint_positions()`, `get_forward_kin(q)`, `get_inverse_kin(pose, qnear)`, `pose_trans`, `pose_add`, `pose_inv`.
- **Maths**: `d2r`, `r2d`, `sqrt`, `sin`, `cos`, `norm`, `pi`.
- **Language**: variables (`local`/`global`), `+ - * /`, `True`/`False`, `#` comments, `def … end`.
- **Robotiq URCap**:
  - `rq_activate[_and_wait]()`, `rq_open[_and_wait]()`, `rq_close[_and_wait]()`
  - `rq_move[_and_wait](0..255)`, `rq_move[_and_wait]_mm(mm)`
  - `rq_set_speed_norm(%)`, `rq_set_force_norm(%)`, `rq_set_speed(0..255)`, `rq_set_force(0..255)`
  - `rq_is_object_detected()`, `rq_current_pos()`

Flow control (`if`, `while`, threads) isn't supported; send straight-line programs. The whole program is parsed before anything runs. If a statement fails at run time (for example, an unreachable pose), **none** of that program's motions are kept.

## 9. The 3D viewer

- **Rendering**: Three.js `MeshPhysicalMaterial` everywhere:
  - clear-coated white paint with a subtle roughness texture;
  - satin dark actuator housings with bearing seams;
  - glossy accent caps;
  - anisotropic brushed aluminium on the gripper;
  - rubber finger pads with ridges.
- **Lighting**: image-based lighting from a studio environment, a warm key light with 4K soft shadows, cool rim and fill lights, ACES filmic tone mapping and multisampled anti-aliasing.
- **Backdrop**: a single uniform colour, with no props behind the arm.
- **Camera tracking mode** (`?scene=tracking`):
  - the backdrop and table are one flat chroma colour, drawn unlit so the colour is exactly uniform;
  - shadows, fog and glossy highlights are off;
  - five flat marker patches show the joint axes (shoulder and elbow as discs on the front faces, wrist 1, wrist 2 and the tool as bands) so a single front camera sees all of them;
  - the *Tracking cam* preset looks straight at the arm's plane.
  
  `examples/track_arm.py` turns the markers into joint angles.
- **Geometry**: lathed profiles with filleted edges so highlights roll off the way they do on cast parts.
- **Sync**: the viewer polls `/state` every 120 ms, estimates the clock offset to the server from the round trip, and renders `sampleAt(state, serverNow)` every frame.
- **Planned path**: the dashed line is the TCP path of the queued moves, computed from the same segments.
- **Control panel**: the panel uses the same MCP tools as an agent (tagged as *Panel* in the activity list), so nothing in the UI bypasses the controller.
- **Appearance**: stored in the robot state, so every viewer of that instance shows the same colours. The UI accent follows the robot's cap colour.

## 10. Typical agent workflows

**Pick and place** (what `npm run demo` does; the demo scene has only the green cube, so it adds `cube-2` first):

```
spawn_object id=cube-2 size=0.04 x=-0.30 y=0.30 yaw_deg=30
get_scene                                   → cube-1 at [-0.45, 0.18, 0.025], cube-2 top_z 0.04
gripper_open
move_to_position x=-0.45 y=0.18 z=0.175 orientation=down motion=joint     (approach above)
move_to_position x=-0.45 y=0.18 z=0.027 orientation=down speed=0.15       (straight down)
gripper_close                               → object_detected: true, grasped_object: cube-1
move_relative dz=0.15                                                     (lift)
move_to_position x=-0.30 y=0.30 z=0.185 orientation=down yaw_deg=30 motion=joint
move_to_position x=-0.30 y=0.30 z=0.068 orientation=down yaw_deg=30 speed=0.1
gripper_open                                → cube-1 rests on cube-2
move_relative dz=0.12
move_to_named_position name=home
```

**Recovering from a collision:**

```
get_robot_status            → safety_status: PROTECTIVE_STOP, fault: "Collision: gripper finger contacted the table surface."
unlock_protective_stop
move_relative dz=0.1
```

**Waiting for a motion.** Motion tools return immediately. Poll `get_robot_status` until `is_moving` is false and `queued_moves` is 0, or use `time_to_idle_s`.

---

## 11. Command reference (all MCP tools)

This section is generated from `core/src/commands.js` by `node tools/gen-command-reference.js`. Results are real outputs of the simulator, starting from the home position.

### Robot information

#### `get_robot_info`

Describe the robot: model, 6 degrees of freedom, joint names and limits, DH parameters, reach, payload, gripper specs, coordinate conventions and named positions. Call this first to learn how to command the arm.

_No parameters._

#### `get_robot_status`

Current robot state: mode (IDLE/RUNNING/POWER_OFF), safety status (NORMAL/PROTECTIVE_STOP), whether it is moving, queued moves and time until idle, joint angles, TCP pose and gripper state (width, object detected, held object).

_No parameters._

Example arguments:

```json
{}
```

Example result:

```json
{
  "robot": "Cobot-1",
  "model": "UR5e-class 6-axis cobot",
  "robot_mode": "IDLE",
  "safety_status": "NORMAL",
  "fault": null,
  "is_moving": false,
  "queued_moves": 0,
  "time_to_idle_s": 0,
  "predicted_protective_stop": null,
  "speed_slider": 1,
  "joints_rad": [0, -1.5708, 1.5708, -1.5708, -1.5708, 0],
  "joints_deg": [0, -90, 90, -90, -90, 0],
  "tcp_pose": [-0.4919, -0.1333, 0.3279, 2.2214, 2.2214, 0],
  "tcp_rpy_deg": [180, 0, 90],
  "gripper": {
    "activated": true,
    "width_mm": 85,
    "position_0_255": 0,
    "object_detected": false,
    "holding": null,
    "speed_pct": 60,
    "force_pct": 50
  }
}
```

#### `get_joint_positions`

Actual joint angles (URScript get_actual_joint_positions). Order: base, shoulder, elbow, wrist1, wrist2, wrist3.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `units` | string (`rad`, `deg`) | no (default `"rad"`) | Units of the returned angles. |

#### `get_tcp_pose`

Actual TCP pose (URScript get_actual_tcp_pose): [x, y, z, rx, ry, rz] in metres + rotation vector, plus the same orientation as roll/pitch/yaw in degrees.

_No parameters._

### Motion

#### `movej`

Joint-space move (URScript movej). Give either q (6 joint angles) or pose (TCP target, solved with inverse kinematics near the current configuration). All joints start and stop together. Queued after any running motion.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `q` | number[6] | no | Target joint angles [base, shoulder, elbow, wrist1, wrist2, wrist3]. |
| `pose` | number[6] | no | Alternative to q: TCP target [x, y, z, rx, ry, rz] (metres + orientation, see orientation_format). |
| `units` | string (`rad`, `deg`) | no (default `"rad"`) | Units of q. |
| `orientation_format` | string (`rotvec`, `rpy_deg`, `rpy_rad`) | no (default `"rotvec"`) | How to read pose[3..5]: "rotvec" = UR rotation vector [rx,ry,rz] in rad (native UR format), "rpy_deg"/"rpy_rad" = roll, pitch, yaw (R = Rz(yaw)·Ry(pitch)·Rx(roll)). |
| `a` | number | no | Acceleration (movej: rad/s², default 1.4; movel: m/s², default 1.2). |
| `v` | number | no | Joint speed in rad/s (default 1.05, max 3.14). |
| `t` | number | no | Optional move duration in seconds; overrides a and v (like URScript t=). |

Example arguments:

```json
{"q":[0,-90,90,-90,-90,0],"units":"deg"}
```

Example result:

```json
{
  "accepted": true,
  "motion_id": 1,
  "type": "movej",
  "starts_in_s": 0,
  "duration_s": 0.02,
  "queue_length": 1,
  "target_joints_deg": [0, -90, 90, -90, -90, 0],
  "target_tcp_pose": [-0.4919, -0.1333, 0.3279, 2.2214, 2.2214, 0]
}
```

#### `movel`

Linear move in tool space (URScript movel): the TCP travels in a straight line to the target pose while orientation is interpolated. Use for precise approach/retreat (e.g. descending onto an object). Fails with an explanation if the line leaves the workspace or crosses a singularity.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `pose` | number[6] | yes | TCP target [x, y, z, rx, ry, rz] in the base frame. |
| `orientation_format` | string (`rotvec`, `rpy_deg`, `rpy_rad`) | no (default `"rotvec"`) | How to read pose[3..5]: "rotvec" = UR rotation vector [rx,ry,rz] in rad (native UR format), "rpy_deg"/"rpy_rad" = roll, pitch, yaw (R = Rz(yaw)·Ry(pitch)·Rx(roll)). |
| `a` | number | no | Acceleration (movej: rad/s², default 1.4; movel: m/s², default 1.2). |
| `v` | number | no | TCP speed in m/s (default 0.25, max 1.0). |
| `t` | number | no | Optional move duration in seconds; overrides a and v (like URScript t=). |

Example arguments:

```json
{"pose":[-0.45,0.18,0.2,3.1416,0,0]}
```

Example result:

```json
{
  "accepted": true,
  "motion_id": 1,
  "type": "movel",
  "starts_in_s": 0,
  "duration_s": 1.779,
  "queue_length": 1,
  "target_joints_deg": [-37.77, -90.61, 109.64, -109.03, -90, 52.23],
  "target_tcp_pose": [-0.45, 0.18, 0.2, -3.1416, 0, 0]
}
```

#### `move_to_position`

Convenience move: put the TCP at (x, y, z) in metres. orientation "keep" keeps the current tool orientation; "down" points the gripper straight down (best for picking from the table), optionally rotated by yaw_deg about vertical. motion "linear" (movel) or "joint" (movej).

| Parameter | Type | Required | Description |
|---|---|---|---|
| `x` | number | yes | Target X in metres (base frame). |
| `y` | number | yes | Target Y in metres (base frame). |
| `z` | number | yes | Target Z in metres above the table. |
| `orientation` | string (`keep`, `down`) | no (default `"keep"`) | Tool orientation at the target. |
| `yaw_deg` | number | no | Gripper rotation about vertical when orientation is "down" (fingers close along the rotated Y axis). Default: keep current yaw. |
| `motion` | string (`linear`, `joint`) | no (default `"linear"`) | linear = straight line (movel), joint = joint-space (movej). |
| `speed` | number | no | Speed: m/s for linear (default 0.25), rad/s for joint (default 1.05). |

Example arguments:

```json
{"x":-0.45,"y":0.18,"z":0.15,"orientation":"down","motion":"joint"}
```

Example result:

```json
{
  "accepted": true,
  "motion_id": 1,
  "type": "movej",
  "starts_in_s": 0,
  "duration_s": 1.372,
  "queue_length": 1,
  "target_joints_deg": [-37.77, -87.76, 114.69, -116.92, -90, -37.77],
  "target_tcp_pose": [-0.45, 0.18, 0.15, 2.2214, 2.2214, 0]
}
```

#### `move_relative`

Move the TCP relative to where it will be after queued motions. Offsets in metres (dx, dy, dz) and degrees (drx, dry, drz), expressed in the base frame or the tool frame (tool Z = approach direction, so dz>0 in tool frame moves "forward" into the gripper direction).

| Parameter | Type | Required | Description |
|---|---|---|---|
| `dx` | number | no (default `0`) | Offset along X in metres. |
| `dy` | number | no (default `0`) | Offset along Y in metres. |
| `dz` | number | no (default `0`) | Offset along Z in metres. |
| `drx` | number | no (default `0`) | Rotation about X in degrees. |
| `dry` | number | no (default `0`) | Rotation about Y in degrees. |
| `drz` | number | no (default `0`) | Rotation about Z in degrees. |
| `frame` | string (`base`, `tool`) | no (default `"base"`) | Frame the offsets are expressed in. |
| `motion` | string (`linear`, `joint`) | no (default `"linear"`) | linear (movel) or joint (movej). |
| `speed` | number | no | m/s for linear, rad/s for joint. |

Example arguments:

```json
{"dz":0.1}
```

Example result:

```json
{
  "accepted": true,
  "motion_id": 1,
  "type": "movel",
  "starts_in_s": 0,
  "duration_s": 0.608,
  "queue_length": 1,
  "target_joints_deg": [0, -88.25, 73.44, -75.2, -90, 0],
  "target_tcp_pose": [-0.4919, -0.1333, 0.4279, -2.2214, -2.2214, 0]
}
```

#### `move_joint`

Rotate a single joint (others stay put). joint is 0-5 or base/shoulder/elbow/wrist1/wrist2/wrist3. angle is absolute, or a delta when relative=true.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `joint` | string or integer | yes | Joint index 0-5 or name (base, shoulder, elbow, wrist1, wrist2, wrist3). |
| `angle` | number | yes | Target angle (or delta if relative). |
| `relative` | boolean | no (default `false`) | Treat angle as an offset from the current angle. |
| `units` | string (`deg`, `rad`) | no (default `"deg"`) | Units of angle. |
| `v` | number | no | Joint speed in rad/s (default 1.05, max 3.14). |
| `a` | number | no | Acceleration (movej: rad/s², default 1.4; movel: m/s², default 1.2). |

Example arguments:

```json
{"joint":"base","angle":30}
```

Example result:

```json
{
  "accepted": true,
  "motion_id": 1,
  "type": "movej",
  "starts_in_s": 0,
  "duration_s": 1.223,
  "queue_length": 1,
  "target_joints_deg": [30, -90, 90, -90, -90, 0],
  "target_tcp_pose": [-0.3593, -0.3614, 0.3279, 1.5708, 2.7207, 0]
}
```

#### `move_to_named_position`

Joint move to a stored position: home (tool down, ready), zero (all joints 0, arm stretched horizontally), upright (arm pointing straight up), pick_ready, transport.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `name` | string (`home`, `zero`, `upright`, `pick_ready`, `transport`) | yes | Named position. |
| `v` | number | no | Joint speed in rad/s (default 1.05, max 3.14). |
| `a` | number | no | Acceleration (movej: rad/s², default 1.4; movel: m/s², default 1.2). |

Example arguments:

```json
{"name":"home"}
```

Example result:

```json
{
  "accepted": true,
  "motion_id": 1,
  "type": "movej",
  "starts_in_s": 0,
  "duration_s": 0.02,
  "queue_length": 1,
  "target_joints_deg": [0, -90, 90, -90, -90, 0],
  "target_tcp_pose": [-0.4919, -0.1333, 0.3279, 2.2214, 2.2214, 0]
}
```

#### `stop`

Stop immediately (URScript stopj/stopl): the arm halts where it is and all queued moves are cancelled.

_No parameters._

#### `sleep`

Insert a pause into the motion queue (URScript sleep).

| Parameter | Type | Required | Description |
|---|---|---|---|
| `seconds` | number | yes | Pause length in seconds (max 120). |

Example arguments:

```json
{"seconds":1}
```

Example result:

```json
{
  "accepted": true,
  "motion_id": 1,
  "type": "sleep",
  "starts_in_s": 0,
  "duration_s": 1
}
```

#### `set_speed_slider`

Set the global speed scaling (teach-pendant speed slider), 0.01-1.0. Applies to motions planned after the call.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `fraction` | number | yes | Speed fraction 0.01-1.0 (1.0 = 100%). |

Example arguments:

```json
{"fraction":0.5}
```

Example result:

```json
{
  "speed_slider": 0.5
}
```

### Gripper

#### `gripper_activate`

Activate the Robotiq-style gripper (rq_activate). Required after power-up; the gripper does a full open/close calibration.

_No parameters._

#### `gripper_open`

Open the gripper fully (85 mm). Releases any held object, which drops onto whatever is below it.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `speed_pct` | number | no | Finger speed 0-100% (20-150 mm/s). |
| `force_pct` | number | no | Grip force 0-100% (20-235 N). |

#### `gripper_close`

Close the gripper. If an object is between the finger pads the fingers stop on it, object_detected becomes true and the object moves with the gripper.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `speed_pct` | number | no | Finger speed 0-100% (20-150 mm/s). |
| `force_pct` | number | no | Grip force 0-100% (20-235 N). |

Example arguments:

```json
{"force_pct":40}
```

Example result:

```json
{
  "accepted": true,
  "type": "gripper",
  "object_detected": false,
  "motion_id": 1,
  "starts_in_s": 0,
  "duration_s": 0.867,
  "final_width_mm": 0,
  "queue_length": 1
}
```

#### `gripper_move`

Move the fingers to an opening width in mm (0-85), or to a Robotiq position register value 0-255 (0 = open, 255 = closed).

| Parameter | Type | Required | Description |
|---|---|---|---|
| `width_mm` | number | no | Target opening between the pads in mm (0-85). |
| `position` | number | no | Alternative: Robotiq position 0-255. |
| `speed_pct` | number | no | Finger speed 0-100%. |
| `force_pct` | number | no | Grip force 0-100%. |

Example arguments:

```json
{"width_mm":40}
```

Example result:

```json
{
  "accepted": true,
  "type": "gripper",
  "object_detected": false,
  "motion_id": 1,
  "starts_in_s": 0,
  "duration_s": 0.459,
  "final_width_mm": 40,
  "queue_length": 1
}
```

#### `set_gripper_settings`

Set default gripper speed and force (rq_set_speed_norm / rq_set_force_norm) used by later gripper commands.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `speed_pct` | number | no | 0-100%. |
| `force_pct` | number | no | 0-100%. |

### Kinematics

#### `forward_kinematics`

Compute the TCP pose for a joint configuration without moving (URScript get_forward_kin).

| Parameter | Type | Required | Description |
|---|---|---|---|
| `q` | number[6] | yes | Joint angles (6). |
| `units` | string (`rad`, `deg`) | no (default `"rad"`) | Units of q. |

Example arguments:

```json
{"q":[0,-90,90,-90,-90,0],"units":"deg"}
```

Example result:

```json
{
  "pose": [-0.4919, -0.1333, 0.3279, 2.2214, 2.2214, 0],
  "rpy_deg": [180, 0, 90]
}
```

#### `inverse_kinematics`

Compute joint angles that reach a TCP pose without moving (URScript get_inverse_kin). Returns the solution closest to the current configuration plus how many of the up to 8 solutions exist.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `pose` | number[6] | yes | TCP pose [x, y, z, rx, ry, rz]. |
| `orientation_format` | string (`rotvec`, `rpy_deg`, `rpy_rad`) | no (default `"rotvec"`) | How to read pose[3..5]: "rotvec" = UR rotation vector [rx,ry,rz] in rad (native UR format), "rpy_deg"/"rpy_rad" = roll, pitch, yaw (R = Rz(yaw)·Ry(pitch)·Rx(roll)). |

Example arguments:

```json
{"pose":[-0.45,0.18,0.2,3.1416,0,0]}
```

Example result:

```json
{
  "reachable": true,
  "solutions_found": 8,
  "best_joints_rad": [-0.65913, -1.58137, 1.91349, -1.90292, -1.5708, 0.91167],
  "best_joints_deg": [-37.77, -90.61, 109.64, -109.03, -90, 52.23],
  "all_solutions_deg": [
    [-37.8, -90.6, 109.6, -109, -90, 52.2],
    [-37.8, 12.5, 250.4, 7.1, -90, 52.2],
    [-37.8, -64.5, 77.2, 77.3, -270, -127.8],
    [174.2, -189.1, 77.2, 21.9, -90, -95.8],
    [-37.8, 9.1, -77.2, -201.9, -270, -127.8],
    [174.2, -192.5, 109.6, -187.1, 90, 84.2],
    [174.2, -89.4, 250.4, -71, 90, 84.2],
    [174.2, -115.5, -77.2, -257.3, -90, -95.8]
  ]
}
```

### Programs

#### `run_urscript`

Execute a URScript program (subset) exactly as you would send it to a real UR controller on port 30002. Supported: movej, movel, movep, sleep, stopj/stopl, textmsg, set_speed_slider, get_inverse_kin, pose_trans, pose_add, d2r/r2d, variables, def/end, and Robotiq URCap calls rq_activate[_and_wait], rq_open[_and_wait], rq_close[_and_wait], rq_move[_and_wait](0-255), rq_move[_and_wait]_mm(mm), rq_set_speed_norm, rq_set_force_norm.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `script` | string | yes | URScript source, e.g. "movej([0,-1.57,1.57,-1.57,-1.57,0], a=1.4, v=1.05)\nrq_close_and_wait()". |

Example arguments:

```json
{"script":"movej([0, -1.57, 1.57, -1.57, -1.57, 0], a=1.4, v=1.05)\nrq_close_and_wait()"}
```

Example result:

```json
{
  "program_ok": true,
  "statements": 2,
  "queued_actions": 2,
  "messages": [],
  "time_to_complete_s": 0.915,
  "steps": [
    {
      "line": 1,
      "call": "movej",
      "duration_s": 0.048
    },
    {
      "line": 2,
      "call": "rq_close_and_wait",
      "duration_s": 0.867
    }
  ],
  "final_joints_deg": [0, -89.95, 89.95, -89.95, -89.95, 0]
}
```

### Scene

#### `get_scene`

List the objects on the table (id, shape, size, colour, position, yaw, top height) with a suggested grasp for each. Use the positions to plan pick and place.

_No parameters._

#### `spawn_object`

Place a new object on the table (or on top of another object at that x, y). Robot must be idle.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `x` | number | yes | X position in metres. |
| `y` | number | yes | Y position in metres. |
| `shape` | string (`cube`, `cylinder`) | no (default `"cube"`) | Object shape. |
| `size` | number | no (default `0.05`) | Edge length (cube) or diameter (cylinder) in metres, 0.01-0.08. |
| `height` | number | no | Height in metres (default: size for cubes, 1.4×size for cylinders). |
| `yaw_deg` | number | no (default `0`) | Rotation about vertical. |
| `color` | string | no | Hex colour like "#ff6a13". |
| `id` | string | no | Optional unique id. |

Example arguments:

```json
{"x":-0.35,"y":-0.25,"shape":"cube","size":0.04,"color":"#d7263d"}
```

Example result:

```json
{
  "id": "cube-2-625",
  "shape": "cube",
  "size": [0.04, 0.04, 0.04],
  "color": "#d7263d",
  "p": [-0.35, -0.25, 0.02],
  "q": [0, 0, 0, 1]
}
```

#### `remove_object`

Remove an object from the scene by id.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `id` | string | yes | Object id from get_scene. |

#### `reset_simulation`

Reset the robot to home, clear faults and the queue, and restore the default scene. Appearance (name/colours) is kept.

_No parameters._

### Safety and power

#### `unlock_protective_stop`

Clear a PROTECTIVE_STOP after a collision (dashboard "unlock protective stop"). Move the arm away from the obstacle afterwards.

_No parameters._

#### `power`

Power the arm on or off (dashboard "power on"/"power off" + brake release). Powering off cancels motion and deactivates the gripper.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `action` | string (`on`, `off`) | yes | on or off. |

Example arguments:

```json
{"action":"on"}
```

Example result:

```json
{
  "power": "on",
  "cancelled_moves": 0
}
```

### Appearance

#### `set_appearance`

Change how this simulated robot looks in the 3D view so several instances can be told apart: accent colour of the joint caps, body colour and display name. Colours accept a preset name or a hex value.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `accent_color` | string | no | Joint-cap colour: teal, ur_blue, safety_orange, signal_red, industrial_yellow, lime, violet, magenta, graphite, white or hex like "#ff6a13". |
| `body_color` | string | no | Arm body colour: white, pearl, graphite, black or hex. |
| `name` | string | no | Display name, e.g. "Cell A". |

Example arguments:

```json
{"accent_color":"safety_orange","name":"Cell B"}
```

Example result:

```json
{
  "appearance": {
    "name": "Cell B",
    "accent": "#ff6a13",
    "body": "#eeeeeb"
  }
}
```

### Other

#### `get_joint_telemetry`

Motor telemetry per joint, like a real UR controller reports over RTDE: actual and target (expected) current in A, torque in Nm, temperature in °C, plus angle and speed. A healthy joint draws about its target current; a gap that keeps growing means extra friction (wear). Read-only. Optionally pass one joint.

| Parameter | Type | Required | Description |
|---|---|---|---|
| `joint` | string | no | Only this joint: base, shoulder, elbow, wrist1, wrist2, wrist3 (or 0-5). Leave out for all six. |

