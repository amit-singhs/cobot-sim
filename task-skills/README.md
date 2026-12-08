# task-skills

High-level robot skills (**pick, place, move, stack, swap, rotate, arrange, gestures**) exposed as an MCP server, so a **small local LLM** can control a robot arm reliably.

It sits between the LLM agent and the robot's own MCP server:

```
 Local LLM agent (qwen3-1.7b, …)                    "pick the gray cylinder and place it on the orange cube"
        │  MCP: do_task / move_object / stack / …    one call, names only — no coordinates
        ▼
 task-skills  (this mim)                            understands names → plans every pose in code →
        │  adapter (cobot-sim | ur | your own)      runs the steps → waits → verifies → honest result
        ▼
 Robot MCP server                                   cobot-sim today, a real arm's driver tomorrow
```

## Why it exists

With only the raw robot tools, a small model has to do 3D geometry: approach heights, grip heights, stacking heights, yaw. It also takes "move accepted" as "move done". That's why it moved the arm in random directions, drove into the table, and then reported success.

task-skills moves all of that into deterministic code, the same way the simulator's **Run pick and place** button does it. The model only names what to do.

## Run it locally (with the simulator)

```bash
# terminal 1 — the simulator
cd ../cobot-sim && npm start                 # http://localhost:8090

# terminal 2 — task-skills
cd task-skills
npm install                                   # first time only
npm start                                     # MCP at http://localhost:8095/api/task-skills/v1/mcp
```

Everything runs offline, with no internet needed.

### The demo: gesture → pick and place

The simulator's default scene is one green cube. When the gesture component sees a **pinch** (or hears **"grip"**), it calls one tool:

```bash
npm run tool -- gesture_pick_place            # MCP tool, no arguments needed
curl -X POST http://localhost:8095/api/task-skills/v1/gesture/pick-place   # same thing, plain HTTP
```

Each call picks the cube from **wherever it is now** and puts it down at a new spot 8–14 cm away. It can be called again and again:

- it always re-reads where the cube is, even if someone moved it by hand;
- it stays inside a small demo area on the mat (`demo` in `src/config.js`), so it never wanders off;
- it avoids the last few spots, so it doesn't just bounce back and forth;
- if a move is still running, the next call returns **Busy** at once (HTTP 409) and nothing is queued.

One call takes about 9 seconds.

### More tasks (for the local-LLM part of the demo)

These need more objects on the table, so add some first:

```bash
cd .. && npm run mcp -- call spawn_object id=cube-2 size=0.04 color="#ff6a13" x=-0.30 y=0.30 yaw_deg=30
npm run mcp -- call spawn_object id=cylinder-1 shape=cylinder size=0.045 height=0.07 color="#8e9399" x=-0.55 y=-0.05
```

Then:

```bash
npm run task -- "pick the gray cylinder and place it on the orange cube"
npm run task -- "stack the orange and green cubes"
npm run task -- "swap the green cube and the cylinder"
npm run task -- "move the cylinder 10 cm to the left"
npm run task -- "rotate the green cube by 45 degrees"
npm run task -- "line up all objects in a row"
npm run task -- "put the orange cube left of the green cube"
npm run task -- "put it back where it was"
npm run task -- "move the arm up 5 cm"
npm run task -- "wave"
npm run task -- "go home"

npm run tool -- look                      # what is on the table
npm run tool -- status                    # busy? holding? last result?
npm run tool -- move_object object="green cube" destination="front right"
npm run tool -- list                      # all tools
```

MCP Inspector works too: Streamable HTTP, URL `http://localhost:8095/api/task-skills/v1/mcp`.

### Connect your agent

Point the agent's MCP endpoint at **task-skills** instead of the simulator, and use the prompt in [docs/AGENT-PROMPT.md](docs/AGENT-PROMPT.md). For a 1–3B model, start task-skills with the minimal toolset:

```bash
TOOLSET=minimal npm start
```

The model then sees only `do_task`, `look`, `status`, `stop` and `recover`. It forwards the user's sentence to `do_task`, and task-skills does the rest.

## Tools

| Tool | What it does |
|---|---|
| `do_task(request)` | Plain-English request → the right skill (rule-based, no LLM needed) |
| `look()` | Objects (name, colour, size, position, what's stacked on what), gripper position, named places |
| `pick(object)` | Pick up and hold; moves anything stacked on it out of the way first |
| `place(destination)` | Put down what's held (if nothing is held, moves the last object handled) |
| `move_object(object, destination \| direction+distance_cm)` | Pick and place in one go |
| `stack(objects, base?)` | Build a tower, bottom to top |
| `swap(object_a, object_b)` | Exchange places, using a free parking spot |
| `rotate_object(object, degrees)` | Turn in place (keeps it on whatever it stood on) |
| `arrange(objects?, pattern, location?, spacing_cm?)` | Line up in a row or column; clears blocked slots first |
| `move_arm(to \| direction+distance_cm)` | Home, above an object or place, or up/down/left/right/front/back; never drives into a surface |
| `gripper(open\|close)` | Opening while holding something releases it onto the surface below |
| `gesture(wave\|nod\|shake\|point\|present, object?)` | Expressive moves |
| `status()` / `stop()` / `recover()` | Progress and last result / cancel now / clear a protective stop and go home |
| `set_object`, `reset_memory` | Setup for arms without object sensing (`TOOLSET=full`) |

**Objects** can be named the way people say them: "gray cylinder", "the orange one", "the big cube", "cube 2", "it", "the cubes", "all".

**Destinations** can be:
- an object: "on the orange cube" (stacks on top of whatever pile is there);
- a place: left, right, front, back, center, front-left, back-right…;
- relative to an object: "left of the green cube", "next to cylinder-1";
- "where it was";
- coordinates: "x=-40 y=10" (cm).

Directions are as seen by a person facing the robot, and "front" is toward the viewer. A place that's occupied shifts to the nearest free spot that leaves room for the gripper, and the result says so.

## Safety and honesty

- **One task at a time.** While a skill runs, other motion requests return `Busy: "<task>" is in progress (step n: …)`. `look`, `status` and `stop` always work.
- **Other clients count too.** If the arm is being moved by another client (viewer panel, another agent), task-skills refuses to start.
- **`stop` cancels between steps and halts the arm immediately.** The cancelled task returns "Stopped on request".
- **Each motion is checked before the next one.** The skill waits until the arm has stopped and checks the safety state. If the simulator predicts a collision, the move is cancelled *before* contact.
- **Results are verified.**
  - After gripping, the gripper must detect the object.
  - After placing, the object must be within 2 cm of the target (on robots that can see objects).
  - Results start with **Done** only when that's true. Otherwise they say **Failed** and give the reason and the steps completed.
- **Reachability is checked before moving.** Targets outside the table area or out of reach are refused with an explanation.

## Replace the simulator with a real arm

The skills are robot-agnostic. Two adapters ship with it:

| Adapter | Uses | Objects from |
|---|---|---|
| `cobot-sim` (default) | the simulator's tools, including `get_scene` | the simulator (it can see) |
| `ur` | **only standard UR commands**: `movej`, `movel`, `get_tcp_pose`, `get_robot_status`, gripper open/close, `stop` | workcell memory (`config.js` → `ur-table`, or the `set_object` tool), updated after every move |

```bash
ROBOT_ADAPTER=ur WORKCELL=ur-table ROBOT_MCP_URL=http://<arm-driver>/mcp npm start
```

The `ur` adapter is tested against the simulator with no simulator extras, and its memory stays in step with the simulator's ground truth. Tool names can be remapped in the workcell (`adapter_options.tools`).

See **[docs/COMPATIBLE-ARMS.md](docs/COMPATIBLE-ARMS.md)** for the arms (makes and models) that fit, and what changes on real hardware.

## Configuration

| Variable | Default | Meaning |
|---|---|---|
| `ROBOT_MCP_URL` | `http://localhost:8090/api/cobot-sim/v1/mcp` | the robot's MCP endpoint |
| `ROBOT_ADAPTER` | `cobot-sim` | `cobot-sim` or `ur` |
| `WORKCELL` / `WORKCELL_JSON` | `cobot-sim` | table area, named places, heights, speeds, gripper, objects (see `src/config.js`) |
| `TOOLSET` | `standard` | `minimal` (small models), `standard`, `full` (adds setup tools) |
| `ROBOT_MCP_TOKEN` | – | bearer token for the robot's MCP server |

## Run on mimOE (as a mim)

```bash
npm run mim:build                         # webpack ES5 bundle + mimOE image (deploy/task-skills-v1-1.0.0.tar)
python3 tools/duktape-check.py            # optional: runs the bundle in Duktape (mimOE's JS engine)
ROBOT_MCP_URL=http://localhost:8083/api/cobot-sim/v1/mcp npm run mim:deploy
```

The MCP endpoint is then `http://<device>:8083/api/task-skills/v1/mcp`. The mim's execution time is set to 300 s so a long task (for example, arranging a row) can finish inside one call.

## Tests

```bash
npm test      # unit tests + live scenarios (live ones run when cobot-sim is up on :8090)
```

The live scenarios cover:
- the gray-cylinder-on-orange-cube request;
- swap, a three-high stack and a row arrangement;
- the busy lock and stop;
- the UR adapter run with only standard commands.

## Layout

```
src/
  index.js / app.js     mim entry + routes (POST /mcp, GET /status, GET /healthcheck)
  mcp.js                MCP tools (built with @mimik/mcp-kit)
  skills.js             the skills: plan → execute → verify
  intents.js            do_task: plain English → skill
  world.js colors.js    object names, colours, destinations, free-space search
  planner.js            grasp / place / travel geometry
  executor.js           operation lock, cancellation, wait-and-verify per motion
  adapters/             cobot-sim.js, ur.js (+ base.js interface)
  config.js             workcells
dev/server.js           local runner (mimOE-compatible context), port 8095
tools/cli.js            npm run task / npm run tool
docs/                   COMPATIBLE-ARMS.md, AGENT-PROMPT.md
```
