# The mimik ecosystem in plain words

## The five pieces

| Piece | What it is | Everyday comparison | In this project |
|---|---|---|---|
| **mimOE** | A small runtime you install on any device: laptop, edge box, robot PC or phone. It runs apps, local AI models, and lets devices find each other on the network. | The operating system of a phone | Runs on the machine that hosts the robot |
| **mim** | A small app deployed into mimOE. It gets its own URL: `http://<device>:8083/api/<name>/v1/...` | An app on that phone | `cobot-sim` is a mim |
| **MCP server** | A mim that exposes "tools" (actions with typed inputs) in the MCP standard, so any AI agent can use them. mimik's `@mimik/mcp-kit` builds this. | A remote control with labelled buttons | 28 tools: `movej`, `gripper_close`, `get_scene`, … |
| **Agent** | Another mim (built with mimik's `@mimik/agent-kit`) that talks to an LLM and presses the tool "buttons" to reach a goal. The LLM can run locally inside mimOE. | A person using the remote | `examples/agent-kit-agent.js` |
| **MCP gateway** (general idea) | One front door in front of many MCP servers. It provides one URL, a combined tool list, and a single place for login, logs and routing. | A universal remote | An agent that lists several robots' MCP URLs plays this role (see below) |

> Gateway note: "MCP gateway" is an industry term, not a product name I found in mimik's public docs. The closest mimik pieces are an agent with several `mcpEndpoints` (one per device) plus mimOE's discovery across devices. Ask your mimik contact whether a dedicated gateway component is planned.

## How a request flows

```
"Move the green cube 10 cm to the left"
        │
        ▼
 Agent mim (agent-kit) ──► local LLM in mimOE (/mimik-ai/openai/v1)
        │  decides: get_scene → gripper_open → move_to_position → gripper_close → …
        ▼  MCP over HTTP
 cobot-sim mim (mcp-kit)  http://laptop-A:8083/api/cobot-sim/v1/mcp
        │
        ▼
 Robot moves (simulated today; a real arm driver mim tomorrow, same tools)
```

The key message for a proposal: the agent doesn't care whether the tools belong to a simulator or a real UR arm. Swap the mim, keep the agent.

## A 10-minute demo script

**Act 1: a robot becomes an AI tool, on the device (3 min)**
1. Laptop A: mimOE with the `cobot-sim` mim (`npm run mim:deploy`) and the 3D view (`npm run viewer:mimoe`).
2. Open MCP Inspector at `http://laptop-A:8083/api/cobot-sim/v1/mcp` and run `move_joint` (`base`, `45`). The arm turns.
3. Point to make: *"One small mim turned a device into a set of tools any AI agent can use. There's no cloud in the loop."*

**Act 2: local AI drives it (3 min)**
1. Run the agent with mimOE's on-device LLM: `node examples/agent-kit-agent.js "Pick up the green cube and put it 10 cm to the left"`.
2. The activity panel shows each tool call tagged **MCP** as it happens.
3. Point to make: *"Planning and execution happen on the edge. It's private, fast, and keeps working offline."*

**Act 3: devices working together (4 min)**
1. Laptop B runs a second robot: `ROBOT_NAME="Cell B" ROBOT_COLOR=safety_orange npm run mim:deploy`.
2. **Mimic**:
   - Laptop A shows its arm in tracking mode: `?scene=tracking&view=tracking&ui=0`.
   - Laptop B's webcam watches that screen and runs `python3 examples/track_arm.py --follow http://laptop-B:8083/api/cobot-sim/v1/mcp`.
   - Move robot A with the panel or a sequence (`npm run sequence -- examples/sequences/wave.json`). Robot B copies it.
3. **Or coordinate**: give one agent both MCP URLs (`mcpEndpoints: [A, B]`) and ask it to hand a cube from cell A to cell B.
4. Point to make: *"Edge devices discover and use each other's capabilities directly, the way mimOE is designed to work."*

## Useful facts to quote

- mimOE answers on port **8083**. mims live under `/api/<mim>/v1/`, and local AI lives under `/mimik-ai/openai/v1`.
- The same `cobot-sim` code runs on mimOE (as a mim) and on a plain laptop (`npm start`). The laptop version emulates mimOE for development.
- The robot's state lives in the mim's own storage on the device, so nothing leaves the device.
