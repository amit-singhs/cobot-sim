# Robot arms that can replace the simulator

task-skills never talks to an arm directly. It talks to the arm's **MCP server** through an **adapter** (`src/adapters/`). Swapping the simulator for a real arm means two things:

1. Run an MCP server for the real arm. It's a small driver that turns MCP tool calls into the arm's own commands.
2. Point task-skills at it: `ROBOT_MCP_URL=…`, plus `ROBOT_ADAPTER=ur` and `WORKCELL=…`.

The skills, the LLM agent and the prompts stay exactly the same.

## What the arm must be able to do

| Need | Why |
|---|---|
| 6 axes (or 7) with Cartesian pose control | the skills position the tool in metres and degrees |
| Joint move and straight-line move commands | travel (`movej`) and precise approach and retreat (`movel`) |
| Readable tool pose and joint angles, plus a "moving / idle" status | every step waits for the arm and checks where it ended up |
| A safety state (normal / protective stop) | so failures are reported honestly |
| A parallel gripper with open, close and "object detected" | grasp verification |
| Optional: inverse-kinematics query | reach check before moving (skipped if missing) |

The simulator's MCP tools are the reference contract: `movej`, `movel`, `get_robot_status`, `get_tcp_pose`, `get_joint_positions`, `gripper_open`, `gripper_close`, `gripper_move`, `stop`, and optionally `inverse_kinematics`, `unlock_protective_stop` and `run_urscript`. If a real arm's MCP server uses other tool names, map them in the workcell's `adapter_options.tools`; no code change is needed.

## Tier 1: same command set (works with the `ur` adapter as is)

These arms speak **URScript**, the language the simulator copies: `movej`, `movel`, `get_actual_tcp_pose`, `get_inverse_kin`, `stopj`, plus the dashboard server. An MCP server for them is a thin pass-through. The simulator models the **UR5e/UR7e + Robotiq 2F-85** most closely.

| Make | Models | Notes |
|---|---|---|
| Universal Robots, e-Series | UR3e, **UR5e / UR7e**, UR10e / UR12e, UR16e | The UR5e is now sold as the UR7e, and the UR10e as the UR12e (same arms, higher rated payload). The UR5e/UR7e has the same 850 mm reach and kinematics as the simulator. |
| Universal Robots, UR Series | UR8 Long, UR15, UR18, UR20, UR30 | Same URScript. Longer reach or higher payload: widen `workspace` in the workcell. |
| Universal Robots, CB3 (older) | UR3, UR5, UR10 | URScript and the same ports. Kinematics differ slightly; the skills use the arm's own IK, so this is fine. |

Grippers for these arms (Robotiq URCap functions `rq_open`, `rq_close`, `rq_move`, `rq_is_object_detected`):

| Gripper | Stroke | Set in workcell |
|---|---|---|
| Robotiq 2F-85 (simulated) | 85 mm | `gripper.stroke_mm: 85` |
| Robotiq 2F-140 | 140 mm | `gripper.stroke_mm: 140`, update `tcp_to_fingertip_m` |
| Robotiq Hand-E | 50 mm | `gripper.stroke_mm: 50`, update `tcp_to_fingertip_m` |

## Tier 2: same concepts, different command names (need a small adapter or MCP wrapper)

These cobots have the same motion primitives (joint move, linear move, tool pose, gripper I/O), so a wrapper exposing the tool contract above makes them work with the `ur` adapter. You could also write a native adapter (one file, about 150 lines, like `adapters/ur.js`).

| Make | Models | Native commands |
|---|---|---|
| Doosan Robotics | M, H, A and E series | DRL `movej` / `movel`, `get_current_posx` |
| Techman Robot | TM5, TM12, TM14 | TMscript `PTP` / `Line` |
| UFACTORY | xArm 5/6/7, Lite 6 | Python SDK `set_servo_angle` / `set_position` |
| FANUC | CRX series | TP/KAREL joint and linear moves (often via ROS 2) |
| ABB | GoFa CRB 15000, SWIFTI | RAPID `MoveJ` / `MoveL` |
| KUKA | LBR iisy | KRL `PTP` / `LIN` |
| Kinova | Gen3 (7 axes) | Kortex API Cartesian / joint actions |
| Franka Robotics | Research 3 (7 axes) | libfranka / franka_ros2 |
| Elephant Robotics | myCobot 280/320 (low-cost demos) | Python API `send_angles` / `send_coords`. Small payload and lower accuracy. |

## Important differences between the simulator and a real arm

- **Seeing objects:** the simulator knows exactly where objects are; a real arm doesn't. Use the `ur` adapter with a workcell file of object positions (or the `set_object` tool). task-skills updates the positions after every move. A camera can be added later as another adapter that returns `objects()`.
- **Collisions:**
  - The simulator predicts a collision before it happens, so task-skills cancels the move without contact.
  - A real cobot only stops *on contact* (force limits).
  - Keep the travel height generous (`heights.travel`) and the workcell description accurate.
- **Safety:** a real cell needs a risk assessment, safety configuration on the controller (speed and force limits, safety planes) and a hardware emergency stop. task-skills' `stop` is a convenience, not a safety function.
- **Calibration:** the workcell's coordinates must be measured in the real robot's base frame, and the TCP offset must match the real gripper.
