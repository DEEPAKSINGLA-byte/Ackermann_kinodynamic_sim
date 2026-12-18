# Inter IIT Tech Meet: Autonomous Vehicle Kinodynamic Simulator

This repository contains a C++ simulator designed to test motion planning and control algorithms for non-holonomic mobile robots (car-like Ackermann steering vehicles).

The simulator models vehicle dynamics in a $100\text{m} \times 100\text{m}$ grid environment and provides real-time state telemetry and occupancy maps over a TCP socket interface.

**Demo Video:** [https://youtu.be/oAvbw1vUkfA](https://youtu.be/oAvbw1vUkfA)

---

## Task Overview

Your objective is to write an autonomous path planning and control algorithm in C++ that connects to the simulator over TCP, receives map and pose data, plans a collision-free path to the goal pose, and streams control commands ($v, \delta$) back to navigate the vehicle safely.

### Constraints & Vehicle Model
1. **Non-Holonomic Constraints**: The car cannot move sideways. Motion is governed by the Ackermann kinematic bicycle model.
2. **Steering Bounds**: Maximum steering angle $\delta_{max} = 0.60\text{ rad} \approx 34.3^\circ$.
3. **Minimum Turning Radius**: $R_{min} = L_w / \tan(\delta_{max}) \approx 3.7\text{ meters}$ (Wheelbase $L_w = 2.5\text{m}$).
4. **Collision Detection**: The vehicle body size is $4.0\text{m} \times 1.8\text{m}$. Collisions are checked against oriented bounding boxes (OBB).

---

## Solution Architecture

The autonomous navigation stack in [apps/candidate_template.cpp](apps/candidate_template.cpp) is split into a **Kinodynamic Hybrid A\* Planner** (`CandidateSolver::solve`), a **Closed-Loop Path Tracking Controller** (`computeControl`), and an **Event-Driven Navigation State Machine** communicating with `simulator_node` (`ackermann_sim::GameWorld`) over TCP port `8091`.

### System & Control Loop Diagram

```mermaid
flowchart LR
    subgraph SIM["Simulator Server (simulator_node / GameWorld)"]
        GRID["OccupancyGrid\n100m x 100m, 0.2m res"]
        MODEL["VehicleModel\nAckermann Bicycle (dt = 0.05s)\nsteer rate <= 1.0 rad/s"]
        GUI["OpenCV Visualizer\n(800x800)"]
        GRID --> MODEL
        MODEL --> GUI
    end

    subgraph CLIENT["Autonomous Client (candidate_template)"]
        SM["Navigation State Machine\nSTOPPING -> WAIT_SKIP -> PLANNING -> TRACKING"]
        PLANNER["Hybrid A* Planner\n(CandidateSolver::solve, std::async)"]
        CTRL["Closed-Loop Tracker\nFeedforward + CTE + Yaw Feedback\n& Speed Modulation"]
        REPLAN{"Tracking Error Check\n|e_y| > 1.0m or |e_theta| > 0.5rad\n(2s cooldown)"}

        SM -->|"Start / Replan / Next Goal"| PLANNER
        PLANNER -->|"Dense Pose2D Path"| CTRL
        CTRL --> REPLAN
        REPLAN -->|"Trigger Replan"| SM
    end

    SIM -->|"CONFIG, WAYPOINTS, GRID\nTELEMETRY (20 Hz sim)"| SM
    CTRL -->|"CTRL v delta"| SIM
    PLANNER -->|"TRAJ x y yaw v;..."| GUI
    SM -->|"SKIP_WAYPOINT idx"| SIM
    SIM -->|"WAYPOINT_SKIPPED / REJECTED"| SM
```

### Client Execution State Machine

```mermaid
stateDiagram-v2
    [*] --> STOPPING: "Load CONFIG, WAYPOINTS, GRID\nSend CTRL 0 0"
    STOPPING --> WAIT_SKIP: "Stopped (|v|<0.01, |delta|<0.01)\n& intermediate target 1.2m radius blocked\n-> send SKIP_WAYPOINT"
    WAIT_SKIP --> STOPPING: "WAYPOINT_SKIPPED\nadvance active_goal_idx"
    STOPPING --> PLANNING: "Stopped & target reachable\nlaunch std::async Hybrid A*"
    PLANNING --> TRACKING: "Path ready -> upload TRAJ"
    TRACKING --> STOPPING: "Intermediate waypoint reached (< 0.80m)\nOR tracking error > threshold"
    TRACKING --> [*]: "TELEMETRY goal_done == 1\nor collision / disconnect"
```

---

### Core Components (`apps/candidate_template.cpp`)

#### 1. Kinodynamic Hybrid A\* Planner (`CandidateSolver::solve`)
Plans collision-free, dynamically feasible forward and reverse trajectories from the vehicle's current pose to the active target:
- **Goal Region Check (`goalRegionHasFreeCell`)**: Verifies at least one free occupancy cell exists within the goal tolerance (`0.40` m final, `0.80` m intermediate) before expanding nodes.
- **Discretized Closed-Set Key (`StateKey`)**:
  - Position bins: `0.5` m × `0.5` m (`floor(x / 0.5)`, `floor(y / 0.5)`)
  - Heading bins: `15°` increments (`24` bins across `[0, 2π)`)
  - Driving direction: `FORWARD` or `REVERSE`
- **Motion Primitives & Kinematic Rollout (`stepVehicle`)**:
  - Expands `10` primitives per node: `2` speeds (`max_speed = 2.5` m/s, `min_speed = -1.5` m/s) × `5` steering targets (`-max_steer`, `-0.5*max_steer`, `0`, `0.5*max_steer`, `+max_steer`).
  - Integrates each primitive for `5` steps at `sim_dt = 0.1` s (`0.5` s per edge) using the Ackermann bicycle model while enforcing the simulator's `1.0` rad/s steering-rate limit.
- **Footprint Collision Checking (`isStateCollision`)**:
  - Samples the vehicle body (`rear_overhang = 0.8` m, `front_overhang = 0.7` m, `width = 1.8` m) inflated by a safety margin equal to grid resolution (`0.2` m) around all corners, bumper edges, side edges, and center at `0.1` m spacing.
- **Cost & Heuristic Function**:
  - Edge cost `g`: `dist * 1.0` + `dist * 2.0` (reverse penalty) + `10.0` (gear/direction switch penalty) + `|delta - prev_delta| * 0.5` (steering smoothness penalty).
  - Heuristic `h`: Euclidean distance to goal + `0.1 * heading_err` (heading error applied for final goal; disabled for intermediate waypoints).
  - Node expansion cap: `250,000` nodes.
- **Dense Trajectory Reconstruction**: Re-rolls the winning parent chain at `0.1` s steps so the tracker and simulator `TRAJ` overlay receive smooth intermediate poses and rate-limited steering values.

#### 2. Closed-Loop Path Tracking Controller (`computeControl`)
Tracks the planned trajectory at every `TELEMETRY` tick while keeping the car stable through tight turns and 3-point maneuvers:
- **Forward-Monotonic Nearest-Point & Lookahead Search**: Advances `nearest_idx` along the planned path and scans `1.5` m ahead for upcoming gear reversals and final-approach deceleration.
- **Feedforward + Feedback Steering Law**:
  $$\delta = \delta_{\text{ff}} - K_{\text{CTE}} \cdot e_y + K_{\text{YAW}} \cdot e_\theta$$
  where $\delta_{\text{ff}}$ is the planned steering at `nearest_idx + 1`, $e_y$ is the signed cross-track error (`K_CTE = 0.5`), and $e_\theta$ is the signed heading error (`K_YAW = 1.0`, sign-inverted during reverse tracking), clamped to `±max_steer`.
- **Adaptive Speed Modulation**:
  - Base speed: `max_speed` (`2.5` m/s) forward or `min_speed` (`-1.5` m/s) reverse.
  - `0.25×` speed when a forward/reverse gear switch is detected within `1.5` m ahead.
  - `0.5×` speed during tight steering (`|delta| > 0.4` rad) or elevated lateral error (`|e_y| > 1.0` m).
  - `0.5×` speed when approaching the final trajectory endpoint (`< 2.0` m), dropping to `(0, 0)` inside final goal tolerances (`dist < 0.40` m, `|yaw_err| < 0.30` rad).

#### 3. Online Replanning & Multi-Waypoint Handling
- **Async Non-Blocking Planning**: Runs `CandidateSolver::solve` via `std::async` while streaming `CTRL 0 0` so the TCP control loop never stalls or triggers a timeout while planning.
- **Closed-Loop Replanning**: Monitors tracking errors each tick; if `|e_y| > 1.0` m or `|e_theta| > 0.5` rad (subject to a `2.0` s cooldown), the vehicle halts and replans from its live telemetry pose.
- **Multi-Goal & Blocked Waypoint Policy**: Plans one leg at a time across `WAYPOINTS` (with `0.80` m intermediate acceptance radius) and issues `SKIP_WAYPOINT` if an intermediate waypoint's `1.2` m acceptance circle is completely occupied on the grid.

---

## Available Scenarios

| Scenario ID | Name | Description |
| :---: | :--- | :--- |
| **0** | **Street Parallel Parking** | Parallel park into a tight slot between two parked vehicles along a curb. |
| **1** | **Parking Lot Bay** | Park into a perpendicular bay in a parking lot with tight aisles. |
| **2** | **Slalom Track** | Navigate through an obstacle course track. |
| **3** | **Multi-Goal Navigation** | Navigate sequentially to multiple goal waypoints. |

---

## TCP Communication Protocol

The simulator runs a TCP server on port `8091`.

### 1. Request Configuration (`Client -> Server`)
Send string `Q\n` to receive initial pose, goal pose, vehicle parameters, and grid map:
- Response format:
  - `CONFIG <start_x> <start_y> <start_yaw> <goal_x> <goal_y> <goal_yaw> <len> <width> <wheelbase> <max_steer> <max_speed> <min_speed> <map_w> <map_h> <res> <orig_x> <orig_y> <cols> <rows>`
  - `WAYPOINTS <count> <x_0> <y_0> ... <x_N> <y_N>` (`count` is zero outside Scenario 3)
  - `GRID <num_cells> <val_0> <val_1> ... <val_N>` (0 = Free, 1 = Obstacle)

### 2. Stream Controls (`Client -> Server`)
Send control commands at 20 Hz:
- Format: `CTRL <target_speed_m_s> <target_steering_angle_rad>\n`
- Example: `CTRL 1.2 -0.25\n`

### 3. Upload Trajectory Visualization (`Client -> Server`)
- Format: `TRAJ <x1> <y1> <yaw1> <v1>;<x2> <y2> <yaw2> <v2>;...\n`
- TCP packets are not messages: the server buffers until the newline and then
  replaces the displayed path with the complete trajectory for the current leg.

### 4. Telemetry Stream (`Server -> Client`)
- Format: `TELEMETRY <step_count> <time_ms> <x> <y> <yaw> <v> <delta> <is_colliding> <is_goal_reached>`

### 5. Cancel a fully blocked intermediate waypoint (local extension)

- Request: `SKIP_WAYPOINT <1-based index>\n`.
- Reply: `WAYPOINT_SKIPPED <index>\n` or `WAYPOINT_SKIP_REJECTED <index>\n`.
- The car must be stopped, the requested waypoint must be the next unfinished
  waypoint, and its entire 1.2 m acceptance circle must contain no free map area.
  The final waypoint cannot be skipped. Both client and server check the map.
- Scenario 3 waypoint 7 at `(0, 0)` is inside a wall. After reaching waypoint 6,
  the client requests cancellation of 7, waits for confirmation, then plans to 8.
  The map and waypoint coordinates are unchanged. A skipped waypoint is drawn
  gray with a slash and is never reported as physically reached.
- Success requires all non-cancelled waypoints in order, plus the final position,
  heading and low-speed checks. Logs include the cancellation count. This is a
  user-requested local policy, not success under the original all-waypoints rule.

The client plans one complete leg at a time, stops at intermediate targets,
and sends zero-speed commands while planning the next leg. Rebuild **both**
executables together: the client now waits for `CONFIG`, `WAYPOINTS`, and `GRID`.

---

## Building and Running

### Prerequisites
- GCC / G++ 11+ (C++17)
- CMake 3.16+
- OpenCV 4 (`libopencv-dev`)

### Build Steps
```bash
cd ackermann_kinodynamic_sim
mkdir -p build && cd build
cmake ..
make -j4
```

### Running the Simulator
Launch the simulator with a chosen port, scenario ID, and optional time scale
(default `5`: five simulated seconds per real second):
```bash
./simulator_node 8091 0   # Scenario 0: Parallel Parking
./simulator_node 8091 1   # Scenario 1: Parking Lot Bay
./simulator_node 8091 2   # Scenario 2: Slalom Track
./simulator_node 8091 3 5 # Scenario 3: Multi-Goal Navigation at 5x speed
```

Use `./simulator_node 8091 3 1` for normal speed. The physics timestep stays
0.05 simulated seconds; only wall-clock pacing changes. At 5x the client must
keep up with approximately 100 telemetry/control updates per real second.
Requested speed is subject to the machine's rendering and processing capacity.

### Running the Client Template
In a separate terminal, run your client code:
```bash
./candidate_template 127.0.0.1 8091
```

Candidates should edit `apps/candidate_template.cpp` to implement their path planning and control logic.
