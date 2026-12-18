# Inter IIT Tech Meet: Autonomous Vehicle Kinodynamic Simulator

A C++ simulator for testing motion planning and control algorithms on non-holonomic, car-like Ackermann steering vehicles. It models vehicle dynamics in a $100\text{ m} \times 100\text{ m}$ occupancy grid and streams real-time telemetry and map data over TCP.

**Demo Video:** [Watch on YouTube](https://youtu.be/oAvbw1vUkfA)

---

## Task Overview

Implement an autonomous path planning and control client in C++ (`apps/candidate_template.cpp`) that connects to the simulator over TCP, receives map and pose data, plans a collision-free trajectory to the goal, and streams control commands $(v, \delta)$ to navigate safely.

### Vehicle Model & Constraints

| Parameter | Value / Rule |
| :--- | :--- |
| **Motion Model** | Ackermann kinematic bicycle (non-holonomic; no lateral motion) |
| **Vehicle Footprint** | $4.0\text{ m} \times 1.8\text{ m}$ (checked via oriented bounding boxes / OBB) |
| **Wheelbase ($L_w$)** | $2.5\text{ m}$ |
| **Max Steering Angle ($\delta_{\max}$)** | $0.60\text{ rad} \approx 34.3^\circ$ |
| **Min Turning Radius ($R_{\min}$)** | $L_w / \tan(\delta_{\max}) \approx 3.7\text{ m}$ |
| **Steering Rate Limit** | $1.0\text{ rad/s}$ (physics step $\Delta t = 0.05\text{ s}$) |

---

## Solution Architecture

The navigation stack in [`apps/candidate_template.cpp`](apps/candidate_template.cpp) is organized into three modules communicating with `simulator_node` (`ackermann_sim::GameWorld`) over TCP port `8091`:

1. **Kinodynamic Hybrid A\* Planner** (`CandidateSolver::solve`)
2. **Closed-Loop Path Tracking Controller** (`computeControl`)
3. **Event-Driven Navigation State Machine**

### System & Control Loop

```mermaid
flowchart TD
    subgraph SIM["Simulator Server (simulator_node / GameWorld)"]
        direction LR
        GRID["OccupancyGrid<br/>100m x 100m, 0.2m res"] --> MODEL["VehicleModel<br/>Ackermann Bicycle (dt = 0.05s)<br/>steer rate max 1.0 rad/s"]
        MODEL --> GUI["OpenCV Visualizer<br/>(800 x 800)"]
    end

    subgraph CLIENT["Autonomous Client (candidate_template)"]
        direction TB
        SM["Navigation State Machine<br/>STOPPING / WAIT_SKIP / PLANNING / TRACKING"]
        PLANNER["Hybrid A* Planner<br/>CandidateSolver::solve (std::async)"]
        CTRL["Closed-Loop Tracker<br/>Feedforward + CTE + Yaw + Speed Mod"]
        REPLAN{"Tracking Error Check<br/>lat err above 1.0m or yaw err above 0.5 rad<br/>(2s cooldown)"}

        SM -->|"Start / Replan / Next Goal"| PLANNER
        PLANNER -->|"Dense Pose2D Path"| CTRL
        CTRL --> REPLAN
        REPLAN -->|"Trigger Replan"| SM
    end

    SIM -->|"CONFIG, WAYPOINTS, GRID<br/>TELEMETRY (20 Hz)"| SM
    CTRL -->|"CTRL v delta"| SIM
    PLANNER -->|"TRAJ path overlay"| GUI
    SM <-->|"SKIP_WAYPOINT /<br/>SKIPPED or REJECTED"| SIM
```

### Client Execution State Machine

```mermaid
stateDiagram-v2
    [*] --> STOPPING: Load CONFIG, WAYPOINTS, GRID (CTRL 0 0)
    STOPPING --> WAIT_SKIP: Stopped and 1.2m target radius blocked (send SKIP_WAYPOINT)
    WAIT_SKIP --> STOPPING: WAYPOINT_SKIPPED (advance active_goal_idx)
    STOPPING --> PLANNING: Stopped and target reachable (launch async Hybrid A*)
    PLANNING --> TRACKING: Path ready (upload TRAJ)
    TRACKING --> STOPPING: Intermediate goal reached (under 0.80m) or error high
    TRACKING --> [*]: goal_done = 1, collision, or disconnect
```

---

## Core Components

### 1. Kinodynamic Hybrid A\* Planner (`CandidateSolver::solve`)

Plans collision-free, dynamically feasible forward and reverse trajectories from the live pose to the active target.

| Component | Configuration & Behavior |
| :--- | :--- |
| **Goal Region Check** | `goalRegionHasFreeCell` verifies at least one free cell exists within tolerance (`0.40 m` final, `0.80 m` intermediate) before expanding nodes. |
| **Closed-Set Key (`StateKey`)** | Position bins: `0.5 m x 0.5 m` (`floor(x/0.5)`, `floor(y/0.5)`). Heading bins: `15°` increments (`24` bins over `[0, 2π)`). Direction: `FORWARD` or `REVERSE`. |
| **Motion Primitives (`stepVehicle`)** | `10` primitives/node: `2` speeds (`2.5 m/s` forward, `-1.5 m/s` reverse) × `5` steering targets (`-max`, `-0.5*max`, `0`, `+0.5*max`, `+max`). Integrated over `5` steps at `sim_dt = 0.1 s` (`0.5 s`/edge) respecting the `1.0 rad/s` steering-rate limit. |
| **Collision Check (`isStateCollision`)** | Samples the vehicle body (`rear_overhang = 0.8 m`, `front_overhang = 0.7 m`, `width = 1.8 m`) inflated by grid resolution (`0.2 m`) along corners, bumpers, sides, and center at `0.1 m` spacing. |
| **Edge Cost ($g$)** | `dist * 1.0` + `dist * 2.0` (reverse) + `10.0` (gear switch) + `|delta - prev_delta| * 0.5` (steering smoothness). |
| **Heuristic ($h$)** | Euclidean distance to goal + `0.1 * heading_err` (heading term applied only to the final goal, disabled for intermediate waypoints). |
| **Search & Reconstruction** | Capped at `250,000` node expansions. Re-rolls the winning parent chain at `0.1 s` steps so the tracker and `TRAJ` overlay receive dense, rate-limited poses. |

### 2. Closed-Loop Path Tracking Controller (`computeControl`)

Runs on every `TELEMETRY` tick to track the planned trajectory through tight turns and 3-point maneuvers:

* **Nearest-Point & Lookahead:** Advances `nearest_idx` monotonically along the path and scans `1.5 m` ahead for upcoming gear reversals and final-approach deceleration.
* **Steering Law (Feedforward + Feedback):**

$$\delta = \delta_{\text{ff}} - K_{\text{CTE}} \cdot e_y + K_{\text{YAW}} \cdot e_\theta$$

  where $\delta_{\text{ff}}$ is the planned steering at `nearest_idx + 1`, $e_y$ is the signed cross-track error ($K_{\text{CTE}} = 0.5$), and $e_\theta$ is the signed heading error ($K_{\text{YAW}} = 1.0$, sign-inverted in reverse), clamped to $\pm\delta_{\max}$.

* **Adaptive Speed Modulation:**
  * **Base speed:** `2.5 m/s` forward or `-1.5 m/s` reverse.
  * **Gear switch ahead (`< 1.5 m`):** `0.25×` speed.
  * **Tight turn (`|delta| > 0.4 rad`) or high lateral error (`|e_y| > 1.0 m`):** `0.5×` speed.
  * **Final approach (`< 2.0 m` to endpoint):** `0.5×` speed, stopping at `(0, 0)` inside final tolerances (`dist < 0.40 m`, `|yaw_err| < 0.30 rad`).

### 3. Online Replanning & Multi-Waypoint Policy

* **Non-Blocking Async Planning:** Runs `CandidateSolver::solve` via `std::async` while streaming `CTRL 0 0` so the TCP loop never stalls or times out.
* **Closed-Loop Replanning:** Halts and replans from the live pose if `|e_y| > 1.0 m` or `|e_theta| > 0.5 rad` (enforcing a `2.0 s` cooldown).
* **Multi-Goal & Blocked Waypoints:** Plans one leg at a time across `WAYPOINTS` (`0.80 m` intermediate acceptance radius) and sends `SKIP_WAYPOINT` if an intermediate waypoint's `1.2 m` acceptance circle is completely occupied.

---

## Available Scenarios

| ID | Scenario | Description |
| :---: | :--- | :--- |
| **0** | **Street Parallel Parking** | Parallel park into a tight slot between two parked vehicles along a curb. |
| **1** | **Parking Lot Bay** | Park into a perpendicular bay in a parking lot with tight aisles. |
| **2** | **Slalom Track** | Navigate through an obstacle course track. |
| **3** | **Multi-Goal Navigation** | Navigate sequentially through multiple goal waypoints. |

---

## TCP Communication Protocol

The simulator listens on TCP port `8091`. All messages are newline-terminated (`\n`).

| Direction | Command / Message | Format & Notes |
| :---: | :--- | :--- |
| **Client → Server** | **Request Setup** | `Q\n` |
| **Server → Client** | **Configuration** | `CONFIG <start_x> <start_y> <start_yaw> <goal_x> <goal_y> <goal_yaw> <len> <width> <wheelbase> <max_steer> <max_speed> <min_speed> <map_w> <map_h> <res> <orig_x> <orig_y> <cols> <rows>` |
| **Server → Client** | **Waypoints** | `WAYPOINTS <count> <x_0> <y_0> ... <x_N> <y_N>` (`count = 0` outside Scenario 3) |
| **Server → Client** | **Occupancy Grid** | `GRID <num_cells> <val_0> <val_1> ... <val_N>` (`0` = Free, `1` = Obstacle) |
| **Client → Server** | **Control Command** | `CTRL <target_speed_m_s> <target_steering_angle_rad>\n` (streamed at 20 Hz, e.g. `CTRL 1.2 -0.25`) |
| **Client → Server** | **Trajectory Overlay** | `TRAJ <x1> <y1> <yaw1> <v1>;<x2> <y2> <yaw2> <v2>;...\n` (server buffers until `\n` and replaces displayed path) |
| **Server → Client** | **Telemetry Stream** | `TELEMETRY <step_count> <time_ms> <x> <y> <yaw> <v> <delta> <is_colliding> <is_goal_reached>` |
| **Client ↔ Server** | **Skip Blocked Waypoint** | Request: `SKIP_WAYPOINT <1-based index>\n`<br/>Reply: `WAYPOINT_SKIPPED <index>\n` or `WAYPOINT_SKIP_REJECTED <index>\n` |

> **Blocked Waypoint Policy (Local Extension):**
> * A skip is only permitted when the vehicle is stopped, the requested index is the next unfinished intermediate waypoint (the final goal cannot be skipped), and its entire `1.2 m` acceptance circle contains no free grid cells (verified by both client and server).
> * In **Scenario 3**, waypoint 7 at `(0, 0)` lies inside a wall. After reaching waypoint 6, the client cancels waypoint 7, awaits confirmation, and plans to waypoint 8. Skipped waypoints render in gray with a slash and are logged in the cancellation count (this is a local policy, not success under the original all-waypoints rule).
> * **Important:** Always rebuild **both** `simulator_node` and `candidate_template` together, as the client expects `CONFIG`, `WAYPOINTS`, and `GRID` on startup.

---

## Building and Running

### Prerequisites
* GCC / G++ 11+ (C++17)
* CMake 3.16+
* OpenCV 4 (`libopencv-dev`)

### Build
```bash
cd ackermann_kinodynamic_sim
mkdir -p build && cd build
cmake ..
make -j4
```

### Run the Simulator
Usage: `./simulator_node <port> <scenario_id> [time_scale]` (default `time_scale = 5`, i.e., 5 simulated seconds per real second).

```bash
./simulator_node 8091 0     # Scenario 0: Street Parallel Parking
./simulator_node 8091 1     # Scenario 1: Parking Lot Bay
./simulator_node 8091 2     # Scenario 2: Slalom Track
./simulator_node 8091 3 5   # Scenario 3: Multi-Goal Navigation (5x speed)
./simulator_node 8091 3 1   # Scenario 3: Real-time (1x speed)
```

> The physics timestep remains `0.05 s` regardless of `time_scale`; only wall-clock pacing changes. At `5x`, the client must sustain ~100 telemetry/control updates per real second (subject to host rendering and CPU capacity).

### Run the Autonomous Client
In a separate terminal:
```bash
./candidate_template 127.0.0.1 8091
```

Edit `apps/candidate_template.cpp` to modify or extend the planning and control logic.
