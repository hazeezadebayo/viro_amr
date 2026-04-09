# viro_nav_server

## Package Overview
Viro Nav Server is the high-level task orchestrator for the Viro Navigation stack. It provides an Action-based interface for complex navigation tasks, managing the interaction between the global planner and local controller. Additionally, it implements reactive recovery behaviors such as spinning, backing up, and waypoint sequencing to ensure robust autonomous operation.

### Mathematical Analysis
The server operates as a sophisticated state machine that monitors the robot's progress relative to a task-specific objective.

#### 1. Goal Convergence Criteria
For point-to-point navigation, the server continuously evaluates the Euclidean distance $d$ to the target pose $T$:
$$d(P, T) = \sqrt{(x_T - x_P)^2 + (y_T - y_P)^2}$$
Success is triggered when $d(P, T) < \delta_{xy}$, where $\delta_{xy}$ is the `goal_tolerance_xy` parameter.

#### 2. Reactive Recovery Mechanics
- **In-place Spin**: The server calculates the angular displacement $\Delta \phi$ from the initial orientation $\theta_0$:
  $$\Delta \phi = | \text{atan2}(\sin(\theta_t - \theta_0), \cos(\theta_t - \theta_0)) |$$
  The motion terminates when $\Delta \phi \geq \phi_{target}$.
- **Precise Backup**: Uses the current planar displacement from the backup start point to drive the robot in reverse:
  $$\Delta s = \sqrt{(x_t - x_0)^2 + (y_t - y_0)^2}$$
  terminated by the target distance $L$.

#### 3. Control Loop Synchronization
The server maintains a synchronized loop at a fixed frequency $f$ (default 10Hz). Each iteration:
1. Validates the current TF transformation (Map -> Base).
2. Requests a local velocity vector $(v, \omega)$ from the controller based on the current active sub-path.
3. Publishes a `geometry_msgs/Twist` command to the robot base.

---

## Input / Output

### Actions
| Action | Type | Description |
| :--- | :--- | :--- |
| `navigate_to_goal` | `NavigateToGoal` | Single point navigation with path planning. |
| `navigate_through_poses` | `NavigateThroughPoses` | Continuous path traversal through multiple waypoints. |
| `waypoint_follower` | `WaypointFollower` | Sequence of goals with optional dwell time at each. |
| `spin` | `Spin` | Precise in-place rotation for recovery or orientation. |
| `backup` | `Backup` | Linear reverse motion for obstacle avoidance. |
| `teleop` | `Teleop` | Time-limited remote operation mode. |

### Subscribed Topics
| Topic | Type | Description |
| :--- | :--- | :--- |
| `/teleop_command` | `std_msgs/msg/String` | Directional commands for the `teleop` action. |

### Published Topics
| Topic | Type | Description |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity commands sent to the robot mobile base. |

---

## Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `viro_nav_server_loop_hz` | `double` | `10.0` | Target execution frequency for the control loop. |
| `goal_tolerance_xy` | `double` | `0.25` | Planar distance threshold for goal reaching. |
| `publish_stop_velocity_hz`| `double` | `10.0` | Frequency at which zero-velocity is published when idle. |

---

## Operational Features
- **Lifecycle Management**: Safely handles goal cancellation and path-recalculation if the planner fails.
- **TF Synchronization**: Uses `tf2_ros` buffers to ensure all planning and control occurs in a consistent coordinate space.
- **Modular Services**: Decouples logic into `GetPath` (Global) and `GetTwist` (Local) for maximum architectural flexibility.
