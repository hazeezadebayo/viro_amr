# viro_nav_msgs

## Package Overview
Viro Nav Msgs is the foundational interface package for the Viro AMR project. It defines the custom ROS 2 messages, services, and actions required for standardized communication between localization, planning, and control modules. By providing a unified set of definitions, it ensures type-safety and seamless integration across the entire navigation stack.

### Technical Importance
In a distributed robotic system, the definition of standardized interfaces is critical for ensuring that data is interpreted consistently by various nodes.

#### 1. Service Interface Semantics
Services in Viro AMR follow a Request/Response pattern for synchronous operations (e.g., `GetPath`, `GetTwist`). Mathematically, these represent a function mapping from a state $X \in \mathcal{X}$ to a control or trajectory $U \in \mathcal{U}$:
$$U = f(X_{current}, X_{goal})$$

#### 2. Action Interface Orchestration
Actions are asynchronous, long-running tasks (e.g., `NavigateToGoal`). They include:
- **Goal**: High-level target intent.
- **Feedback**: Quantitative progress metrics (e.g., `distance_remaining`).
- **Result**: Final binary or categorical outcome of the task.

---

## Interface Definitions

### Services
| Service | Description |
| :--- | :--- |
| `GetPath` | Computes a collision-free path between two PoseStamped coordinates. |
| `GetTwist` | Generates a specific velocity command to track a provided path. |

### Actions
| Action | Description |
| :--- | :--- |
| `NavigateToGoal` | Primary autonomous navigation task to a single target pose. |
| `NavigateThroughPoses` | Advanced task covering a sequence of target poses without stopping. |
| `Spin` | Precise rotational recovery behavior. |
| `Backup` | Precise linear reverse recovery behavior. |
| `Teleop` | High-level directional remote control task. |
| `WaypointFollower` | Sequential goal execution with configurable dwell time at each station. |

---

## Directory Structure
- `msg/`: Custom message definitions for shared data types.
- `srv/`: Request-Response definitions for synchronous planning and control queries.
- `action/`: Goal-Feedback-Result definitions for asynchronous navigation tasks.
