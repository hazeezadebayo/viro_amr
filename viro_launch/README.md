# viro_launch

## Package Overview
Viro Launch is the central orchestration hub for the Viro AMR project. It provides a unified entry point for simulation startup, robot spawning, and stack configuration. Using a modal architecture, it allows users to switch between four distinct mapping and navigation states while ensuring reliable synchronization between the Ignition Gazebo simulation and the ROS 2 computational graph.

### Mathematical & Logical Analysis
The launch system ensures that the robot's spatial awareness is mathematically consistent across multiple coordinate frames.

#### 1. Dynamic Stack Branching
Using ROS 2 **Opaque Functions**, the launch system evaluates the `mode` parameter at runtime to prune the execution tree. This prevents node duplication and ensures that only the relevant planning/localization algorithms are active, optimizing CPU and memory utilization.

#### 2. TF Frame Synchronization
The launch system maintains the structural integrity of the Transform (TF) tree, which is critical for all downstream spatial calculations:
- **Map $\to$ Odom**: Represents the global localization offset.
- **Odom $\to$ Base_Link**: Represents the local motion estimate (dead reckoning).
- **Base_Link $\to$ Sensor_Link**: Represents the fixed geometric mounting of sensors.
All spatial logic in the planner and controller depends on the low-latency propagation of these transforms.

#### 3. Bridge Parameterization
The package manages the `ros_ign_bridge`, which maps high-dimensional Ignition Gazebo messages into standard ROS 2 types (e.g., `ignition.msgs.LaserScan` to `sensor_msgs/msg/LaserScan`). This mapping includes timestamp synchronization logic to prevent time-skew errors during sensor fusion.

---

## Input / Output

### Launch Arguments
| Argument | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `mode` | `string` | `"mapping"` | Operational mode: `viro_slam`, `viro_nav`, `slam`, or `nav2`. |
| `use_sim` | `bool` | `true` | If true, launches Ignition Gazebo. Set `false` for real hardware. |
| `map` | `string` | `environment_map.yaml` | (nav2/viro_nav) Path to the map YAML file. |
| `use_fake_lidar` | `bool` | `false` | Enable map-based ray-casting (for hardware testing). |
| `serial_port` | `string`| `"/dev/ttyUSB0"` | Communication port for physical motors. |
| `baud_rate` | `int` | `115200` | Baud rate for physical hardware interface. |

---

## 🏗️ Architectural Note: The "Double Master" Conflict

A common point of failure in AMR stacks is the **Double Master** transform conflict. This occurs when both the motor controller and the Extended Kalman Filter (EKF) attempt to publish the `odom -> base_footprint` transform simultaneously.

### TL;DR / Troubleshooting
- **Symptoms**: Navigation goal acknowledged but no movement; TF tree flickering; "unconnected trees" errors.
- **The Fix (Orchestrated in this package)**:
    - **Silence the Base**: The `diff_drive_controller` must have `enable_odom_tf: false`.
    - **Single Source of Truth**: Route raw feedback to `/odom_sim` and let the **EKF** be the sole publisher of the `odom -> base_footprint` transform.
    - **Command Sync**: Remap the controller's command input to the global `/cmd_vel` output of the `twist_mux`.

---

## Directory Structure
- `config/`: Central repository for RViz2 configurations, EKF fusion settings, and Nav2 parameters.
- `launch/`: Contains `multi_mode.launch.py` (Unified entry point).
- `sh/`: Suite of validation scripts for automated health checks.

---

## Operational Features
- **Simulation Delay Handling**: Uses `TimerActions` to ensure Gazebo is stable before spawning the robot.
- **Graceful Hardware Fallback**: The system detects serial disconnection and automatically shifts into "Ghost Drive" (Mock Mode), providing virtual odometry to keep the TF tree active for testing.
