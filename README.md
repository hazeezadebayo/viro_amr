# 🛸 VIRO AMR — Autonomous Mobile Robot Ecosystem

![Viro AMR](viro_panel_plugin/media/amr_screenshot.png)

**Viro AMR** is a high-performance, modular autonomous mobile robot stack built on **ROS 2 Humble**. It provides a complete end-to-end solution for indoor navigation, featuring sub-centimeter sensor fusion, precision autonomous docking, and professional fleet management interfaces.

## 🚀 Key Features

- **Multi-SLAM Support**: Integrated with Google Cartographer and a custom High-Fidelity Rao-Blackwellized Particle Filter (RBPF) SLAM.
- **Autonomous Navigation**: Support for industry-standard Nav2 (AMCL + BT Navigator) and a custom Viro Navigation stack (MCL + A*).
- **Ignition Gazebo Integration**: Modern simulation environment with high-fidelity sensor models and physics.
- **Containerized Workflow**: Fully Dockerized for "it works on my machine" consistency.
- **Student-to-Senior Depth**: Modular C++ implementation that surfaces the underlying mathematical principles of robotics.

---

## 🛠️ Getting Started

### Prerequisites

- Docker & Docker Compose
- X11 server (e.g., VcXsrv or XQuartz) for GUI support.

### Build & Run

```bash
# Build the image
./run_viro.sh build

# Launch the default mode (Viro SLAM)
./run_viro.sh up
```

---

## 🗺️ Operational Workflows

Viro AMR supports four primary modes of operation. Switch modes using the `VIRO_MODE` environment variable.

### 1. Google Cartographer SLAM

Map your environment using Google's state-of-the-art graph-based SLAM.

1. **Launch Cartographer**:
   ```bash
   export VIRO_MODE=cartographer
   ./run_viro.sh up
   ```
2. **Drive the Robot**:
   Open a new terminal and enter the container:
   ```bash
   ./run_viro.sh shell
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```
3. **Save the Map**:
   Once satisfied with the map in RViz, run from the shell:
   ```bash
   ros2 run nav2_map_server map_saver_cli -f /home/viro_ws/src/viro/viro_launch/maps/environment_map --ros-args -p save_map_timeout:=10000.0
   ```

### 2. Nav2 Autonomous Navigation

Navigate using the industry-standard Nav2 stack with a saved map.

1. **Launch Nav2**:

   ```bash
   export VIRO_MODE=nav2
   ./run_viro.sh up
   ```

   *Note: To use a custom map, pass it as a launch argument:*
   `ros2 launch viro_launch multi_mode.launch.py mode:=nav2 map:=/home/viro_ws/src/viro/viro_launch/maps/environment_map.yaml`
2. **Initialize Localization**:

   - In RViz, use the **2D Pose Estimate** tool to match the robot's real position.
   - Verify that the `/amcl_pose` topic is publishing and particles are converging.
3. **Navigate via Terminal/Script**:
   You can send goals via the standard Nav2 Action or using our helper script:

   ```bash
   # Via Nav2 Action
   ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: -1.0, z: 0.0}, orientation: {w: 1.0}}}}"

   # Via Python Interface (BasicNavigator)
   ./run_viro.sh shell
   python3 /home/viro_ws/src/viro/viro_launch/scripts/robot_navigator.py
   ```

### 3. Viro RBPF SLAM (Custom)

High-fidelity custom SLAM implementation optimized for student learning.

1. **Launch RBPF SLAM**:
   ```bash
   export VIRO_MODE=mapping
   ./run_viro.sh up
   ```
2. **Mapping & Saving**:
   Drive the robot using teleop and save the map using the `viro_map_server` tools:
   ```bash
   # Inside shell
   ros2 run nav2_map_server map_saver_cli -f /home/viro_ws/src/viro/viro_launch/maps/environment_map
   ```

### 4. Viro Custom Navigation

A specialized navigation stack using Viro's internal MCL localizer and A* global planner.

1. **Launch Viro Nav**:
   ```bash
   export VIRO_MODE=navigation
   ./run_viro.sh up
   ```
2. **Goal Setting**:
   Publish a goal to the world. The `viro_nav_server` will orchestrate the planning and control:
   ```bash
   ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 0.0}}}"
   ```

---

## 🧪 Verification

Every mode has a built-in validation script:

- `bash /home/viro_ws/src/viro/viro_launch/sh/validate_cartographer.sh`
- `bash /home/viro_ws/src/viro/viro_launch/sh/validate_nav2.sh`
- `bash /home/viro_ws/src/viro/viro_launch/sh/validate_mapping.sh`
- `bash /home/viro_ws/src/viro/viro_launch/sh/validate_navigation.sh`

---

## 📂 Project Structure

```text
viro/
├── viro_common/              # Drivers & Utility Libraries (RF2O, CSM, Scan Matchers)
├── viro_localization/        # State Estimation (EKF, MCL, VIO)
├── viro_nav_server/          # Navigation Action Server & Logic
├── viro_planner/             # Global & Local Path Planning
├── viro_controller/          # Motion Control & Path Following
├── viro_coverage_planner/    # Specialized Area Coverage Algorithms
├── viro_v_dock/              # ICP-Based Precision Docking
├── viro_hardware_interface/  # Modular ROS 2 Control Hardware Bridge
├── viro_launch/              # Global System Orchestration & Launch Logic
├── viro_panel_plugin/        # User Interface (RViz Dashboard)
└── viro_tool/                # Anomaly Detection & Log Analysis

```

## Extra information:

```text
docker logs viro_amr_container | tail -n 100

colcon build --packages-select viro_panel_plugin
colcon build --symlink-install --packages-select viro_panel_plugin viro_map_server viro_controller viro_costmap_2d viro_localization

The Resulting Chain:
[MAPPING]
(Cartographer): Publishes map └──  odom.
(Ignition Bridge): Publishes odom └── base_footprint.
[NAVIGATION]
(Map Server) Loads your static 2D map.
(AMCL) - Adaptive Monte Carlo Localization: Uses a particle filter to match laser scans to the map to figure out where the robot is globally (Map → Odom transform).

(Robot State Publisher): Publishes base_footprint └──  base_link.

(Global Planner): Computes the long-distance path (e.g., A* or Dijkstra) from Point A to Point B.
(Local Controller): Also known as the "Follower" (e.g., DWB, TEB, or MPPI). It figures out how to move the wheels to stay on the path while avoiding moving obstacles.

(BT) - Smoother/Behavior Tree : The BT Navigator orchestrates the whole thing, deciding what to do if the robot gets stuck (Recovery behaviors like spinning or backing up).


For Fixed Joints (like your Lidar), the transform is constant.
For Revolute Joints (like your Wheels), the joint_state_publisher provides the changing angle that turns a static link into a moving child.

```

## Architectural Flow

```mermaid

graph TD
    A["Ignition Physics (Wheels Turning)"] -- "Raw Joint Positions" --> B("joint_state_publisher")
    B -- "JointState Message (/joint_states)" --> C("robot_state_publisher")
    D["URDF File (Robot Geometry)"] -- "Static Offsets" --> C
  
    subgraph "The TF Tree (Output of robot_state_publisher)"
        E["base_link (Parent)"] -- "Dynamic Transform based on JointState" --> F["wheel_left_link (Child)"]
        E -- "Dynamic Transform based on JointState" --> G["wheel_right_link (Child)"]
    end

```

### 1. The Definitions

* **`base_link`**: This is the **physical center** of your robot's chassis. It is usually located at the center of the drive axle (the point the robot rotates around). Crucially, its height ($Z$) is usually the height of the axles or the center of the body.
* **`base_footprint`**: This is the **projection on the ground**. It is the "shadow" of the robot. Its $Z$ coordinate is always **0.0** (exactly on the floor).

### Summary Table

| Frame                        | Height ($Z$)        | Connected to...             | Purpose                                     |
| :--------------------------- | :-------------------- | :-------------------------- | :------------------------------------------ |
| **`base_link`**      | Axle height           | `base_footprint` (Parent) | Physical center for inertia and CAD.        |
| **`base_footprint`** | **0.0** (Floor) | `odom` (Parent)           | The "Identity" of the robot for navigation. |

In a real implementation like yours, replacing `base_link` with `base_footprint` is the right move for precision in the hierarchy is: `map` $\rightarrow$ `odom` $\rightarrow$ `base_link`.

### 1. The Global Transform (`map` $\rightarrow$ `odom`)

* **What publishes it?** Nodes like `amcl` or your `viro_mcl`.
* **Purpose**: This transform represents the "global correction." Because wheel odometry drifts over time, the robot's position in the `odom` frame becomes inaccurate. AMCL/MCL compares laser scans to the map to calculate how much the `odom` frame has drifted and shifts it to align the robot with the map. The node uses this pose to determine what the `map` $\rightarrow$ `odom` transform should be.

### 2. The Local Transform (`odom` $\rightarrow$ `base_link`)

* **What publishes it?** This comes from **Odometry** i.e. ignition, real robots etc.
* **Ignition's Role**: By default, Ignition Gazebo's plugin calculates the wheel movement and publishes `odom` $\rightarrow$ `base_link`. This is "raw" simulation odometry.
* **EKF's Role**: When you add an `ekf_node` (from `robot_localization`), it **replaces** the direct simulation transform. It takes in multiple inputs (Wheel Odom, VIO, IMU) and publishes a "fused" `odom` $\rightarrow$ `base_link`.
* **Conflict**: You can only have **one** node publishing this transform. This is why we disabled the Ignition bridge transform (`/odom/tf`) and let the EKF take over.

### 3. Fusing VIO: What goes where?

* **Where to fuse `vio_pose`?** You fuse it in the **EKF**.
* **Why?** `vio_pose` is a "continuous" sensor. It tells you how the robot moved relative to its starting point (could be anywhere on the map). By fusing it with wheel odometry (Ignition) in the EKF, you get a much smoother and more accurate `odom` $\rightarrow$ `base_link` transform that doesn't jump. This is local correction.

### 4. Summary: The Navigation Pipeline

If you have a Scan Matcher, AMCL, and EKF, the data flows like this:

1. **Continuous Level (EKF)**: Fuses `Wheel Odom` + `VIO` + `IMU`.
   * **Result**: High-frequency, smooth `odom` $\rightarrow$ `base_link` transform.
   * **Used by**: The Local Controller (MPC) to stay on the path.
2. **Global Level (AMCL / Viro MCL)**: Uses `Laser Scan` + [Map](cci:1://file:///home/azeez/ws/dev_env/py_code/projects/ROS/amr/viro/viro_nav_server/src/viro_nav_node.cpp:176:0-185:1) + the EKF's `odom` $\rightarrow$ `base_link` transform.
   * **Result**: `map` $\rightarrow$ `odom` transform.
   * **Used by**: The Global Planner (A*) to find a path through the environment.

### Final Cheat Sheet:

| Component                 | From Frame | To Frame      | Data Style                                 |
| :------------------------ | :--------- | :------------ | :----------------------------------------- |
| **EKF**             | `odom`   | `base_link` | Fused ('Ignition'Odom + VIO + IMU)         |
| **AMCL / Viro MCL** | `map`    | `odom`      | Global Correction (Map matching)           |
| **VIO Node**        | -          | -             | Publishes `/vio_pose` for the EKF to use |

---
