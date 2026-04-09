# viro_fake_lidar

## Package Overview

Viro Fake Lidar is a high-performance utility designed to simulate 2D laser scan data directly from a static **Occupancy Grid Map**. By utilizing real-time **Transform (TF)** lookups, the node projects virtual rays into the environment, enabling the robot to "see" walls and obstacles even in the absence of a physical LiDAR sensor. This package is critical for hardware bring-up, navigation testing, and system diagnostics in headless or sensor-sparse environments.

---

## 🔦 How the Fake Lidar Works (The "Ghost Flashlight")

Imagine the robot is holding a "Ghost Flashlight" in a room. It doesn't actually see the real world; instead, it looks at a blueprint (the Map) and its own location on that blueprint.

```mermaid
graph LR
    A[<b>Static Map</b><br/>Occupancy Grid] --> D{<b>Ray-Caster</b><br/>Node Logic}
    B[<b>Robot Pose</b><br/>TF: map -> base_scan] --> D
    
    subgraph "Projection Engine"
    D --> D1[<b>Angle Calculation</b><br/>Beam orientation]
    D1 --> D2[<b>Grid Traversal</b><br/>Step-by-step check]
    D2 --> D3[<b>Obstacle Detection</b><br/>Calculate Distance]
    end
    
    D3 --> E[<b>Laser Scan</b><br/>sensor_msgs/msg/LaserScan]
```

### The 3-Step Logic
1.  **The Orientation**: The simulator looks at the robot's current heading on the map. For every "beam" (e.g., 360 beams for a $360^\circ$ scan), it calculates the exact world angle.
2.  **The Step-by-Step Scan**: It starts at the robot's center and "walks" forward along each beam in small increments (e.g., 2.5cm steps).
3.  **The Wall Hit**: As soon as it hits a pixel on the map that is marked as "Occupied" (black), it stops walking. That distance is recorded as the **Range**, and the "shininess" (Intensity) is set to 1.0.

---

### Mathematical Analysis

The node implements a 2D ray-casting algorithm to derive distance from a discretized occupancy grid.

#### 1. Ray Projection
Given the robot's pose on the map $(x_0, y_0, \theta_0)$, the world coordinate of a beam at distance $r$ and relative angle $\phi$ is calculated as:

$$
\mathbf{P}(r) = 
\begin{bmatrix} 
x_0 + r \cos(\theta_0 + \phi) \\
y_0 + r \sin(\theta_0 + \phi) 
\end{bmatrix}
$$

#### 2. Grid Index Mapping
To check for obstacles, the continuous world coordinate $\mathbf{P}(r)$ is mapped to the grid cell indices $(m_x, m_y)$ using the map's resolution $\delta$ and origin $\mathbf{O}$:

$$
m_x = \lfloor \frac{P_x - O_x}{\delta} \rfloor , \quad m_y = \lfloor \frac{P_y - O_y}{\delta} \rfloor
$$

#### 3. Occupancy Invariant
The ray traversal for a specific angle $\phi$ terminates at distance $r^*$ such that:
$$
r^* = \min \{ r \in [R_{min}, R_{max}] \mid \text{Grid}(m_x, m_y) \geq \tau \}
$$
where $\tau$ is the occupancy threshold (typically 50%). If no cell satisfies the condition, the range is set to $R_{max}$ with an intensity of $0.0$.

---

## Input / Output

### Subscribed Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | The static map used for ray-casting. |
| `/tf` | `tf2_msgs/msg/TFMessage` | Requires transform from the map frame to the laser frame. |

### Published Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `scan` | `sensor_msgs/msg/LaserScan` | Simulated 2D LiDAR data. |

---

## Parameters (TL;DR)

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `min_range` | `double` | `0.12` | Minimum detection distance (m). |
| `max_range` | `double` | `3.5` | Maximum detection distance (m). |
| `min_angle` | `double` | `0.0` | Start of FOV (rad). |
| `max_angle` | `double` | `6.28` | End of FOV (rad). |
| `sample_count` | `int` | `360` | Number of laser beams per scan. |
| `sampling_frequency` | `double`| `10.0` | Scan refresh rate (Hz). |
| `frame_id` | `string` | `"base_scan"`| The sensor's TF frame. |

---

## Technical Features

- **Intensity Simulation**: Distinguishes between "Wall Hits" (Intensity: 1.0) and "Empty Space" (Intensity: 0.0), enabling testing of intensity-aware localization.
- **Dynamic TF Integration**: Automatically tracks the robot's movement through map-space, ensuring the scan origin is always physically consistent.
- **Heuristics Fallback**: If the map is unavailable, the node initializes in a "Safety Mode," publishing max-range scans to keep navigation modules alive during initialization.
