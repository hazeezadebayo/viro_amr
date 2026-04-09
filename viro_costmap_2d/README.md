# viro_costmap_2d

## 🚀 How the Costmap is Built (The "Safety Shield")

The costmap works like a "living" safety shield. It takes a static floor plan and adds a dynamic "glow" around obstacles so the robot never bumps into them.

```mermaid
graph TD
    A[<b>1. The Floor Plan</b><br/>'I need the blueprint!'<br/><i>getMap</i>] --> B[<b>2. The Static Layer</b><br/>'This never changes.'<br/><i>createStaticLayer</i>]
    B --> C[<b>3. Wall Safety Zone</b><br/>'Add a 50cm buffer to every wall!'<br/><i>createInflationLayer</i>]
    
    subgraph "Live Shield (Real-time)"
    C --> D[<b>4. Local Awareness</b><br/>'Where am I standing?'<br/><i>getMapFrameRobotPose</i>]
    D --> E[<b>5. Seeing Obstacles</b><br/>'I see a new box right there!'<br/><i>calculateHitPoint</i>]
    E --> F[<b>6. The Safety Bubble</b><br/>'Add a glowing zone around the box!'<br/><i>calculateInflation</i>]
    end
    
    F --> G[<b>7. The Master Map</b><br/>'Here is our safe path!'<br/><i>publishCostMap2DLayers</i>]
```

### The 7-Step Logic Breakdown

1.  **The Floor Plan (`getMap`)**: The robot asks the map server for the building's blueprint so it knows the permanent walls.
2.  **The Static Layer (`createStaticLayer`)**: It creates a base layer that marks those permanent walls as "deadly" (Cost 100).
3.  **Wall Safety Zone (`createInflationLayer`)**: Robot says: *"Better safe than sorry!"* It uses `calculateInflation` to add a gradient of cost around every wall, so the robot prefers to stay in the middle of hallways.
4.  **Local Awareness (`getMapFrameRobotPose`)**: The robot checks its internal compass (TF) to find exactly where it is in the world.
5.  **Seeing Obstacles (`calculateHitPoint`)**: The robot looks at its live Laser Scan. If it sees something that wasn't on the blueprint (like a person), it converts those laser points into map coordinates.
6.  **The Safety Bubble (`calculateInflation`)**: For every new person or box detected, the robot draws a "Safety Bubble" around them. This ensures the Navigation Planner stays far away from moving objects.
7.  **The Master Map (`publishCostMap2DLayers`)**: It stacks all these layers like transparent sheets of paper and sends the final "Master Map" to the brain.

---

## Package Overview
Viro Costmap 2D is a sophisticated environmental representation module that aggregates multiple data sources into a unified occupancy grid. It facilitates safe navigation by maintaining a layered map that combines static terrain information with real-time dynamic obstacle detection and safety inflation zones.

### Mathematical Analysis
The costmap transforms raw sensor data into a structured grid for path planning.

#### 1. Layered Fusion Logic
The final master costmap $C_{master}$ is a cellular union of independent layers:
$$C_{master}(x, y) = \max(C_{static}, C_{inflation}, C_{obstacle})$$
This ensures that the most restrictive cost (the highest occupancy probability) is always prioritized for safety.

#### 2. Obstacle Projection
Incoming 2D LaserScan data is projected into the global coordinate frame using the robot's current pose $P = [x_r, y_r, \theta]^T$:
$$\begin{bmatrix} x_{obs} \\ y_{obs} \end{bmatrix} = \begin{bmatrix} x_r \\ y_r \end{bmatrix} + \text{range} \cdot \begin{bmatrix} \cos(\theta + \phi_{beam}) \\ \sin(\theta + \phi_{beam}) \end{bmatrix}$$
Cells corresponding to $[x_{obs}, y_{obs}]$ are marked as lethal ($cost=100$).

#### 3. Safety Inflation
To account for the robot's physical dimensions, obstacles are "inflated" by a safety radius $R$. For every cell $(x, y)$ marked as occupied, all neighboring cells within the Euclidean distance $R$ are updated with a high cost. This effectively transforms the point-robot planning problem into a configuration-space problem where the robot's footprint is baked into the terrain.

---

## Input / Output

### Subscribed Topics
| Topic | Type | Description |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Real-time LiDAR data for dynamic obstacle avoidance. |

### Published Topics
| Topic | Type | Description |
| :--- | :--- | :--- |
| `/costmap_2d` | `nav_msgs/msg/OccupancyGrid` | The fused master costmap used by planners. |
| `/static_layer` | `nav_msgs/msg/OccupancyGrid` | Debug view of the static map layer. |
| `/obstacle_layer`| `nav_msgs/msg/OccupancyGrid` | Debug view of real-time projected obstacles. |
| `/inflation_layer`| `nav_msgs/msg/OccupancyGrid` | Debug view of the safety buffer zone. |

### Services
| Service | Type | Description |
| :--- | :--- | :--- |
| `get_costmap_2d` | `viro_nav_msgs/srv/GetCostMap2D`| Synchronous request for the current master costmap. |

---

## Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `obstacle_layer.inflation_radius` | `double` | `0.1` | Local inflation radius for dynamic obstacles. |
| `obstacle_layer.obstacle_range` | `double` | `2.5` | Maximum LiDAR range to consider for obstacle marking. |
| `inflation_layer.inflation_radius`| `double` | `0.5` | Global inflation radius for the static map. |
| `publish_costmap_2d_hz` | `double` | `5.0` | Frequency at which the master costmap is published. |

---

## Technical Performance
- **Asynchronous Updates**: The obstacle layer is processed on a high-frequency timer independent of the static map load.
- **TF Wait Logic**: Includes robust transform monitoring to ensure sensor data is only projected when a valid Map-to-Pose transform is available.
