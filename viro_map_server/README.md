# viro_map_server

## Package Overview
Viro Map Server is the static environment management module for the Viro AMR stack. It handles the deserialization of 2D occupancy grids from image-based floorplans (PGM/PNG) and provides a standardized ROS 2 service for distributing these maps to localization and planning modules.

### Mathematical Analysis
The server performs a mapping from a discrete image space $\mathcal{I} = \{ (u, v) : u < W, v < H \}$ to a continuous metric world space $\mathcal{W} \in \mathbb{R}^2$.

#### 1. Pixel-to-World Transformation
Given an image with resolution $R$ [meters/pixel] and a map origin $\mathbf{O} = [x_o, y_o]^T$, any pixel $(u, v)$ is projected into the world frame $(x, y)$ as:
$$\begin{bmatrix} x \\ y \end{bmatrix} = \begin{bmatrix} x_o \\ y_o \end{bmatrix} + R \cdot \begin{bmatrix} u \\ (H - 1 - v) \end{bmatrix}$$
This transformation accounts for the inversion of the image y-axis, ensuring that the metric space follows a standard Right-Handed Cartesian system.

#### 2. Occupancy Quantization
The server translates pixel intensity $I(u, v)$ into an occupancy probability $P \in [0, 100]$ or $-1$ (Unknown). The quantization logic follows:
- **Lethal Obstacle ($P=100$):** If $1.0 - \frac{I(u, v)}{255} > T_{occupied}$.
- **Free Space ($P=0$):** If $1.0 - \frac{I(u, v)}{255} < T_{free}$.
- **Unknown Territory ($P=-1$):** Otherwise.
This allows the stack to gracefully handle varying levels of sensor noise in pre-recorded maps.

---

## Input / Output

### Published Topics
| Topic | Type | Description |
| :--- | :--- | :--- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | The static 2D occupancy grid broadcasted to the stack. |

### Services
| Service | Type | Description |
| :--- | :--- | :--- |
| `get_map` | `nav_msgs/msg/OccupancyGrid` | Synchronous service to retrieve the currently loaded map. |

---

## Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `map_yaml_path` | `string` | `""` | Full path to the map metadata YAML file. |

---

## Technical Features
- **YAML Deserialization**: Automatically parses map metadata including resolution, origin, and occupancy thresholds.
- **Efficient Memory Management**: Stores the grid in a single contiguous buffer for rapid service responses.
- **ROS 2 Integration**: Uses `rclcpp` native parameter handling to simplify integration into multi-mode launches.
