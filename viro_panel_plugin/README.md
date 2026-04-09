# viro_panel_plugin

## Package Overview
Viro Nav RViz Plugins is a suite of custom visualization and interaction tools for the RViz2 environment. It is designed to provide operators with deep insight into the internal state of the Viro navigation stack, including real-time particle filter clouds, costmap layers, and specialized path-following metrics. The package is built using Qt and the Ogre3D rendering engine to ensure high-performance overlays.

### Technical Analysis
The plugins extend the core RViz2 functionality by implementing custom `Display` and `Tool` classes that handle high-frequency robotic message streams.

#### 1. Volumetric Data Rendering
For probabilistic data such as the `nav2_msgs/ParticleCloud`, the plugin uses an efficient vertex-buffering strategy. Each particle $i$ is represented as a planar arrow with:
- **Geometry**: Defined in the local robot frame and transformed into the `map` frame using the latest TF buffer.
- **Visual Weighting**: Opacity or color intensity is mapped to the particle's log-likelihood $\ell_i$, allowing for a quick intuitive assessment of localization confidence.

#### 2. Human-Robot Interaction (HRI)
The custom "Viro Goal" tool allows for precise target setting. When an operator clicks in the 2D viewport, the plugin performs a **Ray-Plane Intersection** between the camera's optical ray $\mathbf{r}(t) = \mathbf{O} + t\mathbf{d}$ and the ground plane $z=0$. The resulting world-space coordinate $(x, y)$ is then dispatched to the `viro_nav_server` as a new navigation goal.

#### 3. Path Comparison Overlay
Enables concurrent visualization of multiple path types (e.g., global plan vs. local smoothed plan). This is achieved by rendering `nav_msgs/Path` as a continuous spline, using Ogre's BillboardChain class to provide a clear, width-aware representation of the robot's intended sweep.

---

## Technical Features
- **Qt Dashboard**: A side-panel plugin that allows for real-time monitoring of velocity $(v, \omega)$ and current navigation goal status.
- **Dynamic Reconfigure Integration**: Integrated sliders for tweaking `goal_tolerance` and `max_velocity` on-the-fly without restarting nodes.
- **Resource Optimized**: Offloads rendering of static costmaps to the GPU to prevent UI lag during high-frequency sensor updates.

---

## Directory Structure
- `src/`: C++ source code for Qt widgets and Ogre3D display objects.
- `include/`: Header definitions for custom RViz2 extensions.
- `resources/`: Icons and UI definition files (.ui) for the Qt panel.
