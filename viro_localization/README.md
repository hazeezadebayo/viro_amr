# Viro Localization (MCL)

Viro Localization is a robust C++ implementation of **Monte Carlo Localization (MCL)**. It uses a probabilistic "Particle Filter" to fuse laser scans and wheel odometry, estimating the robot's exact 2D pose within a known map.

---

## 🚀 How the Robot Finds Itself (The "Guessing Game")

Imagine you place the robot in a room blindfolded. It knows what the room looks like (the Map), but it doesn't know where it is.

To solve this, the robot creates **500 imaginary copies of itself** called **Particles**. Each particle guesses a different coordinate. As the robot moves and uses its laser scanner (taking the blindfold off), it compares what the laser sees to what the map says. Particles that guess right survive; particles that guess wrong are deleted.

Here is the exact flow of how our upgraded code processes this:

```mermaid
graph TD
    classDef hardware fill:#1f2937,stroke:#3b82f6,stroke-width:2px,color:#fff
    classDef algorithm fill:#065f46,stroke:#60a5fa,stroke-width:2px,color:#fff
    classDef critical fill:#7f1d1d,stroke:#f87171,stroke-width:2px,color:#fff

    A["Wheel Encoders<br/>/odom"]:::hardware -->|"Movement Delta<br/>(dx, dy, dyaw)"| B["1. Motion Model (Predict)<br/>motion_model.cpp"]:::algorithm
  
    B -->|"I moved forward 1m!"| C{"Add Drift Noise<br/>(The Alphas)"}:::critical
    C -->|"Move all 500 particles<br/>in slightly different ways"| D["2. Observation Model (Correct)<br/>observationModel.cpp"]:::algorithm
  
    L["LIDAR Scanner<br/>/scan"]:::hardware -->|"I see a wall at 2m!"| D
    M["Static Map<br/>/map"]:::hardware -->|"Likelihood Field"| D

    D -->|"Cube the Probability<br/>Sharpen the weights!"| E{"Score the Particles"}:::critical
    E -->|"Particle 12: 99% match<br/>Particle 404: 1% match"| F["3. Resampling<br/>resampling.cpp"]:::algorithm
  
    F -->|"Delete losers, clone winners"| G["4. Consensus (Mean)<br/>mcl.cpp"]:::algorithm
    G -->|"Average of clones = True Pose"| H["5. TF Broadcast<br/>Publish map -> odom TF"]:::algorithm
```

---

## 🧠 Deep Dive into the Upgraded Code

Here is how they work under the hood!

### 1. The Motion Model (Predicting Movement)

When the robot turns its wheels, it relies on Odometry to guess how far it moved. However, wheels slip! If we just blindly trusted the wheels, the robot would quickly get lost.

To fix this, we **inject purposeful noise** into our 500 particles every time the robot moves. If the robot turns 90 degrees, some particles turn 88 degrees, and some turn 92 degrees.

**The Upgrade:** In differential-drive robots, *turning in place* does not shift the robot sideways very much. If we inject too much translation noise during a turn, the 500 particles will violently shatter across the room! We tuned the `alpha` parameters in `viro_nav.launch.xml` to fix this:

```xml
<!-- viro_nav.launch.xml -->
<param name="alpha_trans_trans"   value="0.1"/>   <!-- 10% drift moving forward -->
<param name="alpha_trans_rotate"  value="0.02"/>  <!-- Barely any sideways drift when turning! -->
<param name="alpha_rotate_trans"  value="0.02"/>  <!-- Barely any angle drift when moving forward -->
<param name="alpha_rotate_rotate" value="0.1"/>   <!-- 10% angle drift when turning -->
```

### 2. The Observation Model (Correcting the Guess)

Once the 500 particles have moved, the robot activates its LIDAR. Each particle asks: *"If I am the real robot, do my laser hits match the walls on the map?"*

If a particle is perfectly aligned, its laser hits register a `1.0` (100%) probability. If it hits empty space, it registers a floor of `0.001` (0.1%).

**The Upgrade (Cubic Sharpening):** We used to just average these probabilities. But if you average them, a "great" particle and a "meh" particle end up with scores that are too similar ($0.13$ vs $0.11$). This meant bad particles survived! We upgraded `observationModel.cpp` to **cube the probabilities** ($x^3$), which artificially sharpens the math. A great hit stays great ($1.0^3 = 1.0$), but a "meh" hit gets mathematically slaughtered ($0.1^3 = 0.001$).

```cpp
// observationModel.cpp
double hit_probability = getProbFromLikelihoodMap(hit_x, hit_y);

// 🚀 THE UPGRADE: Cube the probability! 
// This severely punishes particles that don't perfectly align with the map walls.
sum_probabilities += hit_probability * hit_probability * hit_probability;
```

### 3. Resampling (Survival of the Fittest)

Now that every particle has a score, we play Darwin. The algorithm lines up all 500 particles on a roulette wheel. The particles with massive "Cubed Scores" take up 90% of the wheel. The mathematically slaughtered particles take up almost 0%.

When we spin the wheel 500 times to pick the next generation, the bad particles are deleted entirely, and the perfect particles are cloned dozens of times. The cloud instantly snaps to the exact location of the robot!

---

## 👁️ Visual Inertial Odometry (VIO)

Alongside MCL, the `viro_localization` package also ships with a highly efficient Visual Inertial Odometry (`viro_vio_node`) implementation. It fuses raw IMU kinematics with Monocular Computer Vision to track the robot precisely between LIDAR scans.

### 🔄 The VIO Architecture Flow

Instead of massive memory-bloating descriptors, we rely on high-speed sparse Optical Flow and strict frame-to-frame sliding window math to guarantee stable scaling!

```mermaid
graph TD
    classDef hardware fill:#1f2937,stroke:#3b82f6,stroke-width:2px,color:#fff
    classDef algorithm fill:#065f46,stroke:#60a5fa,stroke-width:2px,color:#fff
    classDef critical fill:#7f1d1d,stroke:#f87171,stroke-width:2px,color:#fff

    I["IMU Sensor<br/>/imu"]:::hardware -->|"Angular Vel (w)<br/>Linear Accel (a)"| IK["1. Kinematic Integrator<br/>(Eigen Quaternions)"]:::algorithm
    IK -->|"High Hz Rotation<br/>Drifts over time"| F{"Complementary Fusion"}:::critical

    C["RGB Camera<br/>/camera/rgb/image_raw"]:::hardware -->|"MONO8 Image"| ST["2. Shi-Tomasi Detector<br/>(Corner Extraction)"]:::algorithm
    ST -->|"Pixel Coordinates"| LK["3. Lucas-Kanade<br/>(Optical Flow)"]:::algorithm
    LK -->|"Track Pixels Frame-to-Frame"| PNP["4. Scale Propagation<br/>(Sliding Window PnP)"]:::algorithm
    
    PNP -->|"Drift-Free Rotation<br/>Uncalibrated Metric Translation"| F

    F -->|"Camera orientation corrects IMU<br/>IMU provides metric scale"| POSE["VIO Pose Payload"]:::algorithm
```

1. **Kinematic Integration**: The `IMU` class actively integrates raw acceleration and angular velocity in high-Hz real-time using Eigen Small-Angle Quaternions.
2. **Vision Tracking**: The `Camera` class completely avoids heavy Descriptor Matchers (like SIFT/FLANN). It uses **Shi-Tomasi** for feature detection and **Lucas-Kanade Optical Flow** to track pixel movement.
3. **Triangulation vs Memory Bloat**: During initialize, it computes an Essential Matrix and uses `cv::triangulatePoints` to plot local 3D points. Instead of storing a massive global map (which crashes standard VO), it bounds its memory rigorously! Every subsequent frame runs `cv::solvePnPRansac` strictly against the surviving inliers of the last frame, propagating metric scale effortlessly before culling old points!

---

## SCAN MATCHING (LIDAR ODOMETRY)

The `ViroScanMatching` module provides reliable, incremental odometry by comparing sequential 2D Laser Scans using a custom, high-frequency **Iterative Closest Point (ICP)** algorithm.

### 🧠 Logic & Algorithm
The module implements a **Point-to-Point ICP** approach optimized for high-speed execution:

1.  **Preprocessing**: Incoming `LaserScan` messages are projected into a 2D Euclidean coordinate system ($x, y$) centered on the robot's `base_footprint`.
2.  **Nearest Neighbor Association**: For every point in the current scan, the algorithm identifies the closest point in the previous scan within a strict distance threshold ($d_{max} = 0.5m$).
3.  **Optimal Transformation (SVD)**:
    -   Computes the centroids (means) of the associated point sets: $\bar{p}_s, \bar{p}_t$.
    -   Constructs the cross-covariance matrix: $W = \sum (p_{s,i} - \bar{p}_s)(p_{t,i} - \bar{p}_t)^T$.
    -   Performs **Singular Value Decomposition (SVD)** on $W$ to solve the orthonormal Procrustes problem.
4.  **Rotation & Translation**:
    -   The optimal rotation $R$ is derived as $V \cdot U^T$.
    -   The optimal translation $t$ is calculated as $\bar{p}_t - R \cdot \bar{p}_s$.
5.  **Odometry Integration**: The relative transform is multiplied into the global `current_pose_` and published to `/lidar_odom`.

### 🛡️ Numerical Stability
- **Diagonal Covariance**: Unlike naive implementations, `ViroScanMatching` publishes a strictly diagonal covariance matrix (X: 0.02, Y: 0.02, Yaw: 0.05) to prevent EKF filter divergence.
- **Finite Check**: Every pose is validated using `std::isfinite` before publication to ensure no `nan` values corrupt the sensor fusion pipeline.

## Architectural Flow
```mermaid
graph TD
    MapServer[Map Server] -->|GetMap Service| MCL[ViroMCL Node]
    Lidar[Lidar Data] -->|/scan| MCL
    Lidar -->|/scan| ScanMatching[ViroScanMatching Node]
    Camera[Camera/IMU] -->|/camera/rgb/image_raw| VIO[ViroVIO Node]
    
    MCL -->|Correction| TF[TF Tree: map -> odom]
    ScanMatching -->|/lidar_odom| EKF[EKF Filter Node]
    VIO -->|/vio_pose| EKF
    Sim[Ignition Sim] -->|/odom_sim| EKF
    
    EKF -->|/odom| TF[TF Tree: odom -> base_footprint]
    EKF -->|/odom| Controller[Navigation Controller]
```

---

## 🛠️ Node Interfaces

### Subscribed Topics

| Topic                 | Node                     | Type                                        | Description                                      |
| :-------------------- | :----------------------- | :------------------------------------------ | :----------------------------------------------- |
| `/map`              | `viro_localization`    | `nav_msgs/OccupancyGrid`                  | The static map (generates the Likelihood Field). |
| `/scan`             | `viro_localization`    | `sensor_msgs/LaserScan`                   | 2D LIDAR data for wall-matching.                 |
| `/initialpose`      | `viro_localization`    | `geometry_msgs/PoseWithCovarianceStamped` | Seed coordinate (where the robot wakes up).      |
| `/imu`              | `viro_vio_node`        | `sensor_msgs/Imu`                         | Raw acceleration and angular velocity.           |
| `/camera/rgb/image` | `viro_vio_node`        | `sensor_msgs/Image`                       | Monocular vision stream.                         |

### Published Topics

| Topic               | Node                     | Type                          | Description                                            |
| :------------------ | :----------------------- | :---------------------------- | :----------------------------------------------------- |
| `/mcl_pose`       | `viro_localization`    | `geometry_msgs/PoseStamped` | The mathematical average of the surviving clones.      |
| `/particle_cloud` | `viro_localization`    | `nav2_msgs/ParticleCloud`   | Visual output of the 500 ghosts in RViz.               |
| `/likelihood_map` | `viro_localization`    | `nav_msgs/OccupancyGrid`    | Debug map showing proximity blur to walls.             |
| `/tf`             | `viro_mcl_node`            | `tf2_msgs/TFMessage`        | The critical `map` -> `odom` correction broadcast. |
| `/vio_pose`       | `viro_vio_node`            | `geometry_msgs/PoseStamped` | The absolute odometry track generated by the VIO node.   |
| `/lidar_odom`     | `viro_scanmatching_node`   | `nav_msgs/Odometry`         | Laser-based ICP odometry source. |
