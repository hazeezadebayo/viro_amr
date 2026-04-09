okay

--- 

## 1. Cartographer SLAM (Ceres-Optimized Submapping)

```mermaid
flowchart TD
    V1["Variables<br/>xi = robot pose in 2D SE(2): (x, y, theta)<br/>M = occupancy probability grid / local submap<br/>p_i = individual lidar point after projection<br/>T_xi = pose transform derived from xi<br/>M_smooth = smoothed occupancy surface used by optimizer"]

    A["Input Node: sensor_msgs/LaserScan<br/>Type: ordered 1D array of range measurements r = [r1, r2, ..., rn]<br/>Each r_i is a distance measured along a known beam angle<br/>Source: lidar hardware / ROS laser driver<br/>Purpose: raw polar sensor observation"]
    A --> B["Morph 1: Polar-to-Cartesian Projection<br/>Output: point cloud P = {p_i}<br/>Type: std::vector<Point2D> or equivalent point cloud container<br/>Math: x_i = r_i * cos(theta_i), y_i = r_i * sin(theta_i)<br/>Meaning: converts scan rays into 2D geometric points in the sensor frame<br/>Why: optimization and mapping operate more naturally on Cartesian coordinates than on polar ranges"]

    B --> C["Morph 2: Scan Matching via Ceres<br/>Output: refined pose estimate xi*<br/>Type: nonlinear least-squares optimization result<br/>Objective: argmin_xi Σ (1 - M_smooth(T_xi(p_i)))^2<br/>Meaning: choose the pose that makes projected points best agree with occupied regions in the map<br/>Why: this is the core localization step that reduces pose error"]
    
    C --> D["Morph 3: Local Submap Update<br/>Output: updated occupancy grid / local submap<br/>Type: OccupancyGrid with log-odds representation<br/>Update rule: l(c) ← l(c) + l_hit for occupied evidence, or l(c) ← l(c) + l_miss for free-space evidence<br/>Meaning: convert scan evidence into Bayesian map updates<br/>Why: the map must accumulate evidence over time rather than treat each scan independently"]
    
    D --> E["Morph 4: Global Pose Graph Integration<br/>Output: global graph constraint set / optimized trajectory<br/>Type: sparse pose graph (SPA-style optimization problem)<br/>Constraint form: minimize Σ ||T_ij - (T_i^-1 T_j)||^2<br/>Meaning: add relative pose constraints between keyframes/submaps<br/>Why: local scan matching alone can drift; graph optimization distributes error globally and corrects loop closure drift"]
```

---

## 2. RBPF SLAM (Rao-Blackwellized Particle Filter)

```mermaid
flowchart TD
    V2["Variables<br/>x_t = robot trajectory state at time t<br/>m_t = map estimate at time t<br/>w_i = importance weight of particle i<br/>u_t = control input at time t<br/>z_t = sensor observation at time t"]

    A["Input Node: geometry_msgs/Twist<br/>Type: velocity command<br/>Linear component: v_x or forward speed<br/>Angular component: omega around z-axis<br/>Source: mobile base controller / odometry interface<br/>Purpose: describes how the robot intends to move"]
    A --> B["Morph 1: Motion Update / Proposal Sampling<br/>Output: set of particle trajectories {x_t^(1), x_t^(2), ..., x_t^(N)}<br/>Type: sampled pose hypotheses<br/>Math: x_t = f(x_(t-1), u_t, epsilon)<br/>Meaning: propagate each particle through the motion model while injecting process noise epsilon<br/>Why: the filter must represent uncertainty in motion"]
    
    B --> C["Morph 2: Scan-Matching Weight Assignment<br/>Output: likelihood-based particle score w_i<br/>Type: unnormalized probability weight<br/>Math: w_i ∝ p(z_t | m_(t-1), x_t^(i))<br/>Meaning: evaluate how compatible the observed scan is with the map under each hypothesized pose<br/>Why: particles that explain the data better should have higher influence"]
    
    C --> D["Morph 3: Weight Normalization<br/>Output: normalized weights such that Σ w_i = 1<br/>Type: probability distribution over the particle set<br/>Meaning: convert arbitrary scores into a valid categorical distribution<br/>Why: resampling requires normalized weights and the particle set must remain probabilistically interpretable"]
    
    D --> E["Morph 4: Resampling<br/>Output: new particle set with duplicated high-probability particles and removed low-probability particles<br/>Type: stochastic universal sampling or equivalent resampler<br/>Meaning: collapse unlikely hypotheses and preserve promising ones<br/>Why: prevents particle degeneracy and keeps computational effort focused on plausible states"]
```

---

## 3. Visual Inertial Odometry (VIO)

```mermaid
flowchart TD
    V3["Variables<br/>R = orientation / rotation matrix or quaternion state<br/>v = velocity vector<br/>p = position vector<br/>b_a = accelerometer bias<br/>b_omega = gyroscope bias<br/>f = tracked visual landmark / feature"]

    A1["Input Node: Raw IMU Measurement<br/>Type: 6-DoF inertial sample<br/>Accelerometer units: m/s^2<br/>Gyroscope units: rad/s<br/>Purpose: observe short-term body motion at high frequency"]
    A1 --> B["Morph 1: IMU Pre-integration<br/>Output: delta rotation, delta velocity, delta position over a time interval<br/>Type: residual factor in tangent space (often SO(3) / Lie algebra form)<br/>Math: Delta_R = ∫ (omega - b_omega) dt<br/>Meaning: compress many high-rate IMU samples into one optimization factor<br/>Why: this reduces computation while preserving motion constraints"]

    A2["Input Node: Image Frame<br/>Type: cv::Mat or equivalent image matrix<br/>Example size: 640x480 or camera-dependent resolution<br/>Purpose: provide visual structure for feature tracking"]
    A2 --> C["Morph 2: Feature Extraction and Tracking<br/>Output: set of 2D tracked points or feature tracks across frames<br/>Type: std::vector<Point2D> / track database<br/>Process: KLT or ORB tracking<br/>Meaning: identify repeatable image landmarks and follow them over time<br/>Why: visual correspondence is used to estimate relative motion and triangulate structure"]
    
    B --> D["Morph 3: Sliding Window Factor Graph Optimization<br/>Output: optimized state history over the recent time window<br/>Type: factor graph with states, bias terms, and landmark variables<br/>Objective: minimize Σ ||z - h(x, f)||^2 + ||r_imu||^2<br/>Meaning: jointly refine pose, velocity, bias, and landmark structure using both inertial and visual constraints<br/>Why: the combination is more accurate and less drift-prone than either modality alone"]
    C --> D
```

---

## 4. Laser / Scan Matching (SVD implementation)

```mermaid
flowchart TD
    V4["Variables<br/>P = source point set<br/>Q = target point set<br/>mu_p = centroid of P<br/>mu_q = centroid of Q<br/>R = rotation matrix<br/>t = translation vector"]

    A["Input Node: float[N] range array<br/>Type: lidar ranges in polar coordinates<br/>Purpose: raw scan to be converted into geometric points"]
    A --> B["Morph 1: Polar-to-Cartesian Point Construction<br/>Output: 3xN or 2xN point matrices P and Q<br/>Type: matrix of points<br/>Math: p_i = [r_i cos(theta_i), r_i sin(theta_i), 0]^T<br/>Meaning: represent scan points as coordinates in Euclidean space<br/>Why: rigid transform estimation requires points, not distances"]
    
    B --> C["Morph 2: Centroid Computation and Centering<br/>Output: zero-mean point sets P' and Q'<br/>Type: centered matrices<br/>Math: P' = P - mu_p, Q' = Q - mu_q<br/>Meaning: remove translation so the rotation can be estimated independently first<br/>Why: SVD-based alignment becomes simpler and numerically stable after centering"]
    
    C --> D["Morph 3: Cross-Covariance Construction<br/>Output: H = P' * Q'^T<br/>Type: 3x3 covariance / correlation matrix<br/>Meaning: measure how the two point sets co-vary across axes<br/>Why: the covariance matrix contains the rotational relationship between the two scans"]
    
    D --> E["Morph 4: SVD-Based Rotation Recovery<br/>Output: rotation matrix R<br/>Type: orthonormal 3x3 matrix<br/>Math: H = U Σ V^T, then R = V U^T<br/>Meaning: compute the best-fit rigid rotation that aligns the source set to the target set<br/>Why: this yields the least-squares optimal rotation under standard assumptions"]
```

---

## 5. Adaptive Monte Carlo Localization (AMCL)

```mermaid
flowchart TD
    V5["Variables<br/>x = particle pose hypothesis<br/>L = likelihood field map<br/>w = particle weight<br/>n = number of particles<br/>sigma = sensor noise scale<br/>epsilon = error bound for adaptive sampling"]

    A["Input Node: sensor_msgs/LaserScan<br/>Type: raw lidar observation<br/>Purpose: compare observed scan against the known map"]
    A --> B["Morph 1: Likelihood Field Evaluation<br/>Output: likelihood score for each particle<br/>Type: double precision Gaussian weight<br/>Math: w = exp(-d^2 / sigma^2)<br/>Meaning: a particle is better if its predicted scan points are close to occupied map cells<br/>Why: this converts map distance into a probabilistic score"]
    
    B --> C["Morph 2: Adaptive Particle Count Selection (KLD-Sampling)<br/>Output: required number of particles n_limit<br/>Type: adaptive population control rule<br/>Math: n_limit = f(k, epsilon, confidence)<br/>Meaning: increase particle count when uncertainty is high and reduce it when pose is well constrained<br/>Why: this avoids wasting compute when the estimate is already stable"]
```

---

## 6. Kalman Filter States (EKF/UKF)

```mermaid
flowchart TD
    V6["Variables<br/>x = state vector<br/>P = covariance matrix<br/>K = Kalman gain<br/>Q = process noise covariance<br/>R = measurement noise covariance<br/>H = measurement Jacobian"]

    A["Input Node: Prior State<br/>State: (x_(k-1), P_(k-1))<br/>Meaning: best estimate before incorporating the next motion and measurement step"]
    A --> B["Morph 1: Prediction Step<br/>Output: a priori estimate (x', P')<br/>Type: predicted state vector and covariance matrix<br/>Math: x' = f(x, u); P' = F P F^T + Q<br/>Meaning: propagate the state through the process model<br/>Why: predicts where the system should be before seeing the next measurement"]
    
    B --> C["Morph 2: Measurement Residual / Innovation<br/>Output: innovation vector y<br/>Type: difference between actual and predicted measurement<br/>Math: y = z - h(x')<br/>Meaning: compute how surprising the measurement is compared with the prediction<br/>Why: the innovation drives correction"]
    
    C --> D["Morph 3: Posterior Update<br/>Output: corrected state (x_k, P_k)<br/>Type: refined state estimate and reduced covariance<br/>Math: x_k = x' + K y; P_k = (I - K H)P'<br/>Meaning: blend model prediction and measurement using uncertainty-aware weighting<br/>Why: this is the recursive correction step that improves accuracy over time"]
```

---

## 7. C++ OOP: Memory & Logic Morphing

```mermaid
flowchart TD
    V7["Memory / Dispatch Variables<br/>ABC = abstract base class / interface<br/>vtable = virtual function table<br/>vptr = hidden pointer stored in each object instance<br/>member state = non-static data stored inside the object"]

    A["Node 1: Abstract Interface Definition<br/>Example: virtual void step() = 0;<br/>Type: pure virtual method declaration<br/>Meaning: declares a required behavior without implementing it<br/>Why: derived classes must provide concrete logic"]
    A --> B["Node 2: Vtable Construction<br/>Type: table of function pointers generated by the compiler<br/>Meaning: maps virtual method slots to concrete function addresses<br/>Why: enables runtime polymorphism through dynamic dispatch"]
    
    B --> C["Node 3: Object Instance Layout<br/>Type: heap or stack allocated object with hidden vptr and member fields<br/>Morph: instance memory → vptr → vtable → method address → CPU jump<br/>Meaning: when a virtual method is called, the runtime follows the object’s vptr to the correct implementation<br/>Why: this is the mechanism behind polymorphic behavior in C++"]
```

# Project Report - Viro AMR

[... algorithmic diagrams above ...]

## Status Summary

### What has been completed
- [x] Initialized navigation stack with EKF and MCL.
- [x] Implemented coverage planner and waypoint manager.
- [x] Refined Viro Panel UI with operator controls.
- [x] Resolved TF conflict between Ignition Gazebo and `robot_localization`.
- [x] Unified frame names (`map`, `odom`, `base_footprint`) across all nodes.
- [x] Diverted simulation ground-truth TF to `/tf_sim` to prevent EKF interference.
- [x] Surgically fixed EKF node startup by flattening parameters and fixing debug paths.
- [x] Resolved RViz plugin corruption by surgically deleting stale `viro_nav_rviz_plugins` artifacts.
- [x] Fixed `cpp_follower.py` crash by implementing resilient YAML loading/retry logic.
- [x] **Stabilized Costmap**: Resolved `SIGABRT` crashes via bounds-checking and fixed initialization race conditions by refactoring the constructor.
- [x] **Hardened Initial Pose Snap**: Implemented a zero-latency `2D Pose Estimate` reset in `ViroMCL` using `TimePointZero` TF fallbacks.
- [x] **Async Node Startup**: Refactored `viro_nav_server` and `viro_costmap_2d` to use non-blocking status-loop initialization.
- [x] **Modular Hardware Interface**: Refactored hardware driver into an OOP-modular system with dynamic parameterization and optional IMU support.

### What is currently in progress
- [ ] Verifying stable localization under motion.
- [ ] Tuning EKF covariances for optimal sensor fusion.

### What remains to be done
- [ ] Final field testing of coverage planner.
- [ ] Stress testing navigation under obstacle-rich environments.
- [ ] Physical hardware testing with MCU serial interface.

### Global Frame Normalization
By normalizing all frame IDs (removing leading slashes) across the simulation plugins and ROS nodes, we've complied with ROS 2 TF2 standards. Combined with the direct simulation bridge for `odom -> base_footprint`, this ensures a perfectly connected and stable TF tree: `map` -> `odom` -> `base_footprint`.

### Localization Snapping
The `ViroMCL` node now supports high-confidence pose resets. When a `/initialpose` is received, the filter doesn't just resample; it forces an immediate `map -> odom` transform calculation using the latest available wheel odometry (`TimePointZero`), ensuring the robot 'snaps' instantly in RViz without being rejected due to simulation time jitter.

### Costmap Stability
The `viro_costmap_2d` node was hardened against memory corruption by implementing strict bounds-checking on LIDAR ray projection. Additionally, the initialization sequence was made asynchronous, allowing the node to wait for its dependencies (static map service and TF tree) without blocking the ROS executor, preventing startup deadlocks.
