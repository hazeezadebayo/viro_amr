# viro_controller

## Package Overview
Viro Controller is a high-fidelity local motion control module that translates global paths into precise robot velocity commands $(v, \omega)$. It features a sophisticated **Model Predictive Control (MPC)** solver and a robust **LQR-based** feedback controller to ensure smooth and accurate trajectory tracking in dynamic environments.

### Mathematical Analysis
The controller solves the path-following problem by minimizing the deviation from the reference trajectory while adhering to the robot's kinematic constraints.

#### 1. Model Predictive Control (MPC)
The MPC implementation uses the **Ceres Solver** to perform non-linear optimization over a receding horizon $N$. The objective function $J$ minimizes tracking error, control effort, and jerk:
$$J = \sum_{k=1}^N \left( \| \mathbf{x}_k - \mathbf{x}_{ref,k} \|^2_Q + \| \mathbf{u}_k - \mathbf{u}_{target} \|^2_R + \| \Delta \mathbf{u}_k \|^2_S \right)$$
Where the state evolution follows the unicycle model:
$$\begin{bmatrix} x_{k+1} \\ y_{k+1} \\ \theta_{k+1} \end{bmatrix} = \begin{bmatrix} x_k \\ y_k \\ \theta_k \end{bmatrix} + \begin{bmatrix} v_k \cos \theta_k \\ v_k \sin \theta_k \\ \omega_k \end{bmatrix} \Delta t$$
The solver produces an optimal sequence of linear and angular velocities, with only the first command issued to the robot (Receding Horizon Principle).

#### 2. Geometric Feedback Control (LQR-style)
For lower computational overhead, a geometric controller approximates the LQR law by combining distance, heading, and cross-track errors:
- **Linear Velocity:** $v = K_p \sqrt{\Delta x^2 + \Delta y^2}$
- **Angular Velocity:** $\omega = K_\theta (\theta_{desired} - \theta) + K_{ct} e_{cross\_track}$
This ensures asymptotic stability toward the path tangent.

---

## Input / Output

### Services
| Service | Type | Description |
| :--- | :--- | :--- |
| `get_twist` | `viro_nav_msgs/srv/GetTwist` | Computes the required velocity given the current pose and the target path. |

---

## Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `dt` | `double` | `0.1` | Time step for MPC prediction and control loop. |
| `horizon` | `int` | `10` | Number of steps in the look-ahead prediction horizon. |
| `target_velocity`| `double` | `0.5` | Nominal linear velocity for the robot to maintain. |
| `k_dist` | `double` | `1.0` | Proportional gain for distance error (Feedback mode). |
| `k_heading` | `double` | `1.0` | Proportional gain for heading error (Feedback mode). |
| `k_cross` | `double` | `0.1` | Gain for cross-track error correction. |

---

## Technical Features
- **Path Downsampling**: Optimizes global paths for local control to reduce Ceres solver iterations.
- **Auto-Diff Integration**: Uses Ceres' Automatic Differentiation for high-performance Jacobian computation.
- **Path Smoothing**: Integrated post-solver filtering to prevent motor jitter during high-curvature turns.
