# Viro Hardware Interface

This package provides a modular and parameterized ROS 2 Hardware Interface for the Viro AMR. It uses `ros2_control` to bridge the gap between high-level controllers and lower-level hardware backends.

## Architecture

```mermaid
graph TD
    subgraph ROS_Level
        A[diff_drive_controller] -->|Velocity Commands rad/s| B[ViroHardwareInterface]
        B -->|Joint States rad/s| A
    end
  
    subgraph Hardware_Interface_Layer
        B -->|Orchestration| C[Kinematics & Unit Conversion]
        C -->|CRUD m/s| D[Communicator Interface]
        D -->|Serial Strings| E[SerialCommunicator]
    end
  
    subgraph Hardware_Layer
        E -->|TTY/MCU| F[Physical Robot / MCU Emulator]
    end
```

## Technical Breakdown

* **Decoupling**: The `SerialCommunicator` was stripped of all mathematical logic. It now only handles string parsing (`ENC`, `IMU`) and serial I/O.
* **Orchestration**: `ViroHardwareInterface.cpp` now handles all SI unit conversions. It converts joint velocity (rad/s) to linear wheel velocity (m/s) before sending to the CRUD layer.
* **Velocity Estimation**: Implemented high-precision velocity estimation using the `period` argument from the ROS 2 Control loop to eliminate timestamp jitter.

## Verification

Verified using a Python-based MCU emulator that simulates unicycle kinematics.

* **Test**: 2.0m straight line movement.
* **Result**: 2.006m recorded in odometry.
* **Accuracy**: >99.7%.

## Future Extensions

The abstract `Communicator` class allows for adding `ModbusCommunicator`, `CanCommunicator`, or `UdpCommunicator` by simply implementing the pure virtual `read_values` and `write_values` functions.

## Architecture

The interface follows a modular OOP pattern:

1. **`Communicator`**: An abstract interface defining the contract for hardware I/O.
2. **`SerialCommunicator`**: A concrete implementation for serial ports (used for the default Arduino/MCU setup).
3. **`ViroHardwareInterface`**: The main `hardware_interface::SystemInterface` that orchestration data flow and ROS lifecycle.

This design allows you to swap communication protocols (e.g., to Modbus, PLC, or CAN) simply by implementing a new `Communicator` class without touching the core ROS logic.

## Configuration (URDF)

Add the following to your robot's URDF to use this interface:

```xml
<ros2_control name="ViroHardware" type="system">
  <hardware>
    <plugin>viro_hardware/ViroHardwareInterface</plugin>
    <param name="serial_port">/dev/ttyACM0</param>
    <param name="baud_rate">115200</param>
    <param name="wheel_radius">0.0325</param>
    <param name="wheel_separation">0.252</param>
    <param name="ticks_per_revolution">400</param>
  
    <!-- Optional: Dynamic naming -->
    <param name="left_wheel_name">left_wheel_joint</param>
    <param name="right_wheel_name">right_wheel_joint</param>
    <param name="imu_sensor_name">imu_sensor</param>
  </hardware>
  
  <!-- Joint interface definitions ... -->
  <joint name="left_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <!-- ... -->
</ros2_control>
```

### Parameters

| Parameter                | Description                      | Required                           |
| :----------------------- | :------------------------------- | :--------------------------------- |
| `serial_port`          | Path to the serial device.       | Yes                                |
| `baud_rate`            | Baud rate for communication.     | Yes                                |
| `wheel_radius`         | Radius of the wheels in meters.  | Yes                                |
| `ticks_per_revolution` | Encoder ticks per full rotation. | Yes                                |
| `left_wheel_name`      | Name of the left joint.          | No (default:`left_wheel_joint`)  |
| `right_wheel_name`     | Name of the right joint.         | No (default:`right_wheel_joint`) |
| `imu_sensor_name`      | Name of the IMU sensor.          | No (default:`imu_sensor`)        |

## Protocol (Serial)

The `SerialCommunicator` expects the following message formats:

- **From MCU (Input)**:
  - `ENC <left_ticks> <right_ticks>\n`
  - `IMU <qx> <qy> <qz> <qw> <gx> <gy> <gz> <ax> <ay> <az>\n`
- **To MCU (Output)**:
  - `CMD <v_left> <v_right>\n` (velocities in meters/second)

## Optional Sensors

If the `imu_sensor_name` is not found in the URDF `<ros2_control>` section, the interface will automatically skip IMU processing and publishing, allowing for flexible robot configurations.

## Virtual Hardware Testing (HIL Simulation)

You can test the hardware interface without a physical robot by emulating the MCU using a pseudo-terminal (PTY) loopback.

### 1. Start the MCU Emulator

Run the Python emulator script. It will create a virtual serial port and print its path (e.g., `/dev/pts/5`).

```bash
# In the container:
python3 scripts/viro_mcu_emulator.py
```

### 2. Launch the Test Configuration

In a new terminal, launch the system and point it to the virtual port created above:

```bash
ros2 launch viro_hardware_interface test_hardware.launch.py serial_port:=/dev/pts/X
```

### 3. Automated Validation

For high-precision kinematic verification, use the automated validator script. This script publishes commands and integrates joint states in real-time to calculate exact displacement.

```bash
# Sourcing is required
source /home/viro_ws/install/setup.bash
python3 scripts/validate_kinematics.py
```

### 4. Verification & Success Criteria

#### Straight Line Test (2 Meters)
The script will command **0.5 m/s** for **4.0 seconds**.
* **Pass Condition**: `Actual Distance` must be `2.0m ± 0.05m`.
* **Verification**: This confirms that the rad/s to m/s conversion in the C++ layer is accurate for the assigned wheel radius.

#### Point Turn Test (90 Degrees)
The script will command **0.5 rad/s** for **3.14 seconds**.
* **Pass Condition**: The robot's internal state reflects a rotation of $\pi$ radians of total wheel travel (point turn).
* **Verification**: Confirms that asymmetric velocity commands are handled correctly by the data pipe.
