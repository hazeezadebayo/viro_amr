# Viro Websocket - ROS 2 Web Integration POC

This directory contains a Proof of Concept (POC) for connecting a web-based interface to the Viro AMR navigation stack using [roslibjs](https://github.com/RobotWebTools/roslibjs) and [Rosbridge](http://wiki.ros.org/rosbridge_suite).

## 📁 Directory Structure
- `index.html`: The frontend interface with control buttons and status display.
- `ros_demo.js`: Logic for connecting to ROS, subscribing to topics, and publishing commands.
- `package.json`: Dependency manifest for `roslib`.

## 🛠️ Prerequisites
Ensure you have the ROS 2 Bridge suite installed:
```bash
sudo apt update
sudo apt install ros-humble-rosbridge-suite
```

## 🚀 How to Run

### 1. Launch Rosbridge Server
In a new terminal (inside the Viro environment), start the websocket bridge:
```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```
*Note: Default port is 9090.*

### 2. Install Dependencies (Optional)
If `node_modules` is missing, install it:
```bash
npm install
```

### 3. Open the Interface
Open `index.html` in your favorite web browser.

### 4. Interactions
- **Status**: Should show "successful" once connected to the bridge.
- **Publish Message**: Sends a test string to the `chatter` topic.
- **TurtleBot Control**:
    - Use **Forward**, **Backward**, **Left**, **Right** to send velocity commands to `/cmd_vel`.
    - Note: The current implementation in `ros_demo.js` publishes a burst of commands for 10 seconds per click for demonstration purposes.

## ⚠️ Configuration
If running in a Docker container or remote server, ensure the URL in `ros_demo.js` matches your network setup:
```javascript
const ros = new ROSLIB.Ros({ url: "ws://localhost:9090" });
```
Update `localhost` to the robot's IP if necessary.
