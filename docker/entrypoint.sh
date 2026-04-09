#!/bin/bash
# set -e removed to prevent exit on rviz2 crash

# Source ROS2
source /opt/ros/humble/setup.bash

# Build workspace if src exists
if [ -d "/home/viro_ws/src/viro" ]; then
    cd /home/viro_ws
    # Use ament_cmake_auto for viro_nav
    set -x
    echo "Forcing workspace build..."
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash
    set +x

    # Workspace Configuration
    export IGN_GAZEBO_RESOURCE_PATH=/home/viro_ws/src/viro/viro_description:/home/viro_ws/src/viro/viro_launch/worlds:/opt/ros/humble/share
    export TURTLEBOT3_MODEL=burger
    
    # Operational Settings
    export VIRO_MODE=${VIRO_MODE:-viro_nav}
    export USE_SIM=${USE_SIM:-true}
    export USE_FAKE_LIDAR=${USE_FAKE_LIDAR:-false}

    echo "Starting Viro AMR -> Mode: ${VIRO_MODE} | Sim: ${USE_SIM} | Fake Lidar: ${USE_FAKE_LIDAR}"

    # Centralized Launch Call for All Modes
    ros2 launch viro_launch multi_mode.launch.py \
        mode:=${VIRO_MODE} \
        use_sim:=${USE_SIM} \
        use_fake_lidar:=${USE_FAKE_LIDAR} &
    VIRO_PID=$!

    echo "Viro AMR Simulation Orchestrated via multi_mode.launch.py"

    # Run tests if requested
    if [ "${RUN_TESTS:-false}" = "true" ]; then
        echo "Waiting for topics to stabilize before testing..."
        sleep 15
        echo "Running validation tests for mode: ${VIRO_MODE:-viro_nav}..."
        if [ "${VIRO_MODE}" = "viro_slam" ]; then
            /home/viro_ws/src/viro/viro_launch/sh/validate_mapping.sh
        elif [ "${VIRO_MODE}" = "nav2" ]; then
            /home/viro_ws/src/viro/viro_launch/sh/validate_nav2.sh
        elif [ "${VIRO_MODE}" = "slam" ]; then
            /home/viro_ws/src/viro/viro_launch/sh/validate_cartographer.sh
        else
            /home/viro_ws/src/viro/viro_launch/sh/validate_navigation.sh
        fi
        echo "Validation tests complete."
    fi

    # Stay alive even if processes die
    tail -f /dev/null
fi

exec "$@"
