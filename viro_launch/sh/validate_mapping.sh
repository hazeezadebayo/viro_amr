#!/bin/bash
# ============================================================
# Viro AMR - Mapping Validation Script (ROBUST)
# ============================================================

set -e

source /opt/ros/humble/setup.bash
source /home/viro_ws/install/setup.bash

echo ""
echo "======================================================"
echo " Viro AMR Mapping Validation"
echo "======================================================"

# ---- Step 1: Check essential topics ----
echo ""
echo "[1/6] Waiting for /scan and /odom topics..."
TIMEOUT=60
ELAPSED=0
while true; do
    TOPICS=$(ros2 topic list 2>/dev/null)
    HAS_SCAN=$(echo "$TOPICS" | grep -c "/scan" || true)
    HAS_ODOM=$(echo "$TOPICS" | grep -c "/odom" || true)
    if [ "$HAS_SCAN" -ge 1 ] && [ "$HAS_ODOM" -ge 1 ]; then
        echo "  ✅  /scan and /odom are active."
        break
    fi
    if [ "$ELAPSED" -ge "$TIMEOUT" ]; then
        echo "  ❌  Timed out waiting for /scan and /odom."
        exit 1
    fi
    echo "  ... waiting (${ELAPSED}s / ${TIMEOUT}s)"
    sleep 3
    ELAPSED=$((ELAPSED + 3))
done

# ---- Step 2: Wait for /map publication ----
echo ""
echo "[2/6] Waiting for /map publication from RBPF SLAM..."
ELAPSED=0
while true; do
    TOPICS=$(ros2 topic list 2>/dev/null)
    if echo "$TOPICS" | grep -q "/map"; then
        echo "  ✅  /map topic is active."
        break
    fi
    if [ "$ELAPSED" -ge "$TIMEOUT" ]; then
        echo "  ❌  Timed out waiting for /map."
        exit 1
    fi
    echo "  ... waiting for SLAM initialization (${ELAPSED}s / ${TIMEOUT}s)"
    sleep 5
    ELAPSED=$((ELAPSED + 5))
done

# ---- Step 3: Record initial map info ----
echo ""
echo "[3/6] Recording initial /map info..."
# Give the node a moment to publish the first message
sleep 2
BEFORE=$(ros2 topic echo /map --field info --once 2>&1 | grep -E 'width|height' || true)
if [ -z "$BEFORE" ]; then
    echo "  ⚠️  Could not read initial map info (possibly no data yet)."
else
    echo "  Before move: $BEFORE"
fi

# ---- Step 4: Move the robot ----
echo ""
echo "[4/6] Moving robot to trigger SLAM update..."
# Move forward significantly (0.5m)
for i in {1..30}; do
    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' > /dev/null 2>&1
    sleep 0.1
done

# Stop robot
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' > /dev/null 2>&1
sleep 3

# ---- Step 5: Verify map changed or data exists ----
echo ""
echo "[5/6] Verifying map data..."
AFTER=$(ros2 topic echo /map --field info --once 2>&1 | grep -E 'width|height' || true)
echo "  After move: $AFTER"

if [ -n "$AFTER" ]; then
    echo "  ✅  Map data successfully published."
else
    echo "  ❌  No map data detected."
    exit 1
fi

# ---- Step 6: Save map ----
echo ""
echo "[6/6] Saving map to /home/viro_ws/src/viro/viro_launch/maps/viro_map..."
mkdir -p /home/viro_ws/src/viro/viro_launch/maps
ros2 run nav2_map_server map_saver_cli -t /map -f /home/viro_ws/src/viro/viro_launch/maps/viro_map --ros-args -p use_sim_time:=true

if [ -f /home/viro_ws/src/viro/viro_launch/maps/viro_map.yaml ]; then
    echo "  ✅  Map saved successfully!"
else
    echo "  ❌  Failed to save map."
    exit 1
fi

echo ""
echo "======================================================"
echo " Mapping Validation PASSED"
echo "======================================================"
