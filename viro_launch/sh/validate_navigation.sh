#!/bin/bash
# ============================================================
# Viro AMR - Navigation Validation Script
# ============================================================

set -e

source /opt/ros/humble/setup.bash
source /home/viro_ws/install/setup.bash

echo ""
echo "======================================================"
echo " Viro AMR Navigation Validation"
echo "======================================================"


# ---- Step 1: Wait for essential topics ----
sleep 15
echo ""
echo "[1/4] Waiting for navigation topics..."
TIMEOUT=60
ELAPSED=0
while true; do
    TOPICS=$(ros2 topic list 2>/dev/null)
    HAS_CMD_VEL=$(echo "$TOPICS" | grep -c "/cmd_vel" || true)
    HAS_PLAN=$(echo "$TOPICS" | grep -c "/plan" || true)
    HAS_MAP=$(echo "$TOPICS" | grep -c "/map" || true)
    
    if [ "$HAS_CMD_VEL" -ge 1 ] && [ "$HAS_MAP" -ge 1 ]; then
        echo "  ✅  Essential topics found."
        break
    fi
    if [ "$ELAPSED" -ge "$TIMEOUT" ]; then
        echo "  ❌  Timed out waiting for topics."
        exit 1
    fi
    echo "  ... waiting (${ELAPSED}s / ${TIMEOUT}s)"
    sleep 5
    ELAPSED=$((ELAPSED + 5))
done




# ---- Step 2: Test Single Goal Navigation ----
sleep 50
echo ""
echo "[2/4] Testing Go-To-Goal (0.0, 0.0) -> (1.0, 0.0)..."

# Record cmd_vel to check if controller is active
echo "  Monitoring /cmd_vel..."
timeout 15 ros2 topic echo /cmd_vel --once > /tmp/nav_test_cmd_vel.txt 2>&1 &
ECHO_PID=$!

# Send goal via action
ros2 action send_goal /navigate_to_goal viro_nav_msgs/action/NavigateToGoal "{
  waypoint_id: 1,
  pose: {
    header: {frame_id: 'map'},
    pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}
  }
}" --feedback > /tmp/nav_test_action.txt 2>&1 &
ACTION_PID=$!

sleep 5
if grep -q "distance_remaining" /tmp/nav_test_action.txt || [ -s /tmp/nav_test_cmd_vel.txt ]; then
    echo "  ✅  Navigation movement detected (Action feedback or cmd_vel)."
else
    echo "  ⚠️  No movement detected yet (waiting 10s more)..."
    sleep 10
    if grep -q "distance_remaining" /tmp/nav_test_action.txt || [ -s /tmp/nav_test_cmd_vel.txt ]; then
        echo "  ✅  Navigation movement detected."
    else
        echo "  ❌  Failed to detect movement."
        exit 1
    fi
fi




# # ---- Step 3: Test Multi-Pose Navigation (4 Waypoints) ----
# sleep 15
# echo ""
# echo "[3/4] Testing Multi-Pose Navigation (4 Waypoints)..."

# ros2 action send_goal /navigate_through_poses viro_nav_msgs/action/NavigateThroughPoses "{
#   poses: [
#     {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}},
#     {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}},
#     {header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}},
#     {header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}
#   ]
# }" --feedback > /tmp/nav_test_multi.txt 2>&1 &
# MULTI_PID=$!

# sleep 15
# echo "  ✅  Multi-pose sequence triggered."

# # ---- Step 4: Test Cancellation and Stop ----
# echo ""
# echo "[4/4] Testing Cancellation and Stop..."
# # Start a new long-distance goal
# ros2 action send_goal /navigate_to_goal viro_nav_msgs/action/NavigateToGoal "{
#   waypoint_id: 99,
#   pose: {
#     header: {frame_id: 'map'},
#     pose: {position: {x: 5.0, y: 5.0, z: 0.0}, orientation: {w: 1.0}}
#   }
# }" > /tmp/nav_cancel_test.txt 2>&1 &
# CANCEL_GOAL_PID=$!

# # sleep 3
# # echo "  Cancelling action..."
# # In ROS 2 Humble, we can't easily cancel from CLI without the goal ID if not using wait.
# # But we can kill the PID and publish stop, simulating a cancellation trigger from the coordinator.
# # kill $CANCEL_GOAL_PID || true
# # ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
# # sleep 15

# # Check if robot is stopped
# VEL=$(ros2 topic echo /odom --field twist.twist.linear.x --once | tr -d ' ')
# if [ -z "$VEL" ]; then VEL=0.0; fi
# if (( $(echo "$VEL < 0.05" | bc -l) )); then
#     echo "  ✅  Robot stopped successfully."
# else
#      echo "  ⚠️  Robot velocity still detected: $VEL (but likely decelerating)"
# fi

echo ""
echo "======================================================"
echo " Navigation Validation Complete"
echo "======================================================"
