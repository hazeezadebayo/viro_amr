#!/bin/bash
# validate_nav2.sh
# Validates that the Nav2 autonomous navigation stack is running correctly in Viro AMR simulation.
# Run this INSIDE the container: ./run_viro.sh shell → then bash /home/viro_ws/src/viro/viro_launch/sh/validate_nav2.sh
#
# Expected mode: nav2
# Example: ./run_viro.sh up  (with VIRO_MODE=nav2)

set -e
source /home/viro_ws/install/setup.bash

PASS="\033[0;32m[PASS]\033[0m"
WARN="\033[0;33m[WARN]\033[0m"
FAIL="\033[0;31m[FAIL]\033[0m"

echo ""
echo "======================================"
echo " Viro AMR — Nav2 Validation          "
echo "======================================"
echo ""

# ── 1. /map topic ─────────────────────────────────────────────────────────────
echo "Check 1/5: Waiting for Map topic /map"
TIMEOUT=60
ELAPSED=0
while true; do
    if ros2 topic list 2>/dev/null | grep -q "/map"; then
        echo -e "$PASS /map topic is active."
        break
    fi
    if [ "$ELAPSED" -ge "$TIMEOUT" ]; then
        echo -e "$FAIL Timed out waiting for /map."
        exit 1
    fi
    sleep 2
    ELAPSED=$((ELAPSED + 2))
done

# ── 2. AMCL initialization ──────────────────────────────────────────────────────────────
echo ""
echo "Check 2/5: Initializing AMCL Pose (0,0)"
# Wait for some lidar data to ensure AMCL can localize
sleep 5

ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{
  header: {frame_id: 'map'},
  pose: {
    pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}},
    covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.06]
  }
}" > /dev/null 2>&1
sleep 5

timeout 10 ros2 topic echo /amcl_pose --once > /tmp/nav2_amcl_check.txt 2>&1 || true
if grep -q "header" /tmp/nav2_amcl_check.txt; then
    echo -e "$PASS /amcl_pose is publishing. AMCL localization is active."
else
    echo -e "$FAIL /amcl_pose not received. AMCL failed to initialize."
    exit 1
fi

# # ── 3. Navigate to pose action server ─────────────────────────────────────────
# echo ""
# echo "Check 3/5: Waiting for Nav2 action server /navigate_to_pose"
# ELAPSED=0
# while true; do
#     if ros2 action list 2>/dev/null | grep -q "navigate_to_pose"; then
#         echo -e "$PASS /navigate_to_pose action server is available."
#         break
#     fi
#     if [ "$ELAPSED" -ge "$TIMEOUT" ]; then
#         echo -e "$FAIL Timed out waiting for /navigate_to_pose."
#         exit 1
#     fi
#     sleep 2
#     ELAPSED=$((ELAPSED + 2))
# done

# # ── 4. Costmap ────────────────────────────────────────────────────────────────
# echo ""
# echo "Check 4/5: Global costmap /global_costmap/costmap"
# timeout 10 ros2 topic echo /global_costmap/costmap --once > /tmp/nav2_costmap_check.txt 2>&1 || true
# if grep -q "header" /tmp/nav2_costmap_check.txt; then
#     echo -e "$PASS Global costmap is publishing."
# else
#     echo -e "$WARN Global costmap not received yet. Planning may fail."
# fi

# # ── 5. Test goal ──────────────────────────────────────────────────────────────
# echo ""
# echo "Check 5/5: Sending a test navigation goal (x=1.0, y=0.0)"

# # Send goal via standard Nav2 action
# ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
#   "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" \
#   --feedback > /tmp/nav2_action_feedback.txt 2>&1 &
# ACTION_PID=$!

# # Record cmd_vel to check if controller is active
# timeout 15 ros2 topic echo /cmd_vel --once > /tmp/nav2_cmd_vel_test.txt 2>&1 &

# echo "  Monitoring for movement..."
# sleep 10

# if grep -q "distance_remaining" /tmp/nav2_action_feedback.txt || [ -s /tmp/nav2_cmd_vel_test.txt ]; then
#     echo -e "$PASS Navigation movement detected."
# else
#     echo -e "$FAIL No movement detected. Check planner/controller logs."
#     kill $ACTION_PID || true
#     exit 1
# fi

echo ""
echo "======================================"
echo " Validation Complete"
echo "======================================"
echo ""
echo "Use RViz2 '2D Nav Goal' tool to send goals interactively."
echo "If AMCL does not converge, use '2D Pose Estimate' to initialise."
echo ""
echo "Override map at launch:"
echo "  ros2 launch viro_launch multi_mode.launch.py mode:=nav2 \\"
echo "    map:=/home/viro_ws/src/viro/viro_launch/maps/my_cartographer_map.yaml"
