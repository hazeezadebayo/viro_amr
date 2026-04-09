#!/bin/bash
# validate_cartographer.sh
# Validates that the Cartographer SLAM stack is running correctly in Viro AMR simulation.
# Run this INSIDE the container: ./run_viro.sh shell → then bash /home/viro_ws/src/viro/viro_launch/sh/validate_cartographer.sh
#
# Expected mode: cartographer
# Example: ./run_viro.sh up  (with VIRO_MODE=cartographer in your env or pass mode:=cartographer)

set -e
source /home/viro_ws/install/setup.bash

PASS="\033[0;32m[PASS]\033[0m"
WARN="\033[0;33m[WARN]\033[0m"
FAIL="\033[0;31m[FAIL]\033[0m"

echo ""
echo "======================================"
echo " Viro AMR — Cartographer Validation  "
echo "======================================"
echo ""

# ── 1. /scan topic ────────────────────────────────────────────────────────────
echo "Check 1/4: LiDAR scan topic /scan"
if ros2 topic hz /scan --window 5 2>&1 | grep -q "average rate"; then
    echo -e "$PASS /scan is publishing."
else
    echo -e "$WARN /scan not detected within 5s. Ensure simulator is running and bridge is active."
fi

# ── 2. /map topic from Cartographer ───────────────────────────────────────────
echo ""
echo "Check 2/4: Occupancy grid /map from cartographer_ros"
timeout 10 ros2 topic echo /map --once > /tmp/carto_map_check.txt 2>&1 || true
if grep -q "header" /tmp/carto_map_check.txt; then
    echo -e "$PASS /map is publishing from cartographer_ros."
else
    echo -e "$FAIL /map not received within 10s."
    echo "       Ensure mode:=cartographer was used at launch."
fi

# ── 3. cartographer_node process ──────────────────────────────────────────────
echo ""
echo "Check 3/4: cartographer_node is active"
if ros2 node list 2>/dev/null | grep -q "cartographer_node"; then
    echo -e "$PASS cartographer_node is running."
else
    echo -e "$FAIL cartographer_node not found. Is mode:=cartographer set?"
fi

# ── 4. TF: map → odom → base_footprint ───────────────────────────────────────
echo ""
echo "Check 4/4: TF chain map → base_footprint"
if ros2 run tf2_ros tf2_echo map base_footprint 2>&1 | grep -q "Translation"; then
    echo -e "$PASS TF chain map → base_footprint is active."
else
    echo -e "$WARN TF chain not yet available. Cartographer may still be initializing."
fi

echo ""
echo "======================================"
echo " Summary"
echo "======================================"
echo ""
echo "To SAVE the map, run:"
echo ""
echo "  ros2 run nav2_map_server map_saver_cli \\"
echo "    -f /home/viro_ws/src/viro/maps/my_cartographer_map \\"
echo "    --ros-args -p save_map_timeout:=10000.0"
echo ""
echo "Then restart with mode:=nav2 pointing to the saved map."
