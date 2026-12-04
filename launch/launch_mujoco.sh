#!/usr/bin/env bash
# ═══════════════════════════════════════════════════════════════════
#  Launch MuJoCo Sim Node for ik_arm
# ═══════════════════════════════════════════════════════════════════
#
#  Usage:
#    ./launch/launch_mujoco.sh                        # visualize mode
#    ./launch/launch_mujoco.sh physics                # physics mode
#    ./launch/launch_mujoco.sh physics offscreen      # + offscreen rendering
#
#  Prerequisites: ROS2 Jazzy sourced, colcon build done
# ═══════════════════════════════════════════════════════════════════

SCRIPT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MODE="${1:-visualize}"
RENDER="${2:-none}"

# Source ROS2 (adjust path if needed)
if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
fi

echo "═══ ik_sim — MuJoCo Sim Node ═══"
echo "  Mode:       $MODE"
echo "  Render:     $RENDER"
echo "  Python:     $(which python3.12)"
echo "═══════════════════════════════════"

exec python3.12 "$SCRIPT_DIR/scripts/mujoco_sim_node.py" \
    --ros-args \
    -p "mode:=$MODE" \
    -p "render_mode:=$RENDER"
