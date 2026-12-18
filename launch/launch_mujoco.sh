#!/usr/bin/env bash
# ═══════════════════════════════════════════════════════════════════
#  Launch the ik_arm + MuJoCo combined ROS 2 launch file
# ═══════════════════════════════════════════════════════════════════
#
#  Usage:
#    ./launch/launch_mujoco.sh                        # physics (headless)
#    ./launch/launch_mujoco.sh physics none           # explicit default
#    ./launch/launch_mujoco.sh visualize              # mirror joint_states
#    ./launch/launch_mujoco.sh visualize window       # GLFW window
#
#  Prerequisites: ROS 2 Jazzy and the colcon workspace are sourced, and the
#  ik_arm + ik_sim packages are built (colcon build --packages-select ik_arm ik_sim).
#  The project-local .venv is selected automatically when present.
# ═══════════════════════════════════════════════════════════════════

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MODE="${1:-physics}"
RENDER="${2:-none}"

if [ -f /opt/ros/jazzy/setup.bash ]; then
    # setup.bash needs bash; this script runs under bash.
    source /opt/ros/jazzy/setup.bash
fi

if [ -x "$SCRIPT_DIR/.venv/bin/python" ]; then
    export IK_SIM_PYTHON="$SCRIPT_DIR/.venv/bin/python"
    export PATH="$SCRIPT_DIR/.venv/bin:$PATH"
fi

if ! command -v ros2 >/dev/null 2>&1; then
    echo "error: ros2 not found; source /opt/ros/jazzy/setup.bash first" >&2
    exit 1
fi

echo "═══ ik_sim — ik_arm + MuJoCo ═══"
echo "  Mode:       $MODE"
echo "  Render:     $RENDER"
echo "  Python:     ${IK_SIM_PYTHON:-$(command -v python3.12 || command -v python3)}"
echo "════════════════════════════════"

exec ros2 launch ik_sim ik_arm_with_mujoco.launch.py \
    "mode:=$MODE" \
    "render_mode:=$RENDER"
