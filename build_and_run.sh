#!/usr/bin/env bash
# One-shot build and run script
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$SCRIPT_DIR"

# If the workspace path has spaces/parentheses, copy to a safe path
if [[ "$WS_DIR" =~ [[:space:]] || "$WS_DIR" == *"("* || "$WS_DIR" == *")"* ]]; then
    SAFE_WS_DIR="/tmp/traffic_robot_sim_ws_sanitized"
    rm -rf "$SAFE_WS_DIR"
    mkdir -p "$SAFE_WS_DIR"
    cp -a "$WS_DIR/src" "$SAFE_WS_DIR/"
    WS_DIR="$SAFE_WS_DIR"
    echo "[INFO] Using sanitized workspace copy: $WS_DIR"
fi

echo "╔══════════════════════════════════════════════════════════════╗"
echo "║       Traffic Sign Detection Robot – ROS2 Jazzy / RViz2     ║"
echo "╚══════════════════════════════════════════════════════════════╝"

# ── Check model file ────────────────────────────────────────────────────────
MODEL_SRC="${1:-$HOME/best_model.h5}"
if [ ! -f "$MODEL_SRC" ]; then
    echo ""
    echo "[WARN] best_model.h5 not found at: $MODEL_SRC"
    echo "       Usage:  ./build_and_run.sh /path/to/best_model.h5"
    echo "       The simulation will run but traffic sign classification"
    echo "       will be disabled until the model file is present."
    echo ""
fi

# ── Source ROS2 ─────────────────────────────────────────────────────────────
source /opt/ros/jazzy/setup.bash

# ── Build workspace ─────────────────────────────────────────────────────────
cd "$WS_DIR"
echo "[1/3] Building workspace..."
colcon build --symlink-install --packages-select traffic_robot_sim 2>&1 | tail -5
source "$WS_DIR/install/setup.bash"

# ── Copy model file if provided ─────────────────────────────────────────────
if [ -f "$MODEL_SRC" ] && [ "$MODEL_SRC" != "$HOME/best_model.h5" ]; then
    cp "$MODEL_SRC" "$HOME/best_model.h5"
    echo "[2/3] Copied best_model.h5 to ~/best_model.h5"
elif [ "$MODEL_SRC" == "$HOME/best_model.h5" ] && [ -f "$HOME/best_model.h5" ]; then
    echo "[2/3] Model file already at ~/best_model.h5"
else
    echo "[2/3] Skipping model copy (file not found)"
fi

# Resolve final model path for launch argument
RESOLVED_MODEL="$HOME/best_model.h5"
if [ ! -f "$RESOLVED_MODEL" ]; then
    RESOLVED_MODEL=""
fi

# ── Launch ───────────────────────────────────────────────────────────────────
echo "[3/3] Launching simulation..."
echo ""
echo "  All-in-one ROS 2 simulation (no Gazebo needed):"
echo "    • Synthetic physics engine (differential drive)"
echo "    • Synthetic camera (traffic sign images)"
echo "    • CNN traffic sign detector"
echo "    • RViz2 visualization"
echo ""
echo "  Press Ctrl+C to stop."
echo ""

LAUNCH_PID=""

cleanup() {
    if [ -n "$LAUNCH_PID" ] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo ""
        echo "[INFO] Stopping simulation..."
        kill -TERM "$LAUNCH_PID" 2>/dev/null || true
        wait "$LAUNCH_PID" 2>/dev/null || true
    fi
}

trap cleanup INT TERM

ros2 launch traffic_robot_sim sim.launch.py model_path:="$RESOLVED_MODEL" &
LAUNCH_PID=$!
wait "$LAUNCH_PID" || true
