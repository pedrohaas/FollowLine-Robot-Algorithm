#!/bin/bash
# voiture_start.sh
# Started automatically by systemd on boot.
# Launches the full ROS stack + ROS bag recorder in parallel.
# On SIGTERM (systemctl stop / Ctrl+C), both processes are stopped cleanly.

set -e

# Wait for hardware to stabilize (I2C bus, USB camera)
sleep 15

source /opt/ros/kilted/setup.bash
export ROS_DOMAIN_ID=7
source /home/pi/voiture2A-ros-main/install/setup.bash

# Create timestamped bag folder
TIMESTAMP=$(date +"%Y-%m-%d_%H-%M-%S")
BAG_DIR="/home/pi/bags/run_${TIMESTAMP}"
mkdir -p /home/pi/bags

echo "[voiture] Starting ROS stack and bag recorder — session: ${TIMESTAMP}"

# Start bag recorder in background
# NOTE: /image_raw and /camera/debug are excluded (too large, images saved by image_saver_node)
ros2 bag record \
    /cmd_vel \
    /cmd_vel_auto \
    /line_error \
    --storage mcap \
    --output "${BAG_DIR}" &
BAG_PID=$!

# Start the main launch file in background
ros2 launch voiture_bringup robot.launch.py &
LAUNCH_PID=$!

# Trap SIGTERM and SIGINT to stop both processes cleanly
# This runs when: systemctl stop, Ctrl+C, or RPi shutdown sequence
cleanup() {
    echo "[voiture] Shutdown signal received — stopping gracefully..."
    kill -SIGINT "${LAUNCH_PID}" 2>/dev/null
    sleep 3
    kill -SIGINT "${BAG_PID}"   2>/dev/null
    wait "${LAUNCH_PID}" 2>/dev/null
    wait "${BAG_PID}"    2>/dev/null
    echo "[voiture] Bag saved to: ${BAG_DIR}"
    echo "[voiture] Shutdown complete."
}
trap cleanup SIGTERM SIGINT

# Wait for both processes (script stays alive until both exit)
wait "${LAUNCH_PID}" "${BAG_PID}"
