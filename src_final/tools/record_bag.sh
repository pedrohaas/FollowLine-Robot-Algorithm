#!/bin/bash
# record_bag.sh
# Records all key topics to a timestamped ROS 2 bag.
# Run this on the Raspberry Pi while the launch is active.
#
# Usage:
#   bash ~/record_bag.sh          (records until Ctrl+C)
#   bash ~/record_bag.sh 60       (records for 60 seconds)

source /opt/ros/kilted/setup.bash
export ROS_DOMAIN_ID=7
source /home/pi/voiture2A-ros-main/install/setup.bash

TIMESTAMP=$(date +"%Y-%m-%d_%H-%M-%S")
BAG_DIR="/home/pi/bags/run_${TIMESTAMP}"

echo "Recording to: ${BAG_DIR}"
echo "Press Ctrl+C to stop."

DURATION_ARG=""
if [ -n "$1" ]; then
    DURATION_ARG="--duration $1"
fi

ros2 bag record \
    /cmd_vel \
    /cmd_vel_auto \
    /line_error \
    --storage mcap \
    --output "${BAG_DIR}" \
    ${DURATION_ARG}

echo "Bag saved to: ${BAG_DIR}"
