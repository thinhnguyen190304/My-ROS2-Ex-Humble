#!/bin/bash
echo "====================================================="
echo "  INSTALLING MoveIt 2 for ROS 2 Jazzy"
echo "====================================================="
echo ""
echo "This will install:"
echo "  - MoveIt 2 core packages (move_group, kinematics, planners, moveit_configs_utils)"
echo "  - RQT joint trajectory controller GUI"
echo ""
echo "Time required: ~10-20 minutes"
echo "-----------------------------------------------------"

set -e
sudo apt update

echo "[1/2] Installing MoveIt 2..."
sudo apt install -y ros-jazzy-moveit

echo "[2/2] Installing RQT joint trajectory controller..."
sudo apt install -y ros-jazzy-rqt-joint-trajectory-controller

echo ""
echo "====================================================="
echo "  INSTALLATION COMPLETE!"
echo "====================================================="
echo ""
echo "Verify installation:"
echo "  ros2 pkg list | grep moveit"
echo ""
