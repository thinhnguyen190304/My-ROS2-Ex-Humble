#!/usr/bin/env bash
# Helper chạy ROS 2 trong WSL/Linux cho dự án my_robot (Humble + Gazebo Classic).
# Cách dùng: ./run_ros.sh <lệnh>
#   build | simulate | robot | arm | arm-easy | arm-moveit | grasp <attach|detach>
#   camera | install-camera | debug-cmd | test-move
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${SCRIPT_DIR}/ros2_ws"
DISTRO="${ROS_DISTRO:-humble}"
ROS_SETUP="/opt/ros/${DISTRO}/setup.bash"
BUILD_PACKAGES=(my_robot_description my_robot_bringup my_robot_moveit_config)

die() { echo "[LỖI] $*" >&2; exit 1; }

[ -f "${ROS_SETUP}" ] || die "Không tìm thấy ${ROS_SETUP}. Hãy cài ROS 2 ${DISTRO} (xem bt6/install_ros2.sh)."

source_setup() {
  set +u
  # shellcheck disable=SC1090
  source "$1"
  set -u
}

source_setup "${ROS_SETUP}"

build_ws() {
  echo "[*] colcon build (${BUILD_PACKAGES[*]})..."
  (cd "${WS_DIR}" && colcon build --symlink-install --packages-select "${BUILD_PACKAGES[@]}")
}

source_ws() {
  if [ -f "${WS_DIR}/install/setup.bash" ]; then
    source_setup "${WS_DIR}/install/setup.bash"
  fi
}

case "${1:-}" in
  build)
    build_ws
    ;;
  simulate)
    build_ws
    source_ws
    ros2 launch my_robot_bringup my_robot_gazebo.launch.py \
      world:="${WS_DIR}/install/my_robot_bringup/share/my_robot_bringup/worlds/final_project.world"
    ;;
  robot)
    source_ws
    python3 "${SCRIPT_DIR}/simple_control.py"
    ;;
  arm)
    source_ws
    python3 "${WS_DIR}/src/my_robot_bringup/scripts/arm_teleop.py"
    ;;
  arm-easy)
    source_ws
    ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
    ;;
  arm-moveit)
    source_ws
    ros2 launch my_robot_moveit_config moveit.launch.py
    ;;
  grasp)
    source_ws
    python3 "${WS_DIR}/src/my_robot_bringup/scripts/grasp_logic.py" "${2:-attach}"
    ;;
  camera)
    source_ws
    ros2 run rqt_image_view rqt_image_view
    ;;
  install-camera)
    sudo apt update
    sudo apt install -y "ros-${DISTRO}-rqt-image-view"
    ;;
  debug-cmd)
    source_ws
    ros2 topic echo /cmd_vel
    ;;
  test-move)
    source_ws
    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
    ;;
  *)
    echo "Cách dùng: $0 {build|simulate|robot|arm|arm-easy|arm-moveit|grasp <attach|detach>|camera|install-camera|debug-cmd|test-move}"
    exit 1
    ;;
esac
