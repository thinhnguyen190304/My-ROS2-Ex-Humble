#!/bin/bash
echo "=== BẮT ĐẦU CÀI ĐẶT ROS 2 JAZZY (UBUNTU 24.04) + GAZEBO HARMONIC ==="
echo "Quá trình này có thể mất 15-30 phút tùy mạng."
echo "Vui lòng nhập mật khẩu Ubuntu khi được hỏi."

# Kiểm tra locale UTF-8
sudo apt update && sudo apt install -y locales curl software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Thêm source list ROS 2
sudo add-apt-repository -y universe
sudo apt update && sudo apt install -y curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Cài ROS 2 Jazzy Desktop
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools

# Gazebo Harmonic (ros_gz), ros2_control cho Gazebo, công cụ RQT
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-rqt-joint-trajectory-controller \
  ros-jazzy-rqt-image-view

# Setup môi trường
if ! grep -q "source /opt/ros/jazzy/setup.bash" ~/.bashrc; then
  echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
fi

echo "=== CÀI ĐẶT HOÀN TẤT! Mở terminal mới hoặc chạy: source ~/.bashrc ==="
