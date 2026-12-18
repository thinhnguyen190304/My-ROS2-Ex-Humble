cmake_minimum_required(VERSION 3.8)
project(my_robot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch rviz worlds config
  DESTINATION share/${PROJECT_NAME}/
)

# Cài teleop/grasp scripts để dùng được bằng `ros2 run my_robot_bringup <script>`
install(
  PROGRAMS
    scripts/arm_teleop.py
    scripts/grasp_logic.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
