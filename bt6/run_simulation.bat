@echo off
title --- ROS2 GAZEBO SIMULATION (HOUSE WORLD) ---
color 0E
cls
echo ========================================================
echo       KHOI DONG MO PHONG TRONG CAN NHA (FINAL)
echo ========================================================
echo.
echo DANG KHOI DONG... (colcon build + Gazebo, co the mat 10-30 giay)
echo.
echo ========================================================
call "%~dp0ros_wsl.bat" simulate
