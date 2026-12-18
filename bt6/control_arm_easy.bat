@echo off
title --- PRO ARM CONTROL (RQT JOINT TRAJECTORY CONTROLLER) ---
color 0E
cls
echo ========================================================
echo        DIEU KHIEN CANH TAY THAT TRONG GAZEBO
echo ========================================================
echo.
echo HUONG DAN:
echo 1. Mot cua so RQT se hien ra.
echo 2. Chon "controller_manager" trong danh sach (neu chua chon).
echo 3. Chon "arm_controller" hoac "gripper_controller" de dieu khien.
echo 4. Nhan nut [ON] mau do de kich hoat thanh truot.
echo.
echo => LUU Y: CAI NAY DIEU KHIEN ROBOT THAT TRONG GAZEBO!
echo ========================================================
call "%~dp0ros_wsl.bat" arm-easy
