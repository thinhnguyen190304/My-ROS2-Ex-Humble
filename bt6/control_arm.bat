@echo off
title --- MOVEIT ARM CONTROL (RViz) ---
color 0D
cls
echo ========================================================
echo        DIEU KHIEN CANH TAY BANG MOVEIT (RViz)
echo ========================================================
echo.
echo HUONG DAN:
echo 1. Cho RViz hien len (co the mat 10-20 giay).
echo 2. Ben trai panel "Motion Planning", chon tab "Planning".
echo 3. Dung chuot keo cac "Interactive Markers" (vong tron mau)
echo    dau canh tay de chon vi tri moi.
echo 4. Bam nut "Plan" de tinh toan duong di.
echo 5. Bam nut "Execute" de robot thuc hien (khi simulation dang chay).
echo.
echo ========================================================
call "%~dp0ros_wsl.bat" arm-moveit
