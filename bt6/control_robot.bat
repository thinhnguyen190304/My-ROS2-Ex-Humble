@echo off
color 0B
title --- REMOTE LAI XE (simple_control.py) ---
cls
echo ========================================================
echo        REMOTE LAI XE (simple_control.py)
echo ========================================================
echo.
echo    [ U ]      [ I ]      [ O ]
echo   (Cua Trai) (Di Thang) (Cua Phai)
echo        \      ^|      /
echo         \     ^|     /
echo  [ J ] ---( VO LANG )--- [ L ]
echo (Xoay Trai)         (Xoay Phai)
echo               ^|
echo             [ , ]
echo            (Di Lui)
echo.
echo    [ 1 ] Cham   [ 2 ] Vua   [ 3 ] Nhanh   [ K ] Dung
echo    [ CTRL+C ] Thoat
echo.
echo  LUU Y: Canh tay dieu khien rieng bang control_arm_keyboard.bat
echo  QUAN TRONG: Click chuot vao cua so nay truoc khi bam phim!
echo.
echo ========================================================
call "%~dp0ros_wsl.bat" robot
