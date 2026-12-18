@echo off
title --- ARM CONTROL (KEYBOARD, arm_teleop.py) ---
color 0A
cls
echo ========================================================
echo       BANG DIEU KHIEN CANH TAY (KEYBOARD)
echo ========================================================
echo.
echo   w / s : Vai LEN / XUONG
echo   a / d : Khuyu CO / DUOI
echo   o / c : Ban gap MO / DONG
echo   g / h : GAP (attach) / NHA (detach) vat
echo.
echo   Click chuot vao cua so nay truoc khi bam phim!
echo   CTRL+C de thoat.
echo ========================================================
call "%~dp0ros_wsl.bat" arm
