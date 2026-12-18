@echo off
title --- GRASP CONTROL (MoveIt attach/detach) ---
color 0B
cls
echo ========================================================
echo           LOGIC GRASP CONTROL (Attach/Detach)
echo ========================================================
echo.
echo 1. Bam phim [A] de GAP (Attach)
echo 2. Bam phim [D] de NHA (Detach)
echo 3. Bam [Ctrl+C] de THOAT
echo.
echo ========================================================
:menu
set /p userinput="Lua chon (a/d): "
if /i "%userinput%"=="a" (
    echo Dang GAP...
    call "%~dp0ros_wsl.bat" grasp attach
    goto menu
)
if /i "%userinput%"=="d" (
    echo Dang NHA...
    call "%~dp0ros_wsl.bat" grasp detach
    goto menu
)
echo Lua chon khong hop le!
goto menu
