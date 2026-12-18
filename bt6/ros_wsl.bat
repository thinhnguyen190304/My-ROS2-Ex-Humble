@echo off
rem Wrapper chung: chay bt6/run_ros.sh trong WSL, tu dong lay dung duong dan cua repo.
rem Co the doi distro bang bien moi truong ROS_WSL_DISTRO (mac dinh: Ubuntu-24.04).
setlocal
if "%ROS_WSL_DISTRO%"=="" set "ROS_WSL_DISTRO=Ubuntu-24.04"
if "%~1"=="" (
  echo Cach dung: ros_wsl.bat {build^|simulate^|robot^|arm^|arm-easy^|arm-moveit^|grasp attach^|camera^|debug-cmd^|test-move}
  exit /b 1
)
set "SCRIPT_DIR=%~dp0"
wsl -d %ROS_WSL_DISTRO% -- bash -c "SCRIPT_DIR='%SCRIPT_DIR%'; cd \"$(wslpath -u \"$SCRIPT_DIR\")\" && ./run_ros.sh %*"
if errorlevel 1 (
  echo.
  echo [LOI] Lenh that bai. Kiem tra WSL distro '%ROS_WSL_DISTRO%' va ROS 2 da duoc cai chua.
  pause
)
endlocal
