@echo off
title CAMERA VIEW (RQT)
echo ===================================================
echo   DANG MO MAN HINH CAMERA...
echo ===================================================
echo.
echo HUONG DAN:
echo 1. Mot cua so rqt_image_view se hien len.
echo 2. O goc tren ben trai, chon topic anh cua robot
echo    (vi du /camera/image_raw).
echo 3. Neu chua thay topic, bam nut Refresh.
echo.
call "%~dp0ros_wsl.bat" camera
