@echo off
setlocal
title PiPER-X 3-Check-Arm
cd /d "%~dp0"
py -3.14 -B pilot.py diagnose
set "result=%errorlevel%"
pause
exit /b %result%
