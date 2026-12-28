@echo off
setlocal
title PiPER-X 4-Live-Control
cd /d "%~dp0"
py -3.14 -B pilot.py live
set "result=%errorlevel%"
pause
exit /b %result%
