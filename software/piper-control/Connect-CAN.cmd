@echo off
setlocal
title PiPER-X Connect-CAN
cd /d "%~dp0"
py -3.14 -B connect.py
set "result=%errorlevel%"
pause
exit /b %result%
