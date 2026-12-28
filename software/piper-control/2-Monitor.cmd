@echo off
setlocal
title PiPER-X 2-Monitor
cd /d "%~dp0"
py -3.14 -B pilot.py monitor
set "result=%errorlevel%"
if not "%result%"=="0" pause
exit /b %result%
