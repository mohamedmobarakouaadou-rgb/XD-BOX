@echo off
setlocal
title PiPER-X 1-Simulator
cd /d "%~dp0"
py -3.14 -B pilot.py sim
set "result=%errorlevel%"
if not "%result%"=="0" pause
exit /b %result%
