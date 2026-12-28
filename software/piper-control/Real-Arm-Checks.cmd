@echo off
setlocal
title PiPER-X real arm checks
cd /d "%~dp0"
py -3.14 -B pilot.py inspect
set "result=%errorlevel%"
if not "%result%"=="0" pause
exit /b %result%
