@echo off
setlocal
title PiPER-X Test
cd /d "%~dp0"
wsl.exe -d Ubuntu-22.04 --cd "%cd%" -- env OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover -v
set "result=%errorlevel%"
pause
exit /b %result%
