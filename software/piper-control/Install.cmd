@echo off
setlocal
cd /d "%~dp0"
py -3.14 -m pip install --only-binary=:all: --upgrade --target "%LOCALAPPDATA%\PiperPilotLocal\deps" hidapi==0.16.0
if errorlevel 1 goto fail
wsl.exe -d Ubuntu-22.04 -- python3 -c "import numpy; print('Ubuntu NumPy',numpy.__version__)"
if errorlevel 1 goto fail
echo Ready. Open 1-Simulator.cmd to practice with the wired PS4 controller.
pause
exit /b 0
:fail
echo Setup failed. See README for requirements.
pause
exit /b 1
