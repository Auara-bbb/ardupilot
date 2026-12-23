@echo off
cd /d "%~dp0"
wsl.exe -d Ubuntu-24.04 -e bash -c "source /home/ljl/venv-ardupilot/bin/activate && python -u run.py"
if errorlevel 1 (
  echo Test failed. See test.log
  pause
  exit /b 1
)
start "" "%~dp0latest.html"
pause
