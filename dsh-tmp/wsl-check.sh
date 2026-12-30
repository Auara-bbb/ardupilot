#!/bin/bash
set -x
ls -l /home/ljl/venv-ardupilot/bin/python3
/home/ljl/venv-ardupilot/bin/python3 -V
/home/ljl/venv-ardupilot/bin/python3 -c 'import pymavlink, MAVProxy; print("pymavlink+MAVProxy ok")'
cd /mnt/d/study/firmware/ardupilot
file build/sitl/bin/arducopter 2>/dev/null || true
git status --short | head -10
