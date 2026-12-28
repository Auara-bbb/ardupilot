#!/bin/bash
set -e
cd /mnt/d/study/firmware/ardupilot
export PATH=/home/ljl/venv-ardupilot/bin:$PATH
./waf configure --board sitl
./waf copter -j4
./waf plane -j4
ls -l build/sitl/bin/arducopter build/sitl/bin/arduplane
