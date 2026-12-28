#!/bin/bash
cd /mnt/d/study/firmware/ardupilot
export PATH=/home/ljl/venv-ardupilot/bin:$PATH
export BUILDLOGS=/mnt/d/study/firmware/ardupilot/dsh-tmp/buildlogs
mkdir -p "$BUILDLOGS"
rm -f "$BUILDLOGS/autotest.lck"
python3 -u Tools/autotest/autotest.py --speedup=5 "$@" 2>&1 | tee "$BUILDLOGS/run.log"
exit ${PIPESTATUS[0]}
