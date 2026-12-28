#!/bin/bash
cd /mnt/d/study/firmware/ardupilot
for v in Rover Tracker Copter Plane Sub Blimp; do
    echo "=== $v ==="
    python3 Tools/autotest/logger_metadata/parse.py --vehicle "$v" || echo "FAILED $v"
done
