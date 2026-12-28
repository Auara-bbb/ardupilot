#!/bin/bash
cd /cygdrive/d/study/firmware/ardupilot
python3 - <<'EOF'
import sys
print(sys.executable)
print(sys.version)
try:
    import pymavlink
    print("pymavlink", pymavlink.__file__)
except Exception as e:
    print("no pymavlink:", e)
try:
    import MAVProxy
    print("MAVProxy", MAVProxy.__file__)
except Exception as e:
    print("no MAVProxy:", e)
EOF
echo "--- autotest help ---"
python3 Tools/autotest/autotest.py --help 2>&1 | head -20
