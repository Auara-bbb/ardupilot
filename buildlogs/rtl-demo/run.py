# AP_FLAKE8_CLEAN
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from pymavlink import mavutil

demo = Path(__file__).resolve().parent
repo = demo.parents[1]


def replay(path):
    link = mavutil.mavlink_connection(str(path))
    mode = None
    armed = False
    samples = []
    while True:
        msg = link.recv_match(type=['HEARTBEAT', 'SIMSTATE'])
        if msg is None:
            break
        if msg.get_type() == 'HEARTBEAT' and msg.type == 2:
            mode = msg.custom_mode
            armed = bool(msg.base_mode & 128)
        elif msg.get_type() == 'SIMSTATE' and mode is not None:
            samples.append((msg.lat, msg.lng, mode, armed))
    link.close()
    flight = [i for i, sample in enumerate(samples) if sample[3]]
    if not flight:
        raise RuntimeError('No armed SITL samples')
    segment = samples[max(0, flight[0]-1):flight[-1]+2]
    lat, lon = segment[0][:2]
    lon_scale = 0.01113195 * math.cos(math.radians(lat / 1e7))
    points = [[round((x-lon)*lon_scale, 4), round((y-lat)*0.01113195, 4), mode] for y, x, mode, _ in segment]
    if not any(p[2] == 6 for p in points):
        raise RuntimeError('No RTL segment')
    template = (demo / 'view.html.in').read_text()
    (demo / 'latest.html').write_text(template.replace('RECORDS', json.dumps([['latest.tlog', points]])))
    print('SIMSTATE landing error %.1f cm' % (100 * math.hypot(*points[-1][:2])))


with tempfile.TemporaryDirectory(prefix='rtl-test-') as work:
    root = Path(work) / 'sitl'
    root.mkdir()
    subprocess.run(['tar', '-xf', str(demo / 'sitl.tar.gz'), '-C', str(root)], check=True)
    env = dict(os.environ, GIT_DIR=str(repo / '.git'), GIT_WORK_TREE=str(root), GIT_OPTIONAL_LOCKS='0')
    command = [sys.executable, 'Tools/autotest/autotest.py', '--speedup=2', 'test.Copter.SkybrushRTKHomeRTL']
    print('SITL: GUIDED -> 20 m -> RTL. Optional Mission Planner TCP 127.0.0.1:5762', flush=True)
    with (demo / 'test.log').open('w') as log:
        result = subprocess.run(command, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT)
    if result.returncode:
        print((demo / 'test.log').read_text()[-1200:])
        sys.exit(result.returncode)
    tlog, = root.glob('*.tlog')
    replay(tlog)
    shutil.copyfile(tlog, demo / 'latest.tlog')
