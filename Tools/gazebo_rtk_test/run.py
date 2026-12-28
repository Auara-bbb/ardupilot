#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Run isolated Gazebo Harmonic + Copter SITL RTL trials on Linux."""
import argparse
import csv
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path

from pymavlink import mavutil

ROOT = Path(__file__).resolve().parents[2]
GZ = Path.home() / "ardupilot_gazebo"
TOPIC = "/world/iris_runway/pose/info"
MODEL = "iris_with_gimbal"
M = mavutil.mavlink
LOCK = "RTL: RTK pad locked"
ACCEPT = "RTL: RTK landing target accepted"
DROP = "RTK trim off: standard landing"
FIELDS = "pair group status locked accepted degraded dx_m dy_m error_m reason".split()


def stop(proc):
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        pass
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    proc.wait()


def launch(stack, folder, log, cmd):
    output = stack.enter_context((folder / log).open("w"))
    proc = subprocess.Popen(cmd, cwd=folder, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    stack.callback(stop, proc)
    return proc


def setup(stack, folder, enabled, gui):
    # Run in a new process per trial so Gazebo transport never reuses a partition.
    os.environ["GZ_PARTITION"] = f"rtl_{os.getpid()}"
    os.environ["GZ_IP"] = "127.0.0.1"
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(GZ / "build")
    os.environ["GZ_SIM_RESOURCE_PATH"] = f"{folder}:{GZ}/models:{GZ}/worlds"
    for kind in (socket.SOCK_STREAM, socket.SOCK_DGRAM):
        with socket.socket(type=kind) as sock:
            sock.bind(("127.0.0.1", 0))
            if kind == socket.SOCK_STREAM:
                tcp = sock.getsockname()[1]
            else:
                udp = sock.getsockname()[1]
    model = folder / MODEL
    shutil.copytree(GZ / "models" / MODEL, model)
    sdf = model / "model.sdf"
    old = "<fdm_port_in>9002</fdm_port_in>"
    if sdf.read_text().count(old) != 1:
        raise RuntimeError("Unexpected Iris FDM port configuration")
    sdf.write_text(sdf.read_text().replace(old, f"<fdm_port_in>{udp}</fdm_port_in>"))
    world = folder / "iris_runway.sdf"
    xml = (GZ / "worlds" / world.name).read_text()
    if not gui:
        xml = xml.replace("<real_time_factor>1.0", "<real_time_factor>0")
    world.write_text(xml)
    params = {"PLND_ENABLED": 0, "SHOW_OPTIONS": 32 if enabled else 0, "SIM_GPS1_ACC": 0.02}
    defaults = ROOT / "Tools/autotest/default_params"
    config = folder / "trial.parm"
    config.write_text("".join(f"{k} {v}\n" for k, v in params.items()))
    files = ",".join(map(str, [defaults / "copter.parm", defaults / "gazebo-iris.parm", config]))
    gz = launch(stack, folder, "gz.log", ["gz", "sim", "-r", *([] if gui else ["-s"]), str(world)])
    sitl = launch(stack, folder, "sitl.log", [
        str(ROOT / "build/sitl/bin/arducopter"), "--model", "JSON", "--defaults", files,
        "--base-port", str(tcp), "--sim-port-out", str(udp), "--sim-address=127.0.0.1", "-I42"])
    for _ in range(150):
        if gz.poll() is not None or sitl.poll() is not None:
            raise RuntimeError("Simulator exited, see gz.log and sitl.log")
        try:
            link = mavutil.mavlink_connection(f"tcp:127.0.0.1:{tcp}", autoreconnect=False, retries=1)
            stack.callback(link.close)
            return link, params
        except OSError:
            time.sleep(0.2)
    raise TimeoutError("SITL connection")


class Flight:
    def __init__(self, link, stack, folder):
        sys.path.append("/usr/lib/python3/dist-packages")
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self.node = Node()
        self.link = link
        self.phase = "init"
        self.folder = folder
        self.events = set()
        self.pose = None
        self.last_pose = 0
        self.last_beat = 0
        self.log = stack.enter_context((folder / "events.txt").open("w", buffering=1))
        self.writer = csv.writer(stack.enter_context((folder / "pose.csv").open("w", newline="")))
        self.writer.writerow(["t", "x", "y", "z", "phase"])
        if not self.node.subscribe(Pose_V, TOPIC, self.update):
            raise RuntimeError("Gazebo subscription failed")
        stack.callback(self.node.unsubscribe, TOPIC)

    def update(self, msg):
        for obj in msg.pose:
            if obj.name == MODEL:
                stamp = msg.header.stamp
                t = stamp.sec + stamp.nsec * 1e-9
                p = obj.position
                self.writer.writerow([t, p.x, p.y, p.z, self.phase])
                self.pose = (t, p.x, p.y, p.z)
                self.last_pose = time.monotonic()
                break

    def wait(self, phase, condition, timeout=240):
        self.phase = phase
        print(phase, flush=True)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            now = time.monotonic()
            if now - self.last_beat > 0.2:
                self.link.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.last_beat = now
            msg = self.link.recv_match(blocking=True, timeout=0.1)
            if not msg:
                continue
            if msg.get_type() == "STATUSTEXT":
                self.events.add(msg.text)
                print(self.pose and self.pose[0], phase, msg.text, file=self.log)
                print(msg.text, flush=True)
            if self.pose and now - self.last_pose > 5:
                raise RuntimeError("Stale Gazebo pose")
            if condition(msg):
                return msg
        raise TimeoutError(phase)

    def delay(self, seconds):
        until = self.pose[0] + seconds
        self.wait(self.phase, lambda m: self.pose[0] >= until)

    def fly(self, params):
        link = self.link
        self.wait("connect", lambda m: m.get_type() == "HEARTBEAT" and m.type == M.MAV_TYPE_QUADROTOR and self.pose)
        for name, value in params.items():
            link.mav.param_request_read_send(1, 1, name.encode(), -1)
            msg = self.wait(name, lambda m: m.get_type() == "PARAM_VALUE" and m.param_id == name, 15)
            if abs(msg.param_value - value) > 1e-5:
                raise RuntimeError(f"{name}={msg.param_value}, expected {value}")
        link.mav.request_data_stream_send(1, 1, M.MAV_DATA_STREAM_ALL, 5, 1)
        self.wait("GPS", lambda m: m.get_type() == "GPS_RAW_INT" and m.fix_type == 6)
        self.delay(15)
        link.set_mode("GUIDED")
        self.wait("GUIDED", lambda m: link.flightmode == "GUIDED")
        self.delay(4)
        start = self.pose
        print("pad", *start, file=self.log)
        link.arducopter_arm()
        self.wait("arm", lambda m: link.motors_armed(), 40)
        link.mav.command_long_send(1, 1, M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 5)
        self.wait("takeoff", lambda m: self.pose[3] - start[3] > 4.6)
        self.delay(2)
        link.mav.set_position_target_local_ned_send(
            0, 1, 1, M.MAV_FRAME_LOCAL_OFFSET_NED, 0x0df8, 20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        self.wait("depart", lambda m: math.dist(start[1:3], self.pose[1:3]) > 19)
        self.delay(3)
        link.set_mode("RTL")
        self.wait("return", lambda m: link.flightmode == "RTL")
        self.wait("RTL", lambda m: not link.motors_armed(), 600)
        self.delay(2)
        end = self.pose
        print("landed", *end, file=self.log)
        with (self.folder / "endpoints.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["stage", "t", "x", "y", "z"])
            writer.writerow(["pad", *start])
            writer.writerow(["landed", *end])
        if abs(end[3] - start[3]) > 0.2:
            raise RuntimeError("Not on runway")
        return end[1] - start[1], end[2] - start[2]


def classify(enabled, events, dx, dy):
    flags = [int(event in events) for event in (LOCK, ACCEPT, DROP)]
    error = math.hypot(dx, dy)
    reasons = []
    if not math.isfinite(error):
        raise ValueError("Invalid Gazebo displacement")
    if enabled:
        if not flags[0]:
            reasons.append("pad not locked")
        if not flags[1]:
            reasons.append("target not accepted")
        if flags[2]:
            reasons.append("trim disabled")
        if error > 0.15:
            reasons.append("offset > 15 cm")
    elif any(flags):
        reasons.append("unexpected RTK event")
    return ["FAIL" if reasons else "PASS", *flags, dx, dy, error, " / ".join(reasons)]


def trial(folder, gui):
    enabled = folder.name.endswith("rtk")
    with ExitStack() as stack:
        link, params = setup(stack, folder, enabled, gui)
        flight = Flight(link, stack, folder)
        dx, dy = flight.fly(params)
        row = classify(enabled, flight.events, dx, dy)
        with (folder / "result.csv").open("w") as out:
            csv.writer(out).writerow(row)
        print(row, flush=True)


def batch(rounds, gui, output):
    from report import render
    output.mkdir(parents=True, exist_ok=True)
    root = Path(tempfile.mkdtemp(prefix="rtl-", dir=output)).resolve()
    print(root, flush=True)
    success = True
    with (root / "summary.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        for pair in range(1, rounds + 1):
            for group in (["stock", "rtk"] if pair % 2 else ["rtk", "stock"]):
                folder = root / f"{pair}_{group}"
                folder.mkdir()
                print(folder.name, flush=True)
                cmd = [sys.executable, __file__, "--trial", str(folder)]
                if gui:
                    cmd.append("--gui")
                result = subprocess.run(cmd)
                if result.returncode:
                    writer.writerow([pair, group, "ERROR", "", "", "", "", "", "", "simulation aborted"])
                    stream.flush()
                    return False
                with (folder / "result.csv").open() as file:
                    row = next(csv.reader(file))
                writer.writerow([pair, group, *row])
                stream.flush()
                success &= row[0] == "PASS"
                render(root)
    return success


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--rounds", type=int, default=1, help="number of stock/RTK pairs")
    parser.add_argument("--output", type=Path, default=Path.home() / "gazebo-rtl-results")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--report", type=Path, help="replot an existing results folder without flying")
    args = parser.parse_args()
    if args.trial:
        trial(args.trial.resolve(), args.gui)
    elif args.report:
        from report import render
        render(args.report)
    elif args.rounds < 1:
        parser.error("rounds must be positive")
    else:
        sys.exit(0 if batch(args.rounds, args.gui, args.output) else 1)
