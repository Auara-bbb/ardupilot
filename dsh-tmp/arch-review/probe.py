# AP_FLAKE8_CLEAN
# AI-assisted, SITL only. Run from the repository root in a separate autotest invocation.
import pathlib
import runpy
import struct
import sys

sys.path.insert(0, str(pathlib.Path("Tools/autotest").resolve()))
import arducopter  # noqa: E402


def SkybrushShow(self):
    """Observe countdown and lights-only stage. No flight authorization."""
    show = pathlib.Path("collmot/show.skyb")
    show.parent.mkdir(exist_ok=True)
    fixture = pathlib.Path(self.rootdir()) / "modules/libskybrush/test/fixtures/hover_3m.skyb"
    with show.open("xb") as out:
        out.write(fixture.read_bytes())
    try:
        self.change_mode("STABILIZE")
        self.zero_throttle()
        self.set_parameters({"SHOW_SYNC_MODE": 0, "SHOW_START_AUTH": 0, "SHOW_START_TIME": -1})
        self.reboot_sitl()
        self.wait_ready_to_arm()
        pos = self.assert_receive_message("GLOBAL_POSITION_INT")
        self.set_parameters({"SHOW_ORIGIN_LAT": pos.lat, "SHOW_ORIGIN_LNG": pos.lon, "SHOW_ORIENTATION": 0})
        self.run_cmd_int(arducopter.mavutil.mavlink.MAV_CMD_USER_1)
        self.run_cmd_do_set_mode(127)
        self.delay_sim_time(3)

        def sample(label):
            msg = self.assert_receive_message("DATA16", timeout=5)
            assert msg.type == 0x5b and msg.len == 14 and not self.armed()
            stage = msg.data[7] & 15
            auth = (msg.data[9] >> 2) & 3
            elapsed = struct.unpack_from("<h", bytes(msg.data), 10)[0]
            self.progress(f"PROBE {label} stage={stage} auth={auth} elapsed={elapsed} armed=0")
            return stage

        assert sample("initial") == 2
        for ms, scope in [(60000, 0), (4294967, 0), (4320000, 0), (5000, 3)]:
            payload = struct.pack("<BiBi", 1, 604800, scope, ms)
            self.mav.mav.data16_send(0x5c, len(payload), payload.ljust(16, bytes(1)))
            self.delay_sim_time(1)
            sample(str(ms))
        for i in range(7):
            self.delay_sim_time(10)
            sample(f"hold-{i+1}")
        self.set_parameter("SHOW_START_AUTH", 0)
        self.delay_sim_time(2)
        sample("revoked")
        self.change_mode("STABILIZE")
    finally:
        show.unlink()


arducopter.AutoTestCopter.SkybrushShow = SkybrushShow
sys.argv = ["Tools/autotest/autotest.py", "--speedup=5", "test.Copter.SkybrushShow"]
runpy.run_path(sys.argv[0], run_name="__main__")

