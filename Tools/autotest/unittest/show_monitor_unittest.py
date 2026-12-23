#!/usr/bin/env python3
"""AP_FLAKE8_CLEAN"""

import unittest

from Tools.scripts.show_monitor import Monitor


def plan(key="A", offset=0):
    return dict(id=key, launch_by=offset + 2, perform_by=offset + 6, end=offset + 20)


def status(stage, warning=False):
    return bytes(7) + bytes([stage, 0, 128 if warning else 0]) + bytes(4)


class ShowMonitorTest(unittest.TestCase):
    def setUp(self):
        self.monitor = Monitor([plan()], 3)

    def send(self, t, stage):
        return self.monitor.packet(t, "A", "DATA16", 0x5b, status(stage))

    def test_delayed_launch(self):
        self.assertEqual(self.send(1, 2), [])
        self.assertEqual(self.monitor.tick(2)[0]["alert"], "LAUNCH_UNCONFIRMED")
        self.assertEqual(self.send(3, 0xf2)[0]["alert"], "STILL_WAITING")
        self.assertEqual(self.send(4, 3)[0]["alert"], "LATE_TAKEOFF")
        self.assertEqual(self.monitor.tick(6)[0]["alert"], "STILL_TAKING_OFF")
        self.assertEqual(self.send(7, 4)[0]["alert"], "CLEARED")

    def test_loiter(self):
        self.assertEqual(self.send(6, 4), [])
        self.assertEqual(self.send(7, 6)[0]["alert"], "LOITER")
        self.assertEqual(self.send(8, 6), [])
        self.assertEqual(self.send(9, 9)[0]["alert"], "ERROR")

    def test_extended(self):
        events = self.monitor.packet(7, "A", "DATA96", 0x5b, status(4, True) + bytes(50))
        self.assertEqual(events[0]["alert"], "POSITION_WARNING")

    def test_silence_and_end(self):
        self.assertEqual(self.monitor.tick(0)[0]["alert"], "NO_STATUS")
        self.assertEqual(self.send(1, 2)[0]["alert"], "CLEARED")
        self.assertEqual(self.monitor.packet(3, "A", "DATA16", 0x5c, status(2)), [])
        self.assertEqual(self.monitor.tick(4)[0]["alert"], "STALE")
        self.assertEqual(self.send(20, 6), [])

    def test_staggered_launch(self):
        monitor = Monitor([plan(), plan("B", 5)], 3)
        self.assertEqual(monitor.packet(3, "B", "DATA16", 0x5b, status(2)), [])
        self.assertEqual(monitor.packet(3, "A", "DATA16", 0x5b, status(2))[0]["alert"], "STILL_WAITING")

    def test_invalid(self):
        with self.assertRaises(ValueError):
            Monitor([plan(), plan()], 1)
        with self.assertRaises(ValueError):
            self.monitor.packet(2, "A", "DATA16", 0x5b, bytes(8))
        with self.assertRaises(ValueError):
            self.monitor.tick(1)

    def test_missing_one(self):
        monitor = Monitor([plan(str(i)) for i in range(5000)], 3)
        for i in range(5000):
            if i != 987:
                self.assertEqual(monitor.packet(7, str(i), "DATA16", 0x5b, status(4)), [])
        self.assertEqual(monitor.tick(7), [dict(id="987", t=7, alert="NO_STATUS", previous="")])


if __name__ == "__main__":
    unittest.main()
