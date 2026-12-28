#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Offline checks. Run with python Tools/gazebo_rtk_test/test_rtl.py."""
import unittest

from run import ACCEPT, DROP, LOCK, classify


class TestLanding(unittest.TestCase):
    def test_lock_only(self):
        self.assertEqual(classify(True, {LOCK}, 0, 0)[:4], ["FAIL", 1, 0, 0])

    def test_degraded(self):
        self.assertEqual(classify(True, {LOCK, ACCEPT, DROP}, 0, 0)[:4], ["FAIL", 1, 1, 1])

    def test_distance(self):
        row = classify(True, {LOCK, ACCEPT}, -0.09, 0.12)
        self.assertEqual(row[:4], ["PASS", 1, 1, 0])
        self.assertAlmostEqual(row[6], 0.15)
        self.assertEqual(classify(True, {LOCK, ACCEPT}, 0, 0.151)[0], "FAIL")

    def test_baseline(self):
        self.assertEqual(classify(False, set(), 0.2, 0)[0], "PASS")
        self.assertEqual(classify(False, {ACCEPT}, 0, 0)[0], "FAIL")

    def test_bad_pose(self):
        with self.assertRaises(ValueError):
            classify(True, {LOCK, ACCEPT}, float("nan"), 0)


if __name__ == "__main__":
    unittest.main()
