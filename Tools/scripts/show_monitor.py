#!/usr/bin/env python3
"""Read-only SHOW stage monitor. See show_monitor.md for input and limitations.

AP_FLAKE8_CLEAN
"""

import argparse
import json
import math
import sys
from dataclasses import dataclass
from enum import IntEnum


class Stage(IntEnum):
    # libraries/AC_DroneShowManager/DroneShow_Enums.h
    OFF = 0
    INIT = 1
    WAIT = 2
    TAKEOFF = 3
    PERFORMING = 4
    RTL = 5
    LOITER = 6
    LANDING = 7
    LANDED = 8
    ERROR = 9
    LIGHTS = 10


def seconds(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected finite seconds")
    return value


@dataclass
class Flight:
    launch_by: float
    perform_by: float
    end: float
    received: float = -math.inf
    stage: Stage = Stage.OFF
    deviation: bool = False
    overdue_wait: bool = False
    alert: str = ""

    def __post_init__(self):
        if not seconds(self.launch_by) < seconds(self.perform_by) < seconds(self.end):
            raise ValueError("expected launch_by < perform_by < end")

    def problem(self, now, timeout):
        if now - self.received >= timeout:
            return "NO_STATUS" if self.received == -math.inf else "STALE"
        if self.stage in (Stage.ERROR, Stage.LOITER, Stage.RTL, Stage.LANDING, Stage.LANDED):
            return self.stage.name
        if self.stage == Stage.PERFORMING:
            return "POSITION_WARNING" if self.deviation else ""
        if self.stage == Stage.TAKEOFF:
            if now >= self.perform_by:
                return "STILL_TAKING_OFF"
            return "LATE_TAKEOFF" if self.overdue_wait else ""
        if now >= self.launch_by:
            if self.stage == Stage.WAIT:
                return "STILL_WAITING" if self.overdue_wait else "LAUNCH_UNCONFIRMED"
            return "UNEXPECTED_" + self.stage.name
        return ""


class Monitor:
    def __init__(self, flights, timeout):
        self.timeout = seconds(timeout)
        if not flights or timeout <= 0:
            raise ValueError("expected flights and a positive status timeout")
        self.flights = {}
        self.now = -math.inf
        for item in flights:
            key = item["id"]
            if not isinstance(key, str) or not key or key in self.flights:
                raise ValueError("expected a unique nonempty drone id")
            self.flights[key] = Flight(item["launch_by"], item["perform_by"], item["end"])

    def advance(self, now):
        if seconds(now) < self.now:
            raise ValueError("receiver time went backwards")
        self.now = now

    def check(self, key, flight):
        if self.now >= flight.end:
            return []
        problem = flight.problem(self.now, self.timeout)
        if problem == flight.alert:
            return []
        previous = flight.alert
        flight.alert = problem
        return [dict(t=self.now, id=key, alert=problem or "CLEARED", previous=previous)]

    def tick(self, now):
        self.advance(now)
        return [event for key, flight in self.flights.items() for event in self.check(key, flight)]

    def packet(self, now, key, message, packet_type, data):
        """Feed the decoded MAVLink data array sliced to the declared payload length."""
        self.advance(now)
        if message not in ("DATA16", "DATA96") or packet_type != 0x5b:
            return []
        flight = self.flights[key]
        # Both packets start with DRONE_SHOW_STATUS_BASIC_FIELDS.
        if not 14 <= len(data) <= (16 if message == "DATA16" else 96):
            raise ValueError("invalid SHOW status length")
        flight.stage = Stage(data[7] & 0x0f)
        if flight.stage == Stage.WAIT and now >= flight.launch_by:
            flight.overdue_wait = True
        flight.deviation = bool(data[9] & 0x80)
        flight.received = now
        return self.check(key, flight)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", help="JSON flight deadlines")
    args = parser.parse_args()
    with open(args.plan, encoding="utf-8") as stream:
        monitor = Monitor(**json.load(stream))
    for number, line in enumerate(sys.stdin, 1):
        try:
            row = json.loads(line)
            if row.keys() == {"t"}:
                events = monitor.tick(row["t"])
            else:
                events = monitor.packet(row["t"], row["id"], row["message"], row["type"], bytes.fromhex(row["data"]))
            for event in events:
                print(json.dumps(event), flush=True)
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"invalid input on line {number}: {exc}") from exc


if __name__ == "__main__":
    main()
