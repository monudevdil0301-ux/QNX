#!/usr/bin/env python3
"""
NeuroSurg-RT Managed CPU Stress Worker Process
Runs in a separate OS process for configurable duration to measure real-time
controller timing and jitter under CPU contention without claims of QNX APS.
"""

import sys
import time


def main():
    duration = 3.0
    if len(sys.argv) > 1:
        try:
            duration = max(0.5, min(30.0, float(sys.argv[1])))
        except ValueError:
            duration = 3.0

    deadline = time.monotonic() + duration
    acc = 0
    while time.monotonic() < deadline:
        # Tight arithmetic loop
        for i in range(10000):
            acc = (acc + i * 3) & 0xFFFFFFFF


if __name__ == "__main__":
    main()
