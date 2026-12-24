#!/usr/bin/env python3
"""autopilot contract example: attitude PD controller mapped to fin commands."""
import json
import math
import sys


def wrap(angle):
    while angle > math.pi:
        angle -= math.tau
    while angle < -math.pi:
        angle += math.tau
    return angle


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def handle(msg):
    desired_pitch = msg["desired_pitch"]
    desired_yaw = msg["desired_yaw"]
    attitude = msg["attitude"]
    rates = msg["angular_vel"]
    mach = msg["mach"]

    e_pitch = wrap(desired_pitch - attitude[1])
    e_yaw = wrap(desired_yaw - attitude[2])
    authority = clamp((mach / 3.0) ** 2 * 2.5, 0.18, 3.0)
    fin_pitch = clamp((20.0 * e_pitch - 5.0 * rates[1]) / authority, -1.0, 1.0)
    fin_yaw = clamp((20.0 * e_yaw - 5.0 * rates[2]) / authority, -1.0, 1.0)
    fin_roll = clamp((2.0 * (0.0 - attitude[0]) - 0.5 * rates[0]) / authority, -1.0, 1.0)
    return {
        "fin_pitch": fin_pitch,
        "fin_yaw": fin_yaw,
        "fin_roll": fin_roll,
        "debug": {"ep": round(e_pitch, 3), "auth": round(authority, 2)},
    }


def main():
    for line in sys.stdin:
        if not line.strip():
            continue
        msg = json.loads(line)
        out = handle(msg)
        sys.stdout.write(json.dumps(out, separators=(",", ":")) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
