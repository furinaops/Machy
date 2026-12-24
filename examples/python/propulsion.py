#!/usr/bin/env python3
"""propulsion contract example: booster staging, ramjet ignition, throttle."""
import json
import sys


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def handle(msg):
    mach = msg["mach"]
    altitude = msg["altitude"]
    booster_fuel = msg["booster_fuel"]
    ramjet_fuel = msg["ramjet_fuel"]

    booster_empty = booster_fuel <= 0.75
    jettison = booster_empty and mach >= 2.70
    ignite = jettison and ramjet_fuel > 0.0
    if booster_empty:
        if mach > 4.0 or altitude > 18_000.0:
            throttle = 0.05
        else:
            throttle = clamp(0.55 + (3.3 - mach) * 0.6, 0.2, 1.0)
    else:
        throttle = 0.0
    return {
        "jettison_booster": jettison,
        "ignite_ramjet": ignite,
        "throttle": throttle,
        "debug": {"stage": "RAMJET" if jettison else "BOOST"},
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
