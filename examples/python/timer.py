#!/usr/bin/env python3
"""clock contract example: emits one tick per bare-newline trigger."""
import json
import sys

DT = 0.01
tick = 0

for line in sys.stdin:
    out = {"tick": tick, "sim_time_s": tick * DT, "debug": {"clock": "sync"}}
    sys.stdout.write(json.dumps(out, separators=(",", ":")) + "\n")
    sys.stdout.flush()
    tick += 1
