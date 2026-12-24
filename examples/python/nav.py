#!/usr/bin/env python3
"""nav/ins_filter contract example: GPS/IMU navigation state."""
import json
import math
import sys

DT = 0.01
G0 = 9.80665


def wrap(angle):
    while angle > math.pi:
        angle -= math.tau
    while angle < -math.pi:
        angle += math.tau
    return angle


class Nav:
    def __init__(self):
        self.initialized = False
        self.pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.att = [0.0, 0.0, 0.0]
        self.last_gps = [0.0, 0.0, 0.0]
        self.steps_since_gps = 0

    def handle(self, msg):
        gps = [float(x) for x in msg["gps_pos"]]
        acc = [float(x) for x in msg["imu_accel"]]
        gyro = [float(x) for x in msg["imu_gyro"]]
        valid = bool(msg["gps_valid"])

        if not self.initialized:
            self.initialized = True
            self.pos = gps[:]
            self.vel = [0.0, 0.0, 0.0]
            self.att = [0.0, 0.0, 0.0]
            self.last_gps = gps[:]
            self.steps_since_gps = 0
        elif valid:
            elapsed = max((self.steps_since_gps + 1) * DT, DT)
            self.vel = [(gps[i] - self.last_gps[i]) / elapsed for i in range(3)]
            self.pos = gps[:]
            self.last_gps = gps[:]
            self.steps_since_gps = 0
            self.att[0] = wrap(self.att[0] + gyro[0] * DT)
            self.att[1] = max(-1.35, min(1.35, self.att[1] + gyro[1] * DT))
            self.att[2] = wrap(self.att[2] + gyro[2] * DT)
        else:
            self.steps_since_gps = min(self.steps_since_gps + 1, 2**31 - 1)
            # IMU propagation with a simple alpha-beta GPS correction.
            total = [acc[0], acc[1], acc[2] - G0]
            prev = self.vel[:]
            pred_v = [prev[i] + total[i] * DT for i in range(3)]
            pred_p = [self.pos[i] + (prev[i] + pred_v[i]) * 0.5 * DT for i in range(3)]
            self.pos = pred_p
            self.vel = pred_v
            self.att[0] = wrap(self.att[0] + gyro[0] * DT)
            self.att[1] = max(-1.35, min(1.35, self.att[1] + gyro[1] * DT))
            self.att[2] = wrap(self.att[2] + gyro[2] * DT)

        return {
            "pos": self.pos,
            "vel": self.vel,
            "attitude": self.att,
            "debug": {"gps": "LOCK" if valid else "HOLD", "vx": round(self.vel[0], 1)},
        }


def main():
    nav = Nav()
    for line in sys.stdin:
        if not line.strip():
            continue
        msg = json.loads(line)
        out = nav.handle(msg)
        sys.stdout.write(json.dumps(out, separators=(",", ":")) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
