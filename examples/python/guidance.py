#!/usr/bin/env python3
"""guidance contract example: iterative lead pursuit + gravity feed-forward."""
import json
import math
import sys

DT = 0.01
G0 = 9.80665
Q = 0.0


def wrap(angle):
    while angle > math.pi:
        angle -= math.tau
    while angle < -math.pi:
        angle += math.tau
    return angle


def isa_density(altitude_m):
    h = max(0.0, min(25_000.0, altitude_m))
    if h <= 11_000.0:
        t = 288.15 - 0.0065 * h
        p = 101_325.0 * (t / 288.15) ** 5.25588
    else:
        t = 216.65
        p = 22_632.1 * math.exp(-9.80665 * (h - 11_000.0) / (287.05287 * t))
    return p / (287.05287 * t)


def norm(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


class Guidance:
    def __init__(self):
        self.ticks = 0

    def handle(self, msg):
        pos = msg["pos"]
        vel = msg["vel"]
        target_pos = msg["target_pos"]
        target_vel = msg["target_vel"]

        to_target = [target_pos[i] - pos[i] for i in range(3)]
        distance = max(norm(to_target), 1.0)
        speed_raw = norm(vel)
        speed = max(speed_raw, 200.0)
        t_go = max(0.0, min(40.0, distance / speed))
        for _ in range(3):
            predicted = [target_pos[i] + target_vel[i] * t_go for i in range(3)]
            aim = [predicted[i] - pos[i] for i in range(3)]
            t_go = max(0.0, min(40.0, max(norm(aim), 1.0) / speed))
        aim = [
            target_pos[i] + target_vel[i] * t_go - pos[i] for i in range(3)
        ]
        d = max(norm(aim), 1e-9)
        u = [aim[i] / d for i in range(3)]
        u_pitch = math.asin(max(-1.0, min(1.0, u[2])))
        u_yaw = math.atan2(u[1], u[0])

        if speed_raw > 5.0:
            vhat = [vel[i] / speed_raw for i in range(3)]
            v_pitch = max(-1.2, min(1.2, math.asin(max(-1.0, min(1.0, vhat[2])))))
            v_yaw = math.atan2(vhat[1], vhat[0])
        else:
            v_pitch, v_yaw = u_pitch, u_yaw

        time_s = self.ticks * DT
        mass_est = 185.0 - 3.8 * time_s if time_s < 4.4 else 48.0
        rho = isa_density(pos[2])
        q = 0.5 * rho * speed_raw * speed_raw
        if q > 1000.0:
            alpha_g = max(-0.2, min(0.2, G0 * mass_est / (q * 0.05 * 2.0)))
        else:
            alpha_g = 0.0

        pitch_err = wrap(u_pitch - v_pitch)
        yaw_err = wrap(u_yaw - v_yaw)
        out = {
            "desired_pitch": max(-1.2, min(1.2, u_pitch + 8.0 * pitch_err + alpha_g)),
            "desired_yaw": max(-1.5, min(1.5, u_yaw + 8.0 * yaw_err)),
            "debug": {"tgo": round(t_go, 2), "ag": round(alpha_g, 3)},
        }
        self.ticks += 1
        return out


def main():
    guidance = Guidance()
    for line in sys.stdin:
        if not line.strip():
            continue
        msg = json.loads(line)
        out = guidance.handle(msg)
        sys.stdout.write(json.dumps(out, separators=(",", ":")) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
