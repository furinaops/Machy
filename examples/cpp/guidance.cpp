// guidance contract example (C++17, zero third-party dependencies).
// Build with ./guidance_cpp.build (configured as an implicit <path>.build hook)
// or compile g++ -O2 -std=c++17 -o guidance_cpp guidance.cpp.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {
constexpr double kDt = 0.01;
constexpr double kG0 = 9.80665;
constexpr double kPi = 3.14159265358979323846;

double wrap_angle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

double norm3(const double v[3]) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

double isa_density(double altitude_m) {
    double h = std::clamp(altitude_m, 0.0, 25000.0);
    double t, p;
    if (h <= 11000.0) {
        t = 288.15 - 0.0065 * h;
        p = 101325.0 * std::pow(t / 288.15, 5.25588);
    } else {
        t = 216.65;
        p = 22632.1 * std::exp(-kG0 * (h - 11000.0) / (287.05287 * t));
    }
    return p / (287.05287 * t);
}

bool read_vec3(const std::string& line, const std::string& key, double out[3]) {
    auto k = line.find("\"" + key + "\"");
    if (k == std::string::npos) return false;
    auto lb = line.find('[', k);
    if (lb == std::string::npos) return false;
    const char* p = line.c_str() + lb + 1;
    for (int i = 0; i < 3; ++i) {
        char* end = nullptr;
        double value = std::strtod(p, &end);
        if (end == p || !std::isfinite(value)) return false;
        out[i] = value;
        p = end;
        while (*p == ' ') ++p;
        if (i < 2) {
            if (*p != ',') return false;
            ++p;
        }
    }
    return true;
}
}  // namespace

int main() {
    std::ios::sync_with_stdio(false);
    std::string line;
    long long ticks = 0;
    while (std::getline(std::cin, line)) {
        if (line.empty()) continue;
        double pos[3], vel[3], target_pos[3], target_vel[3];
        if (!read_vec3(line, "pos", pos) || !read_vec3(line, "vel", vel) ||
            !read_vec3(line, "target_pos", target_pos) ||
            !read_vec3(line, "target_vel", target_vel)) {
            return 2;
        }

        double to_target[3] = {target_pos[0] - pos[0], target_pos[1] - pos[1],
                               target_pos[2] - pos[2]};
        double distance = std::max(norm3(to_target), 1.0);
        double speed_raw = norm3(vel);
        double speed = std::max(speed_raw, 200.0);
        double t_go = std::clamp(distance / speed, 0.0, 40.0);
        double aim[3];
        for (int iter = 0; iter < 3; ++iter) {
            double predicted[3];
            for (int i = 0; i < 3; ++i)
                predicted[i] = target_pos[i] + target_vel[i] * t_go;
            for (int i = 0; i < 3; ++i) aim[i] = predicted[i] - pos[i];
            t_go = std::clamp(std::max(norm3(aim), 1.0) / speed, 0.0, 40.0);
        }
        for (int i = 0; i < 3; ++i)
            aim[i] = target_pos[i] + target_vel[i] * t_go - pos[i];
        double d = std::max(norm3(aim), 1e-9);
        double u[3] = {aim[0] / d, aim[1] / d, aim[2] / d};
        double u_pitch = std::asin(std::clamp(u[2], -1.0, 1.0));
        double u_yaw = std::atan2(u[1], u[0]);

        double v_pitch = u_pitch;
        double v_yaw = u_yaw;
        if (speed_raw > 5.0) {
            v_pitch = std::clamp(
                std::asin(std::clamp(vel[2] / speed_raw, -1.0, 1.0)), -1.2, 1.2);
            v_yaw = std::atan2(vel[1], vel[0]);
        }

        double time_s = static_cast<double>(ticks) * kDt;
        double mass_est = time_s < 4.4 ? 185.0 - 3.8 * time_s : 48.0;
        double rho = isa_density(pos[2]);
        double q = 0.5 * rho * speed_raw * speed_raw;
        double alpha_g =
            q > 1000.0
                ? std::clamp(kG0 * mass_est / (q * 0.05 * 2.0), -0.2, 0.2)
                : 0.0;

        double pitch_err = wrap_angle(u_pitch - v_pitch);
        double yaw_err = wrap_angle(u_yaw - v_yaw);
        double desired_pitch =
            std::clamp(u_pitch + 8.0 * pitch_err + alpha_g, -1.2, 1.2);
        double desired_yaw = std::clamp(u_yaw + 8.0 * yaw_err, -1.5, 1.5);

        std::cout << "{\"desired_pitch\":" << desired_pitch
                  << ",\"desired_yaw\":" << desired_yaw
                  << ",\"debug\":{\"tgo\":" << t_go << "}}\n"
                  << std::flush;
        ++ticks;
    }
    return 0;
}
