//! guidance contract example (standalone Rust, std-only NDJSON loop).
//! Build with ./guidance_rs.build (implicit <path>.build hook) or:
//!   rustc -O -o guidance_rs guidance.rs
use std::io::{self, BufRead, Write};

const DT: f64 = 0.01;
const G0: f64 = 9.80665;

fn wrap_angle(mut a: f64) -> f64 {
    while a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    while a < -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

fn norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn isa_density(altitude_m: f64) -> f64 {
    let h = altitude_m.clamp(0.0, 25_000.0);
    let (t, p) = if h <= 11_000.0 {
        let t = 288.15 - 0.0065 * h;
        (t, 101_325.0 * (t / 288.15).powf(5.25588))
    } else {
        let t = 216.65;
        (t, 22_632.1 * (-G0 * (h - 11_000.0) / (287.05287 * t)).exp())
    };
    p / (287.05287 * t)
}

fn read_vec3(line: &str, key: &str) -> Option<[f64; 3]> {
    let needle = format!("\"{key}\"");
    let start = line.find(&needle)?;
    let lb = line[start..].find('[')? + start;
    let body = &line[lb + 1..];
    let mut out = [0.0; 3];
    let mut rest = body;
    for slot in &mut out {
        let end = rest.find(|c: char| c == ',' || c == ']')?;
        *slot = rest[..end].trim().parse::<f64>().ok()?;
        rest = rest[end + 1..].trim_start();
    }
    Some(out)
}

fn main() {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = io::BufWriter::new(stdout.lock());
    let mut ticks: u64 = 0;
    for line in stdin.lock().lines() {
        let line = match line {
            Ok(l) if !l.trim().is_empty() => l,
            Ok(_) => continue,
            Err(_) => break,
        };
        let (Some(pos), Some(vel), Some(target_pos), Some(target_vel)) = (
            read_vec3(&line, "pos"),
            read_vec3(&line, "vel"),
            read_vec3(&line, "target_pos"),
            read_vec3(&line, "target_vel"),
        ) else {
            eprintln!("guidance_rs: malformed input line");
            std::process::exit(2);
        };

        let to_target = [
            target_pos[0] - pos[0],
            target_pos[1] - pos[1],
            target_pos[2] - pos[2],
        ];
        let distance = norm(to_target).max(1.0);
        let speed_raw = norm(vel);
        let speed = speed_raw.max(200.0);
        let mut t_go = (distance / speed).clamp(0.0, 40.0);
        for _ in 0..3 {
            let predicted = [
                target_pos[0] + target_vel[0] * t_go,
                target_pos[1] + target_vel[1] * t_go,
                target_pos[2] + target_vel[2] * t_go,
            ];
            let step_aim = [
                predicted[0] - pos[0],
                predicted[1] - pos[1],
                predicted[2] - pos[2],
            ];
            t_go = (norm(step_aim).max(1.0) / speed).clamp(0.0, 40.0);
        }
        let aim = [
            target_pos[0] + target_vel[0] * t_go - pos[0],
            target_pos[1] + target_vel[1] * t_go - pos[1],
            target_pos[2] + target_vel[2] * t_go - pos[2],
        ];
        let d = norm(aim).max(1e-9);
        let u = [aim[0] / d, aim[1] / d, aim[2] / d];
        let u_pitch = u[2].clamp(-1.0, 1.0).asin();
        let u_yaw = u[1].atan2(u[0]);

        let (v_pitch, v_yaw) = if speed_raw > 5.0 {
            (
                (vel[2] / speed_raw).clamp(-1.0, 1.0).asin().clamp(-1.2, 1.2),
                vel[1].atan2(vel[0]),
            )
        } else {
            (u_pitch, u_yaw)
        };

        let time_s = ticks as f64 * DT;
        let mass_est = if time_s < 4.4 {
            185.0 - 3.8 * time_s
        } else {
            48.0
        };
        let rho = isa_density(pos[2]);
        let q = 0.5 * rho * speed_raw * speed_raw;
        let alpha_g = if q > 1000.0 {
            (G0 * mass_est / (q * 0.05 * 2.0)).clamp(-0.2, 0.2)
        } else {
            0.0
        };

        let pitch_err = wrap_angle(u_pitch - v_pitch);
        let yaw_err = wrap_angle(u_yaw - v_yaw);
        let desired_pitch = (u_pitch + 8.0 * pitch_err + alpha_g).clamp(-1.2, 1.2);
        let desired_yaw = (u_yaw + 8.0 * yaw_err).clamp(-1.5, 1.5);

        let _ = writeln!(
            out,
            "{{\"desired_pitch\":{:.9},\"desired_yaw\":{:.9},\"debug\":{{\"tgo\":{:.3}}}}}",
            desired_pitch, desired_yaw, t_go
        );
        let _ = out.flush();
        ticks += 1;
    }
}
