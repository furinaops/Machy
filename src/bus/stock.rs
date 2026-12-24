//! Built-in stock avionics modules. They implement the same JSON contracts as
//! external modules and go through the same validation path.

use serde_json::{json, Value};

use crate::bus::schemas::*;
use crate::model::{Slot, Vec3};
use crate::physics::wrap_angle;

const TICK_DT: f64 = 0.01;

pub enum StockModule {
    Clock { next_tick: u64 },
    Nav(NavFilter),
    InsFilter(NavFilter),
    Guidance(GuidanceState),
    Autopilot,
    Propulsion,
    Seeker { lock: Option<(Vec3, Vec3)> },
    Altimeter,
    AirData,
}

impl StockModule {
    pub fn for_slot(slot: Slot) -> Self {
        match slot {
            Slot::Clock => StockModule::Clock { next_tick: 0 },
            Slot::Nav => StockModule::Nav(NavFilter::new(false)),
            Slot::InsFilter => StockModule::InsFilter(NavFilter::new(true)),
            Slot::Guidance => StockModule::Guidance(GuidanceState::default()),
            Slot::Autopilot => StockModule::Autopilot,
            Slot::Propulsion => StockModule::Propulsion,
            Slot::Seeker => StockModule::Seeker { lock: None },
            Slot::Altimeter => StockModule::Altimeter,
            Slot::AirData => StockModule::AirData,
        }
    }

    pub fn respond(&mut self, input: Option<&Value>) -> Result<Value, String> {
        match self {
            StockModule::Clock { next_tick } => {
                let tick = *next_tick;
                *next_tick += 1;
                Ok(json!({
                    "tick": tick,
                    "sim_time_s": tick as f64 * TICK_DT,
                }))
            }
            StockModule::Nav(f) | StockModule::InsFilter(f) => {
                let input: NavInput = parse_input(input)?;
                let output = f.handle(&input);
                Ok(serde_json::to_value(output).map_err(|e| e.to_string())?)
            }
            StockModule::Guidance(state) => {
                let input: GuidanceInput = parse_input(input)?;
                let out = stock_guidance(state, &input);
                state.ticks += 1;
                Ok(serde_json::to_value(out).map_err(|e| e.to_string())?)
            }
            StockModule::Autopilot => {
                let input: AutopilotInput = parse_input(input)?;
                Ok(serde_json::to_value(stock_autopilot(&input)).map_err(|e| e.to_string())?)
            }
            StockModule::Propulsion => {
                let input: PropulsionInput = parse_input(input)?;
                Ok(serde_json::to_value(stock_propulsion(&input)).map_err(|e| e.to_string())?)
            }
            StockModule::Seeker { lock } => {
                let input: SeekerInput = parse_input(input)?;
                Ok(serde_json::to_value(stock_seeker(lock, &input)?).map_err(|e| e.to_string())?)
            }
            StockModule::Altimeter => {
                let input: AltimeterInput = parse_input(input)?;
                Ok(serde_json::to_value(stock_altimeter(&input)).map_err(|e| e.to_string())?)
            }
            StockModule::AirData => {
                let input: AirDataInput = parse_input(input)?;
                Ok(serde_json::to_value(stock_air_data(&input)).map_err(|e| e.to_string())?)
            }
        }
    }
}

fn parse_input<T: serde::de::DeserializeOwned>(input: Option<&Value>) -> Result<T, String> {
    let value = input.ok_or_else(|| "missing module input".to_string())?;
    serde_json::from_value(value.clone()).map_err(|e| format!("stock input error: {e}"))
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn norm(a: Vec3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

// ---------------------------------------------------------------------------
// Navigation / INS
// ---------------------------------------------------------------------------

pub struct NavFilter {
    smooth: bool,
    alpha: f64,
    beta: f64,
    initialized: bool,
    last_gps: Option<Vec3>,
    steps_since_gps: u32,
    pos: Vec3,
    vel: Vec3,
    attitude: Vec3,
}

impl NavFilter {
    pub fn new(smooth: bool) -> Self {
        // Tuned alpha-beta GPS observer: alpha corrects position, beta
        // corrects velocity drift accumulated during GPS blackout.
        Self {
            smooth,
            alpha: 0.005,
            beta: 0.00001,
            initialized: false,
            last_gps: None,
            steps_since_gps: 0,
            pos: [0.0; 3],
            vel: [0.0; 3],
            attitude: [0.0; 3],
        }
    }

    fn handle(&mut self, input: &NavInput) -> NavOutput {
        if !self.initialized {
            self.initialized = true;
            self.pos = input.gps_pos;
            self.vel = [0.0; 3];
            self.attitude = [0.0; 3];
            self.last_gps = Some(input.gps_pos);
            self.steps_since_gps = 0;
        } else if !self.smooth {
            // Clean navigation: GPS is exact, so just differentiate it for
            // velocity and integrate the gyros for attitude.
            let elapsed = (self.steps_since_gps as f64 + 1.0) * TICK_DT;
            let gps_vel = self
                .last_gps
                .map(|last| scale(sub(input.gps_pos, last), 1.0 / elapsed.max(TICK_DT)));
            if input.gps_valid {
                self.pos = input.gps_pos;
                self.vel = gps_vel.unwrap_or(self.vel);
                self.last_gps = Some(input.gps_pos);
                self.steps_since_gps = 0;
            } else {
                self.steps_since_gps = self.steps_since_gps.saturating_add(1);
                let accel = [0.0, 0.0, -crate::model::G0];
                let acc_total = add(input.imu_accel, accel);
                let prev_vel = self.vel;
                self.vel = add(self.vel, scale(acc_total, TICK_DT));
                self.pos = add(self.pos, scale(add(prev_vel, self.vel), 0.5 * TICK_DT));
            }
            self.attitude[0] = wrap_angle(self.attitude[0] + input.imu_gyro[0] * TICK_DT);
            self.attitude[1] = (self.attitude[1] + input.imu_gyro[1] * TICK_DT).clamp(-1.35, 1.35);
            self.attitude[2] = wrap_angle(self.attitude[2] + input.imu_gyro[2] * TICK_DT);
        } else {
            // Noisy INS: propagate with IMU, correct with an alpha-beta GPS
            // filter. GPS velocity is never differentiated directly because
            // 1.5 m position noise at 100 Hz would become 150 m/s of noise.
            self.steps_since_gps = self.steps_since_gps.saturating_add(1);
            let total_accel = add(input.imu_accel, [0.0, 0.0, -crate::model::G0]);
            let prev_vel = self.vel;
            let predicted_vel = add(self.vel, scale(total_accel, TICK_DT));
            let predicted_pos = add(self.pos, scale(add(prev_vel, predicted_vel), 0.5 * TICK_DT));
            // Alpha-beta GPS observer with IMU acceleration feed-forward.
            // The IMU gives accurate short-term velocity but its white
            // accelerometer noise random-walks; low-rate GPS position
            // corrections through `beta` keep that drift bounded without
            // differentiating the noisy GPS position.
            let mut vel = predicted_vel;
            if input.gps_valid {
                let residual = sub(input.gps_pos, predicted_pos);
                self.pos = add(predicted_pos, scale(residual, self.alpha));
                vel = add(vel, scale(residual, self.beta / TICK_DT));
                self.last_gps = Some(input.gps_pos);
                self.steps_since_gps = 0;
            } else {
                self.pos = predicted_pos;
            }
            self.vel = vel;

            // Gyro integration alone is accurate at these noise levels; a
            // velocity-vector correction would inject thrust/drag transients
            // into the attitude estimate.
            self.attitude[0] = wrap_angle(self.attitude[0] + input.imu_gyro[0] * TICK_DT);
            self.attitude[1] = (self.attitude[1] + input.imu_gyro[1] * TICK_DT).clamp(-1.35, 1.35);
            self.attitude[2] = wrap_angle(self.attitude[2] + input.imu_gyro[2] * TICK_DT);
        }

        NavOutput {
            pos: self.pos,
            vel: self.vel,
            attitude: self.attitude,
        }
    }
}

// ---------------------------------------------------------------------------
// Guidance: iterative lead-pursuit intercept
// ---------------------------------------------------------------------------

#[derive(Default)]
pub struct GuidanceState {
    ticks: u64,
}

fn stock_guidance(state: &GuidanceState, input: &GuidanceInput) -> GuidanceOutput {
    let to_target = sub(input.target_pos, input.pos);
    let distance = norm(to_target).max(1.0);
    let speed_raw = norm(input.vel);
    let speed = speed_raw.max(200.0);
    let mut t_go = (distance / speed).clamp(0.0, 40.0);
    let mut aim_offset = to_target;
    for _ in 0..3 {
        let predicted = add(input.target_pos, scale(input.target_vel, t_go));
        aim_offset = sub(predicted, input.pos);
        let d = norm(aim_offset).max(1.0);
        t_go = (d / speed).clamp(0.0, 40.0);
    }
    let d = norm(aim_offset).max(1e-9);
    let dir = scale(aim_offset, 1.0 / d);
    let u_pitch = dir[2].asin();
    let u_yaw = dir[1].atan2(dir[0]);

    let (v_pitch, v_yaw) = if speed_raw > 5.0 {
        let v_hat = scale(input.vel, 1.0 / speed_raw);
        (v_hat[2].asin().clamp(-1.2, 1.2), v_hat[1].atan2(v_hat[0]))
    } else {
        (u_pitch, u_yaw)
    };

    // Feed-forward the angle of attack needed to cancel gravity with
    // aerodynamic lift at the current dynamic pressure. The mass schedule
    // mirrors the stock booster burn and jettison.
    let time_s = state.ticks as f64 * TICK_DT;
    let mass_est = if time_s < 4.4 {
        185.0 - 3.8 * time_s
    } else {
        48.0
    };
    let rho = crate::physics::atmosphere::atmosphere(input.pos[2].max(0.0)).density_kg_m3;
    let q = 0.5 * rho * speed_raw * speed_raw;
    let alpha_g = if q > 1000.0 {
        (crate::model::G0 * mass_est / (q * 0.05 * 2.0)).clamp(-0.2, 0.2)
    } else {
        0.0
    };

    // Velocity-vector tracking: steering the body slightly past the line of
    // sight rotates the velocity vector onto it, and the error term damps
    // any residual sag or overshoot.
    let pitch_err = wrap_angle(u_pitch - v_pitch);
    let yaw_err = wrap_angle(u_yaw - v_yaw);
    GuidanceOutput {
        desired_pitch: (u_pitch + 8.0 * pitch_err + alpha_g).clamp(-1.2, 1.2),
        desired_yaw: (u_yaw + 8.0 * yaw_err).clamp(-1.5, 1.5),
    }
}

// ---------------------------------------------------------------------------
// Autopilot: attitude PD controllers mapped onto fin commands
// ---------------------------------------------------------------------------

fn stock_autopilot(input: &AutopilotInput) -> AutopilotOutput {
    let e_pitch = wrap_angle(input.desired_pitch - input.attitude[1]);
    let e_yaw = wrap_angle(input.desired_yaw - input.attitude[2]);
    // Estimate control authority from Mach number. Physics maps q to angular
    // acceleration, so dividing the PD output by this keeps the loop stable
    // across the boost and cruise regimes.
    let authority = ((input.mach / 3.0).powi(2) * 2.5).clamp(0.18, 3.0);
    let fin_pitch = ((20.0 * e_pitch - 5.0 * input.angular_vel[1]) / authority).clamp(-1.0, 1.0);
    let fin_yaw = ((20.0 * e_yaw - 5.0 * input.angular_vel[2]) / authority).clamp(-1.0, 1.0);
    let fin_roll = ((2.0 * (0.0 - input.attitude[0]) - 0.5 * input.angular_vel[0]) / authority)
        .clamp(-1.0, 1.0);
    AutopilotOutput {
        fin_pitch,
        fin_yaw,
        fin_roll,
    }
}

// ---------------------------------------------------------------------------
// Propulsion: stage booster, ignite ramjet, regulate cruise Mach
// ---------------------------------------------------------------------------

fn stock_propulsion(input: &PropulsionInput) -> PropulsionOutput {
    let booster_empty = input.booster_fuel <= 0.75;
    let jettison_booster = booster_empty && input.mach >= 2.70;
    let ignite_ramjet = jettison_booster && input.ramjet_fuel > 0.0;
    let throttle = if booster_empty {
        if input.mach > 4.0 || input.altitude > 18_000.0 {
            0.05
        } else {
            (0.55 + (3.3 - input.mach) * 0.6).clamp(0.2, 1.0)
        }
    } else {
        0.0
    };
    PropulsionOutput {
        jettison_booster,
        ignite_ramjet,
        throttle,
    }
}

// ---------------------------------------------------------------------------
// Seeker: kinematic gating plus a small RCS preference
// ---------------------------------------------------------------------------

fn stock_seeker(
    lock: &mut Option<(Vec3, Vec3)>,
    input: &SeekerInput,
) -> Result<SeekerOutput, String> {
    if input.returns.is_empty() {
        if let Some((pos, vel)) = lock {
            return Ok(SeekerOutput {
                target_pos: *pos,
                target_vel: *vel,
            });
        }
        return Err("seeker received no radar returns".to_string());
    }
    let predicted = lock.map(|(p, v)| add(p, scale(v, TICK_DT)));
    let mut best_idx = 0usize;
    let mut best_score = f64::INFINITY;
    for (idx, ret) in input.returns.iter().enumerate() {
        let score = match predicted {
            Some(p) => norm(sub(ret.pos, p)) - 18.0 * ret.rcs,
            None => -ret.rcs * 100.0 + ret.id as f64 * 0.001,
        };
        if score < best_score {
            best_score = score;
            best_idx = idx;
        }
    }
    let chosen = &input.returns[best_idx];
    *lock = Some((chosen.pos, chosen.vel));
    Ok(SeekerOutput {
        target_pos: chosen.pos,
        target_vel: chosen.vel,
    })
}

// ---------------------------------------------------------------------------
// Altimeter: sea-skimming clearance hold with terrain-slope feed-forward
// ---------------------------------------------------------------------------

fn stock_altimeter(input: &AltimeterInput) -> AltimeterOutput {
    let popup_range = crate::model::HARD_POPUP_RANGE_M;
    let bias = if input.range_to_target <= popup_range {
        // Pop-up: release the sea-skimming clamp so guidance can dive on the
        // target.
        0.0
    } else {
        let desired_agl = 20.0;
        let error = desired_agl - input.radar_altitude;
        let cmd = 0.006 * error + 0.9 * input.terrain_slope;
        cmd.clamp(-0.25, 0.25)
    };
    AltimeterOutput {
        altitude_bias_cmd: bias,
    }
}

// ---------------------------------------------------------------------------
// Air data / thermal limiter
// ---------------------------------------------------------------------------

fn stock_air_data(input: &AirDataInput) -> AirDataOutput {
    let (max_g_limit, max_throttle_cap) = if input.skin_temp_c > 620.0 {
        (10.0, 0.4)
    } else if input.skin_temp_c > 560.0 || input.dynamic_pressure > 500_000.0 {
        (16.0, 0.7)
    } else {
        (22.0, 1.0)
    };
    AirDataOutput {
        max_g_limit,
        max_throttle_cap,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clock_counts_from_zero() {
        let mut m = StockModule::for_slot(Slot::Clock);
        assert_eq!(
            m.respond(None).unwrap(),
            json!({"tick": 0, "sim_time_s": 0.0})
        );
        assert_eq!(
            m.respond(None).unwrap(),
            json!({"tick": 1, "sim_time_s": 0.01})
        );
    }

    #[test]
    fn nav_output_validates_as_contract() {
        let mut m = StockModule::for_slot(Slot::Nav);
        let input = serde_json::to_value(NavInput {
            gps_pos: [10.0, 20.0, 500.0],
            imu_accel: [0.0, 0.0, 0.0],
            imu_gyro: [0.0, 0.0, 0.0],
            gps_valid: true,
        })
        .unwrap();
        let out = m.respond(Some(&input)).unwrap();
        let text = serde_json::to_string(&out).unwrap();
        let (parsed, _) = parse_output::<NavOutput>(&text).unwrap();
        assert_eq!(parsed.pos, [10.0, 20.0, 500.0]);
    }

    #[test]
    fn propulsion_stages_and_ignites() {
        let mut m = StockModule::for_slot(Slot::Propulsion);
        let input = serde_json::to_value(PropulsionInput {
            mach: 2.8,
            altitude: 1_500.0,
            booster_fuel: 0.0,
            ramjet_fuel: 19.5,
            air_density: 1.0,
        })
        .unwrap();
        let value = m.respond(Some(&input)).unwrap();
        let out = parse_output::<PropulsionOutput>(&serde_json::to_string(&value).unwrap())
            .unwrap()
            .0;
        assert!(out.jettison_booster);
        assert!(out.ignite_ramjet);
        assert!((0.0..=1.0).contains(&out.throttle));
    }

    #[test]
    fn guidance_points_toward_stationary_target() {
        let out = stock_guidance(
            &GuidanceState::default(),
            &GuidanceInput {
                pos: [0.0, 0.0, 500.0],
                vel: [500.0, 0.0, 0.0],
                target_pos: [40_000.0, 0.0, 5_000.0],
                target_vel: [0.0; 3],
            },
        );
        assert!(out.desired_pitch > 0.0);
        assert!(out.desired_pitch <= 1.2);
        assert!(out.desired_yaw.abs() < 1e-6);
    }

    #[test]
    fn guidance_leads_a_moving_target() {
        let out = stock_guidance(
            &GuidanceState::default(),
            &GuidanceInput {
                pos: [0.0, 0.0, 500.0],
                vel: [900.0, 0.0, 0.0],
                target_pos: [40_000.0, 0.0, 0.0],
                target_vel: [0.0, 25.0, 0.0],
            },
        );
        assert!(out.desired_yaw > 0.0);
    }

    #[test]
    fn seeker_rejects_chaff_near_target() {
        let mut lock = None;
        let first = SeekerInput {
            returns: vec![
                RadarReturn {
                    id: 0,
                    pos: [10_000.0, 0.0, 500.0],
                    vel: [0.0, 20.0, 0.0],
                    rcs: 2.5,
                },
                RadarReturn {
                    id: 1,
                    pos: [10_100.0, 100.0, 520.0],
                    vel: [0.0, 0.0, 0.0],
                    rcs: 0.5,
                },
            ],
        };
        let out = stock_seeker(&mut lock, &first).unwrap();
        assert_eq!(out.target_pos, [10_000.0, 0.0, 500.0]);
        let second = SeekerInput {
            returns: vec![
                RadarReturn {
                    id: 1,
                    pos: [10_100.0, 100.0, 520.0],
                    vel: [0.0, 0.0, 0.0],
                    rcs: 0.5,
                },
                RadarReturn {
                    id: 0,
                    pos: [10_000.0, 0.2, 500.0],
                    vel: [0.0, 20.0, 0.0],
                    rcs: 2.5,
                },
            ],
        };
        let out = stock_seeker(&mut lock, &second).unwrap();
        assert_eq!(out.target_pos, [10_000.0, 0.2, 500.0]);
    }

    #[test]
    fn altimeter_tracks_clearance_then_releases_for_popup() {
        let cruise = stock_altimeter(&AltimeterInput {
            radar_altitude: 200.0,
            terrain_slope: 0.0,
            range_to_target: 20_000.0,
        });
        assert!(cruise.altitude_bias_cmd < 0.0);
        let popup = stock_altimeter(&AltimeterInput {
            radar_altitude: 25.0,
            terrain_slope: 0.0,
            range_to_target: 1_000.0,
        });
        assert_eq!(popup.altitude_bias_cmd, 0.0);
    }

    #[test]
    fn air_data_derates_when_hot() {
        let hot = stock_air_data(&AirDataInput {
            dynamic_pressure: 600_000.0,
            skin_temp_c: 630.0,
        });
        assert!(hot.max_g_limit < 22.0);
        assert!(hot.max_throttle_cap < 1.0);
    }
}
