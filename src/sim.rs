//! High-level flight simulation: mission, physics, bus, history, and scoring.

use std::collections::VecDeque;

use crate::bus::{resolve_bus_config, AvionicsBus, BusFault, BusOutputs};
use crate::config::Config;
use crate::mission::scoring::{evaluate, Scorecard};
use crate::mission::Mission;
use crate::model::{HistoryFrame, Phase, PhysicsState, Tier, DT, MAX_FLIGHT_SECONDS};
use crate::physics::atmosphere::atmosphere;
use crate::physics::{initial_state, step, FlightControls, StepEnvironment};

pub const MAX_LOG_ENTRIES: usize = 250;
pub const MAX_TRAIL_POINTS: usize = 30_000;
pub const MAX_HISTORY_FRAMES: usize = 30_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogKind {
    Info,
    Event,
    Warn,
    Fault,
    Debug,
}

#[derive(Clone, Debug)]
pub struct LogEntry {
    pub time: f64,
    pub kind: LogKind,
    pub text: String,
}

pub struct Simulation {
    pub config: Config,
    pub tier: Tier,
    pub seed: u64,
    pub force_stock: bool,
    pub target_range_override: Option<f64>,
    pub mission: Mission,
    pub state: PhysicsState,
    pub bus: AvionicsBus,
    pub status: crate::model::FlightStatus,
    pub score: Option<Scorecard>,
    pub logs: VecDeque<LogEntry>,
    pub history: Vec<HistoryFrame>,
    pub flight_ticks: u64,
}

impl Simulation {
    pub fn new(config: Config, tier: Tier, seed: u64, force_stock: bool) -> Result<Self, String> {
        let resolved = resolve_bus_config(&config, tier, force_stock)?;
        let mission = Mission::generate(tier, seed);
        let state = initial_state(mission.origin, 0.0);
        let bus = AvionicsBus::new(resolved);
        let mut sim = Self {
            config,
            tier,
            seed,
            force_stock,
            target_range_override: None,
            mission,
            state,
            bus,
            status: crate::model::FlightStatus::Ready,
            score: None,
            logs: VecDeque::new(),
            history: Vec::new(),
            flight_ticks: 0,
        };
        sim.push_log(LogKind::Info, sim.mission_banner());
        Ok(sim)
    }

    pub fn new_with_range(
        config: Config,
        tier: Tier,
        seed: u64,
        force_stock: bool,
        range: f64,
    ) -> Result<Self, String> {
        let mut sim = Self::new(config, tier, seed, force_stock)?;
        sim.target_range_override = Some(range);
        sim.reset_mission_state();
        Ok(sim)
    }

    fn mission_banner(&self) -> String {
        format!(
            "MISSION {} SEED {} · TARGET {:.1} km · WIND {:.1} m/s",
            self.tier.as_str(),
            self.seed,
            self.mission.initial_target_range_m / 1000.0,
            (self.mission.wind.base[0].powi(2) + self.mission.wind.base[1].powi(2)).sqrt()
        )
    }

    pub fn push_log(&mut self, kind: LogKind, text: impl Into<String>) {
        while self.logs.len() >= MAX_LOG_ENTRIES {
            self.logs.pop_front();
        }
        self.logs.push_back(LogEntry {
            time: self.state.time,
            kind,
            text: text.into(),
        });
    }

    fn reset_mission_state(&mut self) {
        self.mission =
            Mission::generate_with_range(self.tier, self.seed, self.target_range_override);
        self.state = initial_state(self.mission.origin, 0.0);
        self.status = crate::model::FlightStatus::Ready;
        self.score = None;
        self.history.clear();
        self.flight_ticks = 0;
        self.state.trail.clear();
    }

    /// Rebuild the avionics bus for the current tier/config.
    fn rebuild_bus(&mut self) -> Result<(), String> {
        let resolved = resolve_bus_config(&self.config, self.tier, self.force_stock)?;
        self.bus.shutdown_children();
        self.bus = AvionicsBus::new(resolved);
        Ok(())
    }

    /// Re-roll or change mission parameters, returning to the ready state.
    pub fn reconfigure(
        &mut self,
        tier: Tier,
        seed: u64,
        new_range_override: Option<f64>,
    ) -> Result<(), String> {
        let old_tier = self.tier;
        let old_seed = self.seed;
        let old_override = self.target_range_override;
        self.tier = tier;
        self.seed = seed;
        self.target_range_override = new_range_override;
        if let Err(e) = self.rebuild_bus() {
            self.tier = old_tier;
            self.seed = old_seed;
            self.target_range_override = old_override;
            return Err(e);
        }
        self.reset_mission_state();
        self.logs.clear();
        self.push_log(LogKind::Info, self.mission_banner());
        Ok(())
    }

    /// Re-load build hooks and spawn modules, then ignite the missile.
    pub fn launch(&mut self) {
        if self.status == crate::model::FlightStatus::Flying {
            return;
        }
        // A new launch always starts from a clean, deterministic mission state.
        self.reset_mission_state();
        self.logs.clear();
        self.push_log(LogKind::Info, self.mission_banner());

        match self.bus.prepare() {
            Ok(build_logs) => {
                for log in build_logs {
                    self.push_log(LogKind::Event, log);
                }
            }
            Err(fault) => {
                self.push_log(LogKind::Fault, fault.summary());
                self.status = crate::model::FlightStatus::Ready;
                self.state.phase = Phase::Ready;
                return;
            }
        }

        self.state.phase = Phase::Boost;
        self.state.tick = 0;
        self.state.time = 0.0;
        self.status = crate::model::FlightStatus::Flying;
        self.state.trail.push(crate::model::TrailPoint {
            tick: 0,
            pos: self.state.pos,
        });
        self.push_log(LogKind::Event, "LAUNCH · solid booster ignition");
    }

    pub fn abort(&mut self) {
        if self.status == crate::model::FlightStatus::Flying {
            self.state.phase = Phase::Aborted;
            self.state.failure_reason = Some("ABORTED BY OPERATOR".to_string());
            self.push_log(LogKind::Warn, "ABORT commanded · fins locked");
            self.finish_flight();
        }
    }

    fn finish_flight(&mut self) {
        self.status = crate::model::FlightStatus::Finished;
        self.bus.shutdown_children();
        let avg_us = self.bus.overall_avg_latency_us();
        let score = evaluate(&self.mission, &self.state, self.flight_ticks, avg_us);
        self.push_log(
            if score.passed {
                LogKind::Event
            } else {
                LogKind::Fault
            },
            format!("DEBRIEF · {}", score.summary_line()),
        );
        self.score = Some(score);
    }

    /// Advance the simulation by one fixed 10 ms tick.
    pub fn step_tick(&mut self) {
        if self.status != crate::model::FlightStatus::Flying {
            return;
        }
        if !self.state.phase.is_flying() {
            self.finish_flight();
            return;
        }
        let dt = DT;
        self.mission.update(self.state.pos, self.state.time, dt);

        let controls = match self.bus.tick(&self.state, &self.mission) {
            Ok(outputs) => {
                self.apply_bus_outputs(&outputs);
                FlightControls {
                    fins: [
                        outputs.fins[0].clamp(-1.0, 1.0),
                        outputs.fins[1].clamp(-1.0, 1.0),
                        outputs.fins[2].clamp(-1.0, 1.0),
                    ],
                    jettison_booster: outputs.jettison_booster,
                    ignite_ramjet: outputs.ignite_ramjet,
                    throttle: outputs.throttle.clamp(0.0, 1.0),
                    max_g_limit: outputs.max_g_limit,
                    max_throttle_cap: outputs.max_throttle_cap,
                }
            }
            Err(fault) => {
                self.handle_bus_fault(fault);
                return;
            }
        };

        let wind = self.mission.wind.at(self.state.time);
        let events = {
            let env = StepEnvironment {
                terrain: &self.mission.terrain,
                wind,
                target_pos: self.mission.target.pos,
                hard_skimming: self.mission.is_hard_rules(),
                popup_range_m: self.mission.popup_range_m,
            };
            step(&mut self.state, &env, &controls, dt)
        };

        if events.booster_depleted {
            self.push_log(LogKind::Event, "BOOSTER propellant depleted · coast");
        }
        if events.booster_jettisoned {
            self.push_log(
                if self.state.valid_jettison {
                    LogKind::Event
                } else {
                    LogKind::Warn
                },
                format!(
                    "BOOSTER JETTISON at Mach {:.2}{}",
                    self.state.jettison_mach.unwrap_or(0.0),
                    if self.state.valid_jettison {
                        ""
                    } else {
                        " (invalid)"
                    }
                ),
            );
        }
        if events.ramjet_ignited {
            self.push_log(LogKind::Event, "RAMJET ignition");
        }
        if events.ramjet_flameout {
            self.push_log(
                LogKind::Fault,
                self.state
                    .failure_reason
                    .clone()
                    .unwrap_or_else(|| "RAMJET FLAMEOUT".to_string()),
            );
        }
        if events.structural_failure {
            self.push_log(
                LogKind::Fault,
                self.state
                    .failure_reason
                    .clone()
                    .unwrap_or_else(|| "STRUCTURAL FAILURE".to_string()),
            );
        }
        if events.terrain_impact {
            if self.state.miss_distance_m <= Scorecard::cep_limit_for(self.tier) {
                self.push_log(
                    LogKind::Event,
                    format!(
                        "IMPACT · miss {:.2} m · Mach {:.2}",
                        self.state.miss_distance_m, self.state.mach
                    ),
                );
            } else {
                let reason = format!("TERRAIN IMPACT · miss {:.1} m", self.state.miss_distance_m);
                self.state.failure_reason = Some(reason.clone());
                self.push_log(LogKind::Fault, reason);
            }
        }

        // Trail + history snapshot.
        self.state.trail.push(crate::model::TrailPoint {
            tick: self.state.tick,
            pos: self.state.pos,
        });
        if self.state.trail.len() > MAX_TRAIL_POINTS {
            let drop = self.state.trail.len() - MAX_TRAIL_POINTS;
            self.state.trail.drain(0..drop);
        }
        self.record_history();
        self.flight_ticks += 1;

        if self.state.phase == Phase::Impact || self.state.phase == Phase::Failed {
            self.finish_flight();
            return;
        }

        // End flights that have flown past a missed target.
        let rel = [
            self.state.pos[0] - self.mission.target.pos[0],
            self.state.pos[1] - self.mission.target.pos[1],
            self.state.pos[2] - self.mission.target.pos[2],
        ];
        let axis = self.mission.target_axis;
        let along = rel[0] * axis[0] + rel[1] * axis[1];
        let dist = (rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2]).sqrt();
        if along > 800.0 && dist > 400.0 && self.state.time > 2.0 {
            self.state.phase = Phase::Impact;
            let cep_limit = Scorecard::cep_limit_for(self.tier);
            if self.state.miss_distance_m <= cep_limit {
                // The closest approach was inside the tier's lethal CEP; the
                // target was struck even if the airframe kept flying past it.
                self.push_log(
                    LogKind::Event,
                    format!("TARGET IMPACT · miss {:.2} m", self.state.miss_distance_m),
                );
            } else {
                self.state.failure_reason = Some(format!(
                    "MISSED TARGET by {:.1} m",
                    self.state.miss_distance_m
                ));
                self.push_log(
                    LogKind::Warn,
                    format!("TARGET PASSED · miss {:.1} m", self.state.miss_distance_m),
                );
            }
            self.finish_flight();
            return;
        }
        if self.state.time >= MAX_FLIGHT_SECONDS {
            self.state.phase = Phase::Failed;
            self.state.failure_reason = Some("FLIGHT TIMEOUT".to_string());
            self.push_log(LogKind::Fault, "FLIGHT TIMEOUT · 180 s elapsed");
            self.finish_flight();
        }
    }

    fn apply_bus_outputs(&mut self, outputs: &BusOutputs) {
        self.state.fins = outputs.fins;
    }

    fn handle_bus_fault(&mut self, fault: BusFault) {
        self.push_log(LogKind::Fault, fault.summary());
        self.state.phase = Phase::Failed;
        self.state.failure_reason = Some(format!(
            "{} · {} · {}",
            fault.kind.label(),
            fault.slot.name().to_ascii_uppercase(),
            fault.message
        ));
        // Lock fins immediately.
        self.state.fins = [0.0; 3];
        self.finish_flight();
    }

    fn record_history(&mut self) {
        let weather = atmosphere(self.state.altitude.max(0.0));
        let rel_p = [
            self.mission.target.pos[0] - self.state.pos[0],
            self.mission.target.pos[1] - self.state.pos[1],
            self.mission.target.pos[2] - self.state.pos[2],
        ];
        let range = (rel_p[0] * rel_p[0] + rel_p[1] * rel_p[1] + rel_p[2] * rel_p[2]).sqrt();
        let rel_v = [
            self.mission.target.vel[0] - self.state.vel[0],
            self.mission.target.vel[1] - self.state.vel[1],
            self.mission.target.vel[2] - self.state.vel[2],
        ];
        let closing = if range > 1e-6 {
            -(rel_v[0] * rel_p[0] + rel_v[1] * rel_p[1] + rel_v[2] * rel_p[2]) / range
        } else {
            0.0
        };
        let closing_mach = closing / weather.speed_of_sound_m_s;
        let frame = HistoryFrame {
            tick: self.state.tick,
            time: self.state.time,
            phase: self.state.phase,
            pos: self.state.pos,
            vel: self.state.vel,
            attitude: self.state.attitude,
            angular_vel: self.state.angular_vel,
            target_pos: self.mission.target.pos,
            target_vel: self.mission.target.vel,
            mach: self.state.mach,
            agl: self.state.agl,
            dynamic_pressure: self.state.dynamic_pressure,
            skin_temp_c: self.state.skin_temp_c,
            g_load: self.state.g_load,
            fuel_fraction: self.state.fuel_fraction(),
            throttle: self.state.throttle,
            target_range_m: range,
            closing_mach,
        };
        self.history.push(frame);
        if self.history.len() > MAX_HISTORY_FRAMES {
            let drop = self.history.len() - MAX_HISTORY_FRAMES;
            self.history.drain(0..drop);
        }
    }

    pub fn target_range_m(&self) -> f64 {
        let p = self.state.pos;
        let t = self.mission.target.pos;
        ((p[0] - t[0]).powi(2) + (p[1] - t[1]).powi(2) + (p[2] - t[2]).powi(2)).sqrt()
    }

    pub fn closing_mach(&self) -> f64 {
        let p = self.state.pos;
        let t = self.mission.target.pos;
        let rel_p = [t[0] - p[0], t[1] - p[1], t[2] - p[2]];
        let range = (rel_p[0] * rel_p[0] + rel_p[1] * rel_p[1] + rel_p[2] * rel_p[2]).sqrt();
        if range <= 1e-6 {
            return 0.0;
        }
        let rel_v = [
            self.mission.target.vel[0] - self.state.vel[0],
            self.mission.target.vel[1] - self.state.vel[1],
            self.mission.target.vel[2] - self.state.vel[2],
        ];
        let closing = -(rel_v[0] * rel_p[0] + rel_v[1] * rel_p[1] + rel_v[2] * rel_p[2]) / range;
        let a = atmosphere(self.state.altitude.max(0.0)).speed_of_sound_m_s;
        closing / a
    }
}
