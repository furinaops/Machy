//! Avionics bus orchestration, scheduling, metrics, and fault handling.

pub mod runner;
pub mod schemas;
pub mod stock;

use std::collections::{BTreeMap, VecDeque};
use std::time::{Duration, Instant};

use serde::de::DeserializeOwned;
use serde_json::Value;

use crate::bus::runner::{
    resolve_command, resolve_module_path, run_build_hook, ProcessModule, RequestError,
};
use crate::bus::schemas::*;
use crate::bus::stock::StockModule;
use crate::config::{ResolvedModule, ResolvedSlot};
use crate::mission::{gaussian, Mission};
use crate::model::{navigation_source, PhysicsState, Slot, Vec3, STARTUP_GRACE_MS, WATCHDOG_MS};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaultKind {
    ContractViolation,
    WatchdogTimeout,
    ProcessCrash,
    Preflight,
}

impl FaultKind {
    pub fn label(self) -> &'static str {
        match self {
            FaultKind::ContractViolation => "CONTRACT_VIOLATION",
            FaultKind::WatchdogTimeout => "WATCHDOG_TIMEOUT",
            FaultKind::ProcessCrash => "PROCESS_CRASH",
            FaultKind::Preflight => "PREFLIGHT_ERROR",
        }
    }

    pub fn badge(self) -> &'static str {
        match self {
            FaultKind::WatchdogTimeout => "[TIMEOUT]",
            _ => "[FAULT]",
        }
    }
}

#[derive(Clone, Debug)]
pub struct BusFault {
    pub slot: Slot,
    pub kind: FaultKind,
    pub message: String,
    pub stderr: Vec<String>,
}

impl BusFault {
    pub fn summary(&self) -> String {
        let mut text = format!(
            "{} · {} · {}",
            self.slot.name().to_ascii_uppercase(),
            self.kind.label(),
            self.message
        );
        if !self.stderr.is_empty() {
            text.push_str(" | ");
            text.push_str(&self.stderr.join(" / "));
        }
        text
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModuleStatus {
    Idle,
    Ok,
    Fault,
    Timeout,
}

impl ModuleStatus {
    pub fn badge(self) -> &'static str {
        match self {
            ModuleStatus::Idle => "[IDLE]",
            ModuleStatus::Ok => "[OK]",
            ModuleStatus::Fault => "[FAULT]",
            ModuleStatus::Timeout => "[TIMEOUT]",
        }
    }
}

enum Backend {
    Stock(StockModule),
    External(ProcessModule),
}

pub struct ModuleRuntime {
    pub slot: Slot,
    pub display_path: String,
    pub status: ModuleStatus,
    pub latencies_us: VecDeque<u64>,
    pub calls: u64,
    pub last_debug: Option<Value>,
    pub last_error: Option<String>,
    pub stderr_tail: Vec<String>,
    resolved: ResolvedModule,
    backend: Option<Backend>,
}

impl ModuleRuntime {
    fn new(resolved: ResolvedSlot) -> Self {
        let display_path = match &resolved.module {
            ResolvedModule::Stock => "stock".to_string(),
            ResolvedModule::External { display_path, .. } => display_path.clone(),
        };
        Self {
            slot: resolved.slot,
            display_path,
            status: ModuleStatus::Idle,
            latencies_us: VecDeque::with_capacity(200),
            calls: 0,
            last_debug: None,
            last_error: None,
            stderr_tail: Vec::new(),
            resolved: resolved.module,
            backend: None,
        }
    }

    pub fn avg_latency_us(&self) -> f64 {
        if self.latencies_us.is_empty() {
            return 0.0;
        }
        self.latencies_us.iter().map(|v| *v as f64).sum::<f64>() / self.latencies_us.len() as f64
    }

    pub fn max_latency_us(&self) -> u64 {
        self.latencies_us.iter().copied().max().unwrap_or(0)
    }

    fn reset_metrics(&mut self) {
        self.status = ModuleStatus::Idle;
        self.latencies_us.clear();
        self.calls = 0;
        self.last_debug = None;
        self.last_error = None;
        self.stderr_tail.clear();
        self.backend = None;
    }

    fn record_latency(&mut self, micros: u64) {
        while self.latencies_us.len() >= 200 {
            self.latencies_us.pop_front();
        }
        self.latencies_us.push_back(micros);
        self.calls += 1;
    }

    fn fail(&mut self, kind: FaultKind, message: String) -> (FaultKind, String) {
        if kind == FaultKind::ContractViolation {
            if let Some(Backend::External(proc)) = self.backend.as_mut() {
                proc.terminate();
            }
        }
        self.status = if kind == FaultKind::WatchdogTimeout {
            ModuleStatus::Timeout
        } else {
            ModuleStatus::Fault
        };
        self.last_error = Some(message.clone());
        self.stderr_tail = match self.backend.as_ref() {
            Some(Backend::External(proc)) => proc.stderr_lines(),
            _ => Vec::new(),
        };
        (kind, message)
    }

    fn invoke<T: DeserializeOwned + ValidateRange>(
        &mut self,
        input: Option<&Value>,
        timeout: Duration,
    ) -> Result<(T, Option<Value>), (FaultKind, String)> {
        let started = Instant::now();
        let result: Result<(T, Option<Value>), (FaultKind, String)> = match self.backend.as_mut() {
            Some(Backend::Stock(stock)) => match stock.respond(input) {
                Ok(value) => match serde_json::to_string(&value) {
                    Ok(text) => match parse_output::<T>(&text) {
                        Ok(parsed) => Ok(parsed),
                        Err(e) => Err((FaultKind::ContractViolation, e)),
                    },
                    Err(e) => Err((FaultKind::ContractViolation, e.to_string())),
                },
                Err(e) => Err((FaultKind::ContractViolation, e)),
            },
            Some(Backend::External(proc)) => {
                let payload = match input {
                    Some(value) => match encode_input(value) {
                        Ok(line) => line,
                        Err(e) => {
                            return Err((FaultKind::ContractViolation, e));
                        }
                    },
                    // Input-less clock trigger: a bare newline.
                    None => String::new(),
                };
                match proc.request(&payload, timeout) {
                    Ok(text) => match parse_output::<T>(&text) {
                        Ok(parsed) => Ok(parsed),
                        Err(e) => Err((FaultKind::ContractViolation, e)),
                    },
                    Err(RequestError::Timeout) => Err((
                        FaultKind::WatchdogTimeout,
                        format!("no complete line within {} ms", timeout.as_millis()),
                    )),
                    Err(RequestError::ContractViolation(msg)) => {
                        Err((FaultKind::ContractViolation, msg))
                    }
                    Err(RequestError::Crashed(msg)) => Err((FaultKind::ProcessCrash, msg)),
                }
            }
            None => Err((
                FaultKind::ProcessCrash,
                "module is not running (preflight did not start it)".to_string(),
            )),
        };
        let elapsed_us = started.elapsed().as_micros() as u64;
        match result {
            Ok((parsed, debug)) => {
                self.status = ModuleStatus::Ok;
                self.last_error = None;
                self.last_debug = debug.clone();
                self.record_latency(elapsed_us);
                if let Some(Backend::External(proc)) = self.backend.as_ref() {
                    self.stderr_tail = proc.stderr_lines();
                }
                Ok((parsed, debug))
            }
            Err((kind, message)) => Err(self.fail(kind, message)),
        }
    }

    fn check_clock(
        &mut self,
        out: &ClockOutput,
        expected_tick: u64,
        expected_time: f64,
    ) -> Result<(), (FaultKind, String)> {
        if out.tick != expected_tick {
            return Err(self.fail(
                FaultKind::ContractViolation,
                format!(
                    "clock tick mismatch: got {}, expected {}",
                    out.tick, expected_tick
                ),
            ));
        }
        if (out.sim_time_s - expected_time).abs() > 1e-4 {
            return Err(self.fail(
                FaultKind::ContractViolation,
                format!(
                    "clock sim_time_s mismatch: got {}, expected {:.3}",
                    out.sim_time_s, expected_time
                ),
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct BusOutputs {
    pub nav_state: NavOutput,
    pub desired_pitch: f64,
    pub desired_yaw: f64,
    pub fins: [f64; 3],
    pub jettison_booster: bool,
    pub ignite_ramjet: bool,
    pub throttle: f64,
    pub target_pos: Vec3,
    pub target_vel: Vec3,
    pub max_g_limit: f64,
    pub max_throttle_cap: f64,
    pub altitude_bias_cmd: f64,
    pub clock: Option<ClockOutput>,
}

pub struct AvionicsBus {
    pub modules: Vec<ModuleRuntime>,
    pub faults: Vec<BusFault>,
    auto_propulsion: StockModule,
    startup_grace_pending: bool,
}

impl AvionicsBus {
    pub fn new(resolved: Vec<ResolvedSlot>) -> Self {
        Self {
            modules: resolved.into_iter().map(ModuleRuntime::new).collect(),
            faults: Vec::new(),
            auto_propulsion: StockModule::for_slot(Slot::Propulsion),
            startup_grace_pending: false,
        }
    }

    pub fn index_of(&self, slot: Slot) -> Option<usize> {
        self.modules.iter().position(|m| m.slot == slot)
    }

    fn fault_for(&self, index: usize, kind: FaultKind, message: String) -> BusFault {
        let module = &self.modules[index];
        BusFault {
            slot: module.slot,
            kind,
            message,
            stderr: module.stderr_tail.clone(),
        }
    }

    /// Release all child processes, keeping the last status/metrics for the
    /// debrief screen.
    pub fn shutdown_children(&mut self) {
        for module in &mut self.modules {
            if let Some(Backend::External(proc)) = module.backend.as_mut() {
                proc.terminate();
                module.stderr_tail = proc.stderr_lines();
            }
        }
    }

    /// Run build hooks and spawn/reset every module before ignition.
    pub fn prepare(&mut self) -> Result<Vec<String>, BusFault> {
        self.faults.clear();
        let mut logs = Vec::new();
        for idx in 0..self.modules.len() {
            self.modules[idx].reset_metrics();
            let slot = self.modules[idx].slot;
            let resolved = self.modules[idx].resolved.clone();
            match resolved {
                ResolvedModule::Stock => {
                    self.modules[idx].backend = Some(Backend::Stock(StockModule::for_slot(slot)));
                }
                ResolvedModule::External {
                    path,
                    display_path,
                    build_cmd,
                } => {
                    match run_build_hook(&path, build_cmd.as_deref()) {
                        Ok(Some(log)) => {
                            logs.push(format!(
                                "BUILD {}: {}",
                                slot.name(),
                                log.replace('\n', " | ")
                            ));
                        }
                        Ok(None) => {}
                        Err(failure) => {
                            let message = failure.message();
                            let stderr_lines: Vec<String> = failure
                                .stderr
                                .lines()
                                .map(|l| l.trim().to_string())
                                .filter(|l| !l.is_empty())
                                .take(40)
                                .collect();
                            self.modules[idx].status = ModuleStatus::Fault;
                            self.modules[idx].last_error = Some(message.clone());
                            self.modules[idx].stderr_tail = stderr_lines.clone();
                            let fault = BusFault {
                                slot,
                                kind: FaultKind::Preflight,
                                message,
                                stderr: stderr_lines,
                            };
                            self.faults.push(fault.clone());
                            self.shutdown_children();
                            return Err(fault);
                        }
                    }
                    let command = match resolve_command(&path) {
                        Ok(cmd) => cmd,
                        Err(e) => {
                            let (_kind, msg) = self.modules[idx].fail(FaultKind::Preflight, e);
                            let fault = self.fault_for(idx, FaultKind::Preflight, msg);
                            self.faults.push(fault.clone());
                            self.shutdown_children();
                            return Err(fault);
                        }
                    };
                    match ProcessModule::spawn(slot, &path, display_path, &command) {
                        Ok(proc) => {
                            self.modules[idx].stderr_tail = proc.stderr_lines();
                            self.modules[idx].backend = Some(Backend::External(proc));
                        }
                        Err(e) => {
                            let (_kind, msg) = self.modules[idx].fail(FaultKind::Preflight, e);
                            let fault = self.fault_for(idx, FaultKind::Preflight, msg);
                            self.faults.push(fault.clone());
                            self.shutdown_children();
                            return Err(fault);
                        }
                    }
                }
            }
        }
        self.auto_propulsion = StockModule::for_slot(Slot::Propulsion);
        self.startup_grace_pending = true;
        Ok(logs)
    }

    fn call<T: DeserializeOwned + ValidateRange>(
        &mut self,
        index: usize,
        input: Option<&Value>,
        timeout: Duration,
    ) -> Result<(T, Option<Value>), BusFault> {
        match self.modules[index].invoke::<T>(input, timeout) {
            Ok(ok) => Ok(ok),
            Err((kind, msg)) => {
                let fault = self.fault_for(index, kind, msg);
                self.faults.push(fault.clone());
                Err(fault)
            }
        }
    }

    fn to_value<T: serde::Serialize>(value: &T) -> Result<Value, String> {
        serde_json::to_value(value).map_err(|e| e.to_string())
    }

    fn make_return(
        mission: &Mission,
        state: &PhysicsState,
        id: u32,
        pos: Vec3,
        vel: Vec3,
        rcs: f64,
        noisy: bool,
    ) -> RadarReturn {
        let mut out_pos = pos;
        let mut out_vel = vel;
        if noisy {
            let tick = state.tick;
            let base = mission.seed ^ ((id as u64 + 1) << 20);
            for i in 0..3 {
                out_pos[i] += 1.2 * gaussian(base, tick, 200 + i as u64);
                out_vel[i] += 0.4 * gaussian(base, tick, 210 + i as u64);
            }
        }
        RadarReturn {
            id,
            pos: out_pos,
            vel: out_vel,
            rcs,
        }
    }

    /// Execute one full avionics tick. Module calls are ordered by their data
    /// dependencies and every individual call has its own watchdog deadline.
    pub fn tick(
        &mut self,
        state: &PhysicsState,
        mission: &Mission,
    ) -> Result<BusOutputs, BusFault> {
        let timeout = if self.startup_grace_pending {
            Duration::from_millis(STARTUP_GRACE_MS)
        } else {
            Duration::from_millis(WATCHDOG_MS)
        };

        // ----- clock (Custom/Hardcore) -----
        let mut clock_output = None;
        if let Some(idx) = self.index_of(Slot::Clock) {
            let (out, _) = self.call::<ClockOutput>(idx, None, timeout)?;
            if let Err((kind, msg)) = self.modules[idx].check_clock(&out, state.tick, state.time) {
                let fault = self.fault_for(idx, kind, msg);
                self.faults.push(fault.clone());
                return Err(fault);
            }
            clock_output = Some(out);
        }

        // ----- sensors and navigation filters -----
        let snapshot = mission.sensor_snapshot(state);
        let nav_input = NavInput {
            gps_pos: snapshot.gps_pos,
            imu_accel: snapshot.imu_accel,
            imu_gyro: snapshot.imu_gyro,
            gps_valid: snapshot.gps_valid,
        };
        let nav_value = Self::to_value(&nav_input).map_err(|e| BusFault {
            slot: Slot::Nav,
            kind: FaultKind::ContractViolation,
            message: e,
            stderr: Vec::new(),
        })?;
        let mut nav_outputs: BTreeMap<Slot, NavOutput> = BTreeMap::new();
        for slot in [Slot::Nav, Slot::InsFilter] {
            if let Some(idx) = self.index_of(slot) {
                let (out, _) = self.call::<NavOutput>(idx, Some(&nav_value), timeout)?;
                nav_outputs.insert(slot, out);
            }
        }
        let source = navigation_source(mission.tier);
        let nav_state = nav_outputs
            .get(&source)
            .or_else(|| nav_outputs.get(&Slot::Nav))
            .or_else(|| nav_outputs.values().next())
            .cloned()
            .ok_or_else(|| BusFault {
                slot: source,
                kind: FaultKind::ContractViolation,
                message: "no navigation module produced a state".to_string(),
                stderr: Vec::new(),
            })?;

        // ----- seeker (Hard adds chaff returns) -----
        let mut target_pos = mission.target.pos;
        let mut target_vel = mission.target.vel;
        if let Some(idx) = self.index_of(Slot::Seeker) {
            let noisy = mission.is_hard_rules();
            let mut returns = vec![Self::make_return(
                mission,
                state,
                0,
                mission.target.pos,
                mission.target.vel,
                mission.target.rcs,
                noisy,
            )];
            for decoy in &mission.decoys {
                returns.push(Self::make_return(
                    mission, state, decoy.id, decoy.pos, decoy.vel, decoy.rcs, noisy,
                ));
            }
            let input = SeekerInput { returns };
            let value = Self::to_value(&input).map_err(|e| BusFault {
                slot: Slot::Seeker,
                kind: FaultKind::ContractViolation,
                message: e,
                stderr: Vec::new(),
            })?;
            let (out, _) = self.call::<SeekerOutput>(idx, Some(&value), timeout)?;
            target_pos = out.target_pos;
            target_vel = out.target_vel;
        }

        // ----- altimeter -----
        let mut altitude_bias_cmd = 0.0;
        if let Some(idx) = self.index_of(Slot::Altimeter) {
            let terrain_here = mission.terrain.height_at(state.pos[0], state.pos[1]);
            let radar_altitude = (state.pos[2] - terrain_here).max(0.0);
            let yaw = state.attitude[2];
            let lookahead = 250.0;
            let ahead_x = state.pos[0] + yaw.cos() * lookahead;
            let ahead_y = state.pos[1] + yaw.sin() * lookahead;
            let terrain_slope =
                (mission.terrain.height_at(ahead_x, ahead_y) - terrain_here) / lookahead;
            let range_to_target = distance(state.pos, target_pos);
            let input = AltimeterInput {
                radar_altitude,
                terrain_slope,
                range_to_target,
            };
            let value = Self::to_value(&input).map_err(|e| BusFault {
                slot: Slot::Altimeter,
                kind: FaultKind::ContractViolation,
                message: e,
                stderr: Vec::new(),
            })?;
            let (out, _) = self.call::<AltimeterOutput>(idx, Some(&value), timeout)?;
            altitude_bias_cmd = out.altitude_bias_cmd;
        }

        // ----- guidance -----
        let desired_pitch;
        let desired_yaw;
        if let Some(idx) = self.index_of(Slot::Guidance) {
            let input = GuidanceInput {
                pos: nav_state.pos,
                vel: nav_state.vel,
                target_pos,
                target_vel,
            };
            let value = Self::to_value(&input).map_err(|e| BusFault {
                slot: Slot::Guidance,
                kind: FaultKind::ContractViolation,
                message: e,
                stderr: Vec::new(),
            })?;
            let (out, _) = self.call::<GuidanceOutput>(idx, Some(&value), timeout)?;
            desired_pitch = (out.desired_pitch + altitude_bias_cmd).clamp(-1.5, 1.5);
            desired_yaw = out.desired_yaw;
        } else {
            return Err(BusFault {
                slot: Slot::Guidance,
                kind: FaultKind::Preflight,
                message: "guidance slot is not configured".to_string(),
                stderr: Vec::new(),
            });
        }

        // ----- air data / thermal limiter -----
        let mut max_g_limit = 30.0;
        let mut max_throttle_cap = 1.0;
        if let Some(idx) = self.index_of(Slot::AirData) {
            let input = AirDataInput {
                dynamic_pressure: state.dynamic_pressure,
                skin_temp_c: state.skin_temp_c,
            };
            let value = Self::to_value(&input).map_err(|e| BusFault {
                slot: Slot::AirData,
                kind: FaultKind::ContractViolation,
                message: e,
                stderr: Vec::new(),
            })?;
            let (out, _) = self.call::<AirDataOutput>(idx, Some(&value), timeout)?;
            max_g_limit = out.max_g_limit;
            max_throttle_cap = out.max_throttle_cap;
        }

        // ----- autopilot -----
        let fins;
        if let Some(idx) = self.index_of(Slot::Autopilot) {
            let input = AutopilotInput {
                desired_pitch,
                desired_yaw,
                attitude: nav_state.attitude,
                angular_vel: state.angular_vel,
                mach: state.mach,
            };
            let value = Self::to_value(&input).map_err(|e| BusFault {
                slot: Slot::Autopilot,
                kind: FaultKind::ContractViolation,
                message: e,
                stderr: Vec::new(),
            })?;
            let (out, _) = self.call::<AutopilotOutput>(idx, Some(&value), timeout)?;
            fins = [out.fin_pitch, out.fin_yaw, out.fin_roll];
        } else {
            return Err(BusFault {
                slot: Slot::Autopilot,
                kind: FaultKind::Preflight,
                message: "autopilot slot is not configured".to_string(),
                stderr: Vec::new(),
            });
        }

        // ----- propulsion -----
        let prop_input = PropulsionInput {
            mach: state.mach,
            altitude: state.altitude,
            booster_fuel: state.booster_fuel,
            ramjet_fuel: state.ramjet_fuel,
            air_density: state.air_density,
        };
        let prop_value = Self::to_value(&prop_input).map_err(|e| BusFault {
            slot: Slot::Propulsion,
            kind: FaultKind::ContractViolation,
            message: e,
            stderr: Vec::new(),
        })?;
        let prop_output: PropulsionOutput = if let Some(idx) = self.index_of(Slot::Propulsion) {
            self.call::<PropulsionOutput>(idx, Some(&prop_value), timeout)?
                .0
        } else {
            // Easy tier has no propulsion slot; the stock booster/ramjet
            // controller runs automatically.
            let value = self
                .auto_propulsion
                .respond(Some(&prop_value))
                .map_err(|e| BusFault {
                    slot: Slot::Propulsion,
                    kind: FaultKind::Preflight,
                    message: e,
                    stderr: Vec::new(),
                })?;
            let text = serde_json::to_string(&value).map_err(|e| BusFault {
                slot: Slot::Propulsion,
                kind: FaultKind::Preflight,
                message: e.to_string(),
                stderr: Vec::new(),
            })?;
            parse_output::<PropulsionOutput>(&text)
                .map_err(|e| BusFault {
                    slot: Slot::Propulsion,
                    kind: FaultKind::Preflight,
                    message: e,
                    stderr: Vec::new(),
                })?
                .0
        };

        self.startup_grace_pending = false;

        Ok(BusOutputs {
            nav_state,
            desired_pitch,
            desired_yaw,
            fins,
            jettison_booster: prop_output.jettison_booster,
            ignite_ramjet: prop_output.ignite_ramjet,
            throttle: prop_output.throttle,
            target_pos,
            target_vel,
            max_g_limit,
            max_throttle_cap,
            altitude_bias_cmd,
            clock: clock_output,
        })
    }

    pub fn overall_avg_latency_us(&self) -> f64 {
        let total_calls: u64 = self.modules.iter().map(|m| m.calls).sum();
        if total_calls == 0 {
            return 0.0;
        }
        let total_us: f64 = self
            .modules
            .iter()
            .map(|m| m.latencies_us.iter().map(|v| *v as f64).sum::<f64>())
            .sum();
        total_us / total_calls as f64
    }

    pub fn current_avg_latency_us(&self) -> f64 {
        let active: Vec<&ModuleRuntime> = self.modules.iter().filter(|m| m.calls > 0).collect();
        if active.is_empty() {
            return 0.0;
        }
        active.iter().map(|m| m.avg_latency_us()).sum::<f64>() / active.len() as f64
    }
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Resolve a config slot list into bus modules using the runner path logic.
pub fn resolve_bus_config(
    config: &crate::config::Config,
    tier: crate::model::Tier,
    force_stock: bool,
) -> Result<Vec<ResolvedSlot>, String> {
    config.resolve_tier(tier, force_stock, resolve_module_path)
}

impl Drop for AvionicsBus {
    fn drop(&mut self) {
        self.shutdown_children();
    }
}
