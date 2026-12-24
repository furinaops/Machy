//! Shared domain types used by the physics, avionics bus, mission, and TUI.

use serde::{Deserialize, Serialize};

pub type Vec3 = [f64; 3];

pub const G0: f64 = 9.80665;
pub const DT: f64 = 0.01;
pub const TICK_HZ: f64 = 100.0;
pub const WATCHDOG_MS: u64 = 5;
pub const STARTUP_GRACE_MS: u64 = 1_500;
pub const MAX_FLIGHT_SECONDS: f64 = 180.0;
pub const HARD_POPUP_RANGE_M: f64 = 2_000.0;
pub const HARD_ALTITUDE_LIMIT_M: f64 = 35.0;
pub const HARD_SKIN_TEMP_LIMIT_C: f64 = 650.0;
pub const RAMJET_MAX_ALTITUDE_M: f64 = 22_000.0;
pub const RAMJET_MIN_MACH: f64 = 2.2;
pub const STRUCTURAL_G_LIMIT: f64 = 22.0;
pub const STRUCTURAL_MACH_THRESHOLD: f64 = 3.5;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "UPPERCASE")]
pub enum Tier {
    Easy,
    Intermediate,
    Hard,
    Custom,
}

impl Tier {
    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_uppercase().as_str() {
            "EASY" => Some(Tier::Easy),
            "INTERMEDIATE" => Some(Tier::Intermediate),
            "HARD" => Some(Tier::Hard),
            "CUSTOM" => Some(Tier::Custom),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Tier::Easy => "EASY",
            Tier::Intermediate => "INTERMEDIATE",
            Tier::Hard => "HARD",
            Tier::Custom => "CUSTOM",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Tier::Easy => Tier::Intermediate,
            Tier::Intermediate => Tier::Hard,
            Tier::Hard => Tier::Custom,
            Tier::Custom => Tier::Easy,
        }
    }

    /// Slot capacity advertised by the tier. CUSTOM reserves two extra slots
    /// beyond the contracts currently defined by the specification.
    pub fn capacity(self) -> usize {
        match self {
            Tier::Easy => 3,
            Tier::Intermediate => 5,
            Tier::Hard => 8,
            Tier::Custom => 11,
        }
    }

    pub fn slots(self) -> &'static [Slot] {
        match self {
            Tier::Easy => &[Slot::Nav, Slot::Guidance, Slot::Autopilot],
            // The navigation slot and the INS replacement are both present on
            // Intermediate/Hard so the documented module counts hold; guidance
            // consumes the INS output when it exists.
            Tier::Intermediate => &[
                Slot::Nav,
                Slot::InsFilter,
                Slot::Guidance,
                Slot::Autopilot,
                Slot::Propulsion,
            ],
            Tier::Hard => &[
                Slot::Nav,
                Slot::InsFilter,
                Slot::Guidance,
                Slot::Autopilot,
                Slot::Propulsion,
                Slot::Seeker,
                Slot::Altimeter,
                Slot::AirData,
            ],
            Tier::Custom => &[
                Slot::Clock,
                Slot::Nav,
                Slot::InsFilter,
                Slot::Guidance,
                Slot::Autopilot,
                Slot::Propulsion,
                Slot::Seeker,
                Slot::Altimeter,
                Slot::AirData,
            ],
        }
    }

    pub fn allows_stock_fallback(self) -> bool {
        matches!(self, Tier::Easy | Tier::Intermediate)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Slot {
    Clock,
    Nav,
    InsFilter,
    Guidance,
    Autopilot,
    Propulsion,
    Seeker,
    Altimeter,
    AirData,
}

impl Slot {
    pub const ALL: [Slot; 9] = [
        Slot::Clock,
        Slot::Nav,
        Slot::InsFilter,
        Slot::Guidance,
        Slot::Autopilot,
        Slot::Propulsion,
        Slot::Seeker,
        Slot::Altimeter,
        Slot::AirData,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Slot::Clock => "clock",
            Slot::Nav => "nav",
            Slot::InsFilter => "ins_filter",
            Slot::Guidance => "guidance",
            Slot::Autopilot => "autopilot",
            Slot::Propulsion => "propulsion",
            Slot::Seeker => "seeker",
            Slot::Altimeter => "altimeter",
            Slot::AirData => "air_data",
        }
    }

    pub fn from_name(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "clock" => Some(Slot::Clock),
            "nav" => Some(Slot::Nav),
            "ins_filter" | "ins" => Some(Slot::InsFilter),
            "guidance" => Some(Slot::Guidance),
            "autopilot" => Some(Slot::Autopilot),
            "propulsion" => Some(Slot::Propulsion),
            "seeker" => Some(Slot::Seeker),
            "altimeter" => Some(Slot::Altimeter),
            "air_data" => Some(Slot::AirData),
            _ => None,
        }
    }
}

/// The navigation source consumed by guidance. `ins_filter` replaces the clean
/// `nav` module wherever it exists.
pub fn navigation_source(tier: Tier) -> Slot {
    if tier.slots().contains(&Slot::InsFilter) {
        Slot::InsFilter
    } else {
        Slot::Nav
    }
}

pub fn has_slot(tier: Tier, slot: Slot) -> bool {
    tier.slots().contains(&slot)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Ready,
    Boost,
    Coast,
    Ramjet,
    Failed,
    Impact,
    Aborted,
}

impl Phase {
    pub fn as_str(self) -> &'static str {
        match self {
            Phase::Ready => "READY",
            Phase::Boost => "BOOST",
            Phase::Coast => "COAST",
            Phase::Ramjet => "RAMJET",
            Phase::Failed => "FAILED",
            Phase::Impact => "IMPACT",
            Phase::Aborted => "ABORTED",
        }
    }

    pub fn is_flying(self) -> bool {
        matches!(self, Phase::Boost | Phase::Coast | Phase::Ramjet)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightStatus {
    Ready,
    Flying,
    Finished,
}

#[derive(Clone, Debug)]
pub struct TrailPoint {
    pub tick: u64,
    pub pos: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct Debris {
    pub pos: Vec3,
    pub vel: Vec3,
    pub age: f64,
}

/// Complete physical state of the missile. Angles are radians. Attitude is
/// `[roll, pitch, yaw]`; yaw is measured counter-clockwise from +x (East).
#[derive(Clone, Debug)]
pub struct PhysicsState {
    pub tick: u64,
    pub time: f64,
    pub phase: Phase,
    pub pos: Vec3,
    pub vel: Vec3,
    pub attitude: Vec3,
    /// Body rates `[p, q, r]` for roll, pitch, yaw.
    pub angular_vel: Vec3,
    pub mass: f64,
    pub booster_fuel: f64,
    pub ramjet_fuel: f64,
    pub booster_attached: bool,
    pub booster_jettisoned: bool,
    pub valid_jettison: bool,
    pub jettison_time: Option<f64>,
    pub jettison_mach: Option<f64>,
    pub ramjet_ignited: bool,
    pub ramjet_flameout: bool,
    pub throttle: f64,
    pub fins: [f64; 3],
    pub mach: f64,
    pub altitude: f64,
    pub agl: f64,
    pub air_density: f64,
    pub dynamic_pressure: f64,
    pub skin_temp_c: f64,
    pub g_load: f64,
    pub peak_mach: f64,
    pub peak_g: f64,
    pub peak_skin_temp_c: f64,
    pub last_specific_force: Vec3,
    pub trail: Vec<TrailPoint>,
    pub booster_debris: Option<Debris>,
    pub miss_distance_m: f64,
    pub sea_skim_violation: bool,
    pub max_agl_before_popup: f64,
    pub failure_reason: Option<String>,
}

impl PhysicsState {
    pub fn fuel_fraction(&self) -> f64 {
        let remaining = self.ramjet_fuel
            + if self.booster_attached {
                self.booster_fuel
            } else {
                0.0
            };
        (remaining
            / (crate::physics::propulsion::RAMJET_FUEL_INITIAL
                + crate::physics::propulsion::BOOSTER_PROPELLANT_INITIAL))
            .clamp(0.0, 1.0)
    }
}

#[derive(Clone, Debug)]
pub struct HistoryFrame {
    pub tick: u64,
    pub time: f64,
    pub phase: Phase,
    pub pos: Vec3,
    pub vel: Vec3,
    pub attitude: Vec3,
    pub angular_vel: Vec3,
    pub target_pos: Vec3,
    pub target_vel: Vec3,
    pub mach: f64,
    pub agl: f64,
    pub dynamic_pressure: f64,
    pub skin_temp_c: f64,
    pub g_load: f64,
    pub fuel_fraction: f64,
    pub throttle: f64,
    pub target_range_m: f64,
    pub closing_mach: f64,
}
