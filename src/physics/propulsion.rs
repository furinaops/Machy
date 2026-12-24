//! Solid booster and ramjet propulsion model.
//!
//! The numbers are tuned for the game's 40 km engagement envelope: a light
//! missile is accelerated to roughly Mach 2.8-3.1 by a ~4.5 s boost, sheds a
//! 120 kg booster casing, then cruises on a throttleable ramjet.

use crate::model::{RAMJET_MAX_ALTITUDE_M, RAMJET_MIN_MACH};

pub const AIRFRAME_DRY_MASS: f64 = 32.0;
pub const BOOSTER_DRY_MASS: f64 = 120.0;
pub const BOOSTER_PROPELLANT_INITIAL: f64 = 18.0;
pub const RAMJET_FUEL_INITIAL: f64 = 20.0;

pub const BOOST_THRUST_N: f64 = 45_000.0;
pub const BOOST_BURN_SECONDS: f64 = 4.5;

pub const RAMJET_BASE_THRUST_N: f64 = 18_000.0;
/// Fuel mass flow per newton of ramjet thrust, in kg/(N*s).
pub const RAMJET_SFC: f64 = 0.00004;
/// Lowest Mach at which the ramjet produces useful thrust (below this a
/// running ramjet flames out).
pub const RAMJET_USABLE_MIN_MACH: f64 = 2.2;
pub const RAMJET_USABLE_MAX_MACH: f64 = 4.5;

pub fn initial_mass() -> f64 {
    AIRFRAME_DRY_MASS + BOOSTER_DRY_MASS + BOOSTER_PROPELLANT_INITIAL + RAMJET_FUEL_INITIAL
}

pub fn boost_mass_flow() -> f64 {
    BOOSTER_PROPELLANT_INITIAL / BOOST_BURN_SECONDS
}

/// Ramjet thrust after air-density and Mach scaling. Throttle is clamped to
/// `[0, 1]`; the caller applies any air-data throttle cap before calling.
pub fn ramjet_thrust(mach: f64, density_kg_m3: f64, throttle: f64) -> f64 {
    let throttle = throttle.clamp(0.0, 1.0);
    if throttle <= 0.0 || mach <= RAMJET_USABLE_MIN_MACH {
        return 0.0;
    }
    let rho_ratio = (density_kg_m3 / 1.225).clamp(0.0, 1.5);
    let rho_factor = rho_ratio.powf(0.7);
    // Rises from 2.2 to about 3.5, then falls off gently towards Mach 4.5.
    let mach_factor = if mach <= 3.5 {
        0.35 + 0.65
            * ((mach - RAMJET_USABLE_MIN_MACH) / (3.5 - RAMJET_USABLE_MIN_MACH)).clamp(0.0, 1.0)
    } else {
        (1.0 - 0.35 * ((mach - 3.5) / (RAMJET_USABLE_MAX_MACH - 3.5)).clamp(0.0, 1.0)).max(0.45)
    };
    throttle * RAMJET_BASE_THRUST_N * rho_factor * mach_factor
}

pub fn ramjet_fuel_flow(thrust_n: f64) -> f64 {
    thrust_n.max(0.0) * RAMJET_SFC
}

pub fn ramjet_operating_envelope_ok(mach: f64, altitude_m: f64) -> bool {
    mach >= RAMJET_MIN_MACH && altitude_m <= RAMJET_MAX_ALTITUDE_M
}
