//! Fixed-step missile flight dynamics.

pub mod atmosphere;
pub mod propulsion;

use crate::mission::Terrain;
use crate::model::{
    Debris, Phase, PhysicsState, Vec3, G0, RAMJET_MIN_MACH, STRUCTURAL_G_LIMIT,
    STRUCTURAL_MACH_THRESHOLD,
};
use atmosphere::atmosphere;
use propulsion::{
    boost_mass_flow, initial_mass, ramjet_fuel_flow, ramjet_operating_envelope_ok, ramjet_thrust,
    AIRFRAME_DRY_MASS, BOOSTER_DRY_MASS, BOOSTER_PROPELLANT_INITIAL, BOOST_BURN_SECONDS,
    BOOST_THRUST_N, RAMJET_FUEL_INITIAL,
};

pub const REFERENCE_AREA_M2: f64 = 0.05;
pub const LIFT_CURVE_SLOPE: f64 = 2.0;
pub const DEFAULT_MAX_G_LIMIT: f64 = 30.0;

#[derive(Clone, Copy, Debug)]
pub struct FlightControls {
    /// `[fin_pitch, fin_yaw, fin_roll]`, each validated to `[-1, 1]`.
    pub fins: [f64; 3],
    pub jettison_booster: bool,
    pub ignite_ramjet: bool,
    pub throttle: f64,
    pub max_g_limit: f64,
    pub max_throttle_cap: f64,
}

impl Default for FlightControls {
    fn default() -> Self {
        Self {
            fins: [0.0; 3],
            jettison_booster: false,
            ignite_ramjet: false,
            throttle: 0.0,
            max_g_limit: DEFAULT_MAX_G_LIMIT,
            max_throttle_cap: 1.0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct StepEvents {
    pub booster_depleted: bool,
    pub booster_jettisoned: bool,
    pub ramjet_ignited: bool,
    pub ramjet_flameout: bool,
    pub structural_failure: bool,
    pub terrain_impact: bool,
}

pub struct StepEnvironment<'a> {
    pub terrain: &'a Terrain,
    pub wind: Vec3,
    pub target_pos: Vec3,
    pub hard_skimming: bool,
    pub popup_range_m: f64,
}

pub fn initial_state(origin: Vec3, _initial_yaw: f64) -> PhysicsState {
    let mut state = PhysicsState {
        tick: 0,
        time: 0.0,
        phase: Phase::Ready,
        pos: origin,
        vel: [0.0; 3],
        // Launch heading is East (+x). Targets are generated in the forward
        // sector so guidance only needs a small initial slew, and nav modules
        // can integrate attitude from a known zero initial condition.
        attitude: [0.0, 0.0, 0.0],
        angular_vel: [0.0; 3],
        mass: initial_mass(),
        booster_fuel: BOOSTER_PROPELLANT_INITIAL,
        ramjet_fuel: RAMJET_FUEL_INITIAL,
        booster_attached: true,
        booster_jettisoned: false,
        valid_jettison: false,
        jettison_time: None,
        jettison_mach: None,
        ramjet_ignited: false,
        ramjet_flameout: false,
        throttle: 0.0,
        fins: [0.0; 3],
        mach: 0.0,
        altitude: origin[2],
        agl: 0.0,
        air_density: 1.225,
        dynamic_pressure: 0.0,
        skin_temp_c: 15.0,
        g_load: 1.0,
        peak_mach: 0.0,
        peak_g: 1.0,
        peak_skin_temp_c: 15.0,
        last_specific_force: [0.0, 0.0, G0],
        trail: Vec::new(),
        booster_debris: None,
        miss_distance_m: f64::INFINITY,
        sea_skim_violation: false,
        max_agl_before_popup: 0.0,
        failure_reason: None,
    };
    refresh_derived(&mut state, origin[2], 0.0, 0.0, 1.225);
    state
}

#[inline]
fn norm(v: Vec3) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

#[inline]
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn scale(v: Vec3, s: f64) -> Vec3 {
    [v[0] * s, v[1] * s, v[2] * s]
}

#[inline]
fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn normalize(v: Vec3) -> Option<Vec3> {
    let n = norm(v);
    if n > 1e-12 && n.is_finite() {
        Some(scale(v, 1.0 / n))
    } else {
        None
    }
}

pub fn wrap_angle(mut a: f64) -> f64 {
    while a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    while a < -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

pub fn body_forward(attitude: Vec3) -> Vec3 {
    let (sr, cr) = attitude[0].sin_cos();
    let _ = (sr, cr);
    let (sp, cp) = attitude[1].sin_cos();
    let (sy, cy) = attitude[2].sin_cos();
    [cp * cy, cp * sy, sp]
}

/// Drag coefficient lookup with the supersonic wave-drag spike around Mach 1.
pub fn drag_coefficient(mach: f64) -> f64 {
    const POINTS: &[(f64, f64)] = &[
        (0.0, 0.18),
        (0.75, 0.18),
        (0.92, 0.27),
        (1.02, 0.62),
        (1.18, 0.52),
        (1.5, 0.39),
        (2.0, 0.31),
        (2.8, 0.25),
        (3.5, 0.23),
        (4.5, 0.21),
        (6.0, 0.19),
    ];
    if mach <= POINTS[0].0 {
        return POINTS[0].1;
    }
    for pair in POINTS.windows(2) {
        let (m0, c0) = pair[0];
        let (m1, c1) = pair[1];
        if mach <= m1 {
            let t = (mach - m0) / (m1 - m0);
            return c0 + (c1 - c0) * t;
        }
    }
    POINTS[POINTS.len() - 1].1
}

fn point_segment_distance(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = sub(b, a);
    let len2 = dot(ab, ab);
    if len2 <= 1e-12 {
        return norm(sub(p, a));
    }
    let t = (dot(sub(p, a), ab) / len2).clamp(0.0, 1.0);
    let closest = add(a, scale(ab, t));
    norm(sub(p, closest))
}

fn refresh_derived(
    state: &mut PhysicsState,
    altitude: f64,
    mach: f64,
    dynamic_pressure: f64,
    air_density: f64,
) {
    state.altitude = altitude;
    state.mach = mach;
    state.dynamic_pressure = dynamic_pressure;
    state.air_density = air_density;
}

/// Advance the missile by one fixed step. `controls` already passed contract
/// validation and air-data limits are applied here defensively.
pub fn step(
    state: &mut PhysicsState,
    env: &StepEnvironment<'_>,
    controls: &FlightControls,
    dt: f64,
) -> StepEvents {
    let mut events = StepEvents::default();
    if !state.phase.is_flying() {
        return events;
    }

    let prev_pos = state.pos;
    let alt = state.pos[2].max(0.0);
    let isa = atmosphere(alt);

    // Atmospheric state and air-relative velocity.
    let v_rel = sub(state.vel, env.wind);
    let speed = norm(v_rel);
    let mach = speed / isa.speed_of_sound_m_s;
    let q = 0.5 * isa.density_kg_m3 * speed * speed;
    state.altitude = state.pos[2];
    state.agl = state.pos[2] - env.terrain.height_at(state.pos[0], state.pos[1]);
    state.mach = mach;
    state.air_density = isa.density_kg_m3;
    state.dynamic_pressure = q;
    state.peak_mach = state.peak_mach.max(mach);

    let terrain_height = env.terrain.height_at(state.pos[0], state.pos[1]);

    // ----- Booster burn -----
    if state.booster_attached && state.booster_fuel > 0.0 {
        let burn = (boost_mass_flow() * dt).min(state.booster_fuel);
        state.booster_fuel -= burn;
        state.mass = (state.mass - burn).max(AIRFRAME_DRY_MASS + state.ramjet_fuel);
        if state.booster_fuel <= 1e-9 {
            state.booster_fuel = 0.0;
            events.booster_depleted = true;
            if state.phase == Phase::Boost {
                state.phase = Phase::Coast;
            }
        }
    }

    // ----- Booster separation -----
    if controls.jettison_booster && state.booster_attached {
        let valid = state.booster_fuel <= 0.75 && mach >= RAMJET_MIN_MACH;
        state.booster_attached = false;
        state.booster_jettisoned = true;
        state.valid_jettison = valid;
        state.jettison_time = Some(state.time);
        state.jettison_mach = Some(mach);
        state.mass = (state.mass - BOOSTER_DRY_MASS - state.booster_fuel)
            .max(AIRFRAME_DRY_MASS + state.ramjet_fuel);
        state.booster_fuel = 0.0;
        state.booster_debris = Some(Debris {
            pos: state.pos,
            vel: state.vel,
            age: 0.0,
        });
        if state.phase == Phase::Boost || state.phase == Phase::Coast {
            state.phase = Phase::Coast;
        }
        events.booster_jettisoned = true;
    }

    // ----- Ramjet ignition / envelope -----
    if controls.ignite_ramjet && !state.ramjet_ignited && !state.booster_attached {
        if ramjet_operating_envelope_ok(mach, alt) && state.ramjet_fuel > 0.0 {
            state.ramjet_ignited = true;
            state.phase = Phase::Ramjet;
            events.ramjet_ignited = true;
        } else {
            state.ramjet_flameout = true;
            state.phase = Phase::Failed;
            state.failure_reason = Some("RAMJET FLAMEOUT (ignition outside envelope)".to_string());
            events.ramjet_flameout = true;
            return events;
        }
    }
    if state.ramjet_ignited && !ramjet_operating_envelope_ok(mach, alt) {
        state.ramjet_flameout = true;
        state.phase = Phase::Failed;
        state.failure_reason = Some(format!("RAMJET FLAMEOUT (M {:.2}, alt {:.0} m)", mach, alt));
        events.ramjet_flameout = true;
        return events;
    }

    // ----- Attitude control -----
    let authority = (q / 100_000.0).clamp(0.08, 4.0);
    let fins = [
        controls.fins[0].clamp(-1.0, 1.0),
        controls.fins[1].clamp(-1.0, 1.0),
        controls.fins[2].clamp(-1.0, 1.0),
    ];
    state.fins = fins;
    // Controls arrive as `[fin_pitch, fin_yaw, fin_roll]` while body rates
    // and attitude are `[roll, pitch, yaw]`; map the surfaces accordingly.
    let fin_by_axis = [fins[2], fins[0], fins[1]];
    for (axis, fin) in fin_by_axis.iter().enumerate() {
        let damping = 2.2 * state.angular_vel[axis];
        let accel = fin * 7.0 * authority - damping;
        state.angular_vel[axis] += accel * dt;
        state.angular_vel[axis] = state.angular_vel[axis].clamp(-6.0, 6.0);
        state.attitude[axis] += state.angular_vel[axis] * dt;
    }
    state.attitude[0] = wrap_angle(state.attitude[0]);
    state.attitude[1] = state.attitude[1].clamp(-1.35, 1.35);
    state.attitude[2] = wrap_angle(state.attitude[2]);

    let forward = body_forward(state.attitude);

    // ----- Propulsion thrust -----
    let mut thrust = 0.0;
    if state.booster_attached && state.booster_fuel > 0.0 {
        thrust = BOOST_THRUST_N;
    } else if state.ramjet_ignited && !state.ramjet_flameout && state.ramjet_fuel > 0.0 {
        let throttle = controls
            .throttle
            .clamp(0.0, 1.0)
            .min(controls.max_throttle_cap.clamp(0.0, 1.0));
        state.throttle = throttle;
        let raw_thrust = ramjet_thrust(mach, isa.density_kg_m3, throttle);
        thrust = raw_thrust;
        let fuel_burned = (ramjet_fuel_flow(raw_thrust) * dt).min(state.ramjet_fuel);
        state.ramjet_fuel -= fuel_burned;
        state.mass = (state.mass - fuel_burned).max(AIRFRAME_DRY_MASS);
    } else {
        state.throttle = 0.0;
    }

    // ----- Aerodynamic forces -----
    let area = REFERENCE_AREA_M2;
    let drag_force = if speed > 1e-6 {
        let cd = drag_coefficient(mach);
        let magnitude = q * cd * area;
        scale(v_rel, -magnitude / speed)
    } else {
        [0.0; 3]
    };

    let mut lift_force = [0.0; 3];
    if let Some(v_hat) = normalize(v_rel) {
        let along = dot(forward, v_hat);
        let lateral = sub(forward, scale(v_hat, along));
        let sin_alpha = norm(lateral);
        if sin_alpha > 1e-6 {
            if let Some(lat_hat) = normalize(lateral) {
                let mut lift_acc = q * area * LIFT_CURVE_SLOPE * sin_alpha / state.mass.max(1.0);
                let max_lift_acc = controls.max_g_limit.clamp(1.0, 60.0) * G0;
                lift_acc = lift_acc.min(max_lift_acc);
                lift_force = scale(lat_hat, lift_acc * state.mass);
            }
        }
    }

    let thrust_force = scale(forward, thrust);
    let force = add(add(thrust_force, drag_force), lift_force);
    let specific_force = scale(force, 1.0 / state.mass.max(1.0));
    let acceleration = add(specific_force, [0.0, 0.0, -G0]);

    state.last_specific_force = specific_force;
    state.g_load = norm(specific_force) / G0;
    state.peak_g = state.peak_g.max(state.g_load);

    if mach > STRUCTURAL_MACH_THRESHOLD && state.g_load > STRUCTURAL_G_LIMIT {
        state.phase = Phase::Failed;
        state.failure_reason = Some(format!(
            "STRUCTURAL FAILURE (M {:.2}, {:.1} G)",
            mach, state.g_load
        ));
        events.structural_failure = true;
        return events;
    }

    // Semi-implicit integration at 100 Hz.
    state.vel = add(state.vel, scale(acceleration, dt));
    state.pos = add(state.pos, scale(state.vel, dt));

    // ----- Thermal model -----
    let ambient_c = isa.temperature_c();
    let skin_target = ambient_c + 0.12 * isa.temperature_k * mach * mach;
    let alpha = 1.0 - (-dt / 8.0).exp();
    state.skin_temp_c += (skin_target - state.skin_temp_c) * alpha;
    state.peak_skin_temp_c = state.peak_skin_temp_c.max(state.skin_temp_c);

    // ----- Booster debris -----
    if let Some(debris) = &mut state.booster_debris {
        debris.age += dt;
        debris.vel[2] -= G0 * dt;
        debris.vel = scale(debris.vel, (-0.015 * dt).exp());
        debris.pos = add(debris.pos, scale(debris.vel, dt));
        if debris.age > 25.0 || debris.pos[2] < env.terrain.height_at(debris.pos[0], debris.pos[1])
        {
            state.booster_debris = None;
        }
    }

    // ----- Closest approach to target -----
    let miss = point_segment_distance(env.target_pos, prev_pos, state.pos);
    if miss < state.miss_distance_m {
        state.miss_distance_m = miss;
    }

    // ----- Hard-tier sea-skimming monitor -----
    let target_range = norm(sub(state.pos, env.target_pos));
    state.agl = state.pos[2] - terrain_height;
    if env.hard_skimming && state.time > BOOST_BURN_SECONDS && target_range > env.popup_range_m {
        state.max_agl_before_popup = state.max_agl_before_popup.max(state.agl);
        if state.agl > crate::model::HARD_ALTITUDE_LIMIT_M {
            state.sea_skim_violation = true;
        }
    }

    // ----- Terrain impact -----
    let ground = env.terrain.height_at(state.pos[0], state.pos[1]);
    if state.time > 0.15 && state.pos[2] <= ground {
        state.pos[2] = ground;
        events.terrain_impact = true;
        state.phase = Phase::Impact;
    }

    refresh_derived(state, state.pos[2], mach, q, isa.density_kg_m3);
    // Advance clock only for a normal step.
    state.time += dt;
    state.tick += 1;
    let _ = RAMJET_FUEL_INITIAL;
    let _ = BOOSTER_PROPELLANT_INITIAL;
    events
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::Terrain;
    use crate::model::Tier;

    fn env<'a>(terrain: &'a Terrain) -> StepEnvironment<'a> {
        StepEnvironment {
            terrain,
            wind: [0.0; 3],
            target_pos: [40_000.0, 0.0, 0.0],
            hard_skimming: false,
            popup_range_m: 2_000.0,
        }
    }

    #[test]
    fn drag_peaks_near_mach_one() {
        let sub = drag_coefficient(0.7);
        let spike = drag_coefficient(1.02);
        let sup = drag_coefficient(2.8);
        assert!(spike > sub * 2.0);
        assert!(spike > sup * 2.0);
        assert!(sup < 0.3);
    }

    #[test]
    fn boost_reaches_supersonic_and_consumes_fuel() {
        let terrain = Terrain::flat();
        let e = env(&terrain);
        let mut state = initial_state([0.0, 0.0, 1_000.0], 0.0);
        state.phase = Phase::Boost;
        let controls = FlightControls::default();
        for _ in 0..450 {
            step(&mut state, &e, &controls, 0.01);
        }
        assert!(state.booster_fuel <= 1e-6);
        assert!(state.mach > 1.0, "mach was {}", state.mach);
        assert!(state.phase == Phase::Coast);
    }

    #[test]
    fn ramjet_flames_out_below_envelope() {
        let terrain = Terrain::flat();
        let e = env(&terrain);
        let mut state = initial_state([0.0, 0.0, 100.0], 0.0);
        state.phase = Phase::Coast;
        state.booster_attached = false;
        state.booster_jettisoned = true;
        state.booster_fuel = 0.0;
        state.vel = [500.0, 0.0, 0.0]; // Mach ~1.5
        let controls = FlightControls {
            ignite_ramjet: true,
            throttle: 0.5,
            ..Default::default()
        };
        let events = step(&mut state, &e, &controls, 0.01);
        assert!(events.ramjet_flameout);
        assert!(state.ramjet_flameout);
        assert_eq!(state.phase, Phase::Failed);
    }

    #[test]
    fn structural_failure_above_g_limit_at_high_mach() {
        let terrain = Terrain::flat();
        let e = env(&terrain);
        let mut state = initial_state([0.0, 0.0, 5_000.0], 0.0);
        state.phase = Phase::Ramjet;
        state.booster_attached = false;
        state.booster_jettisoned = true;
        state.booster_fuel = 0.0;
        state.ramjet_ignited = true;
        state.mass = AIRFRAME_DRY_MASS + 10.0;
        state.vel = [1_250.0, 0.0, 0.0]; // > Mach 3.5
        state.attitude = [0.0, 0.6, 0.0]; // large alpha
        let controls = FlightControls {
            throttle: 1.0,
            max_g_limit: 60.0,
            ..Default::default()
        };
        let events = step(&mut state, &e, &controls, 0.01);
        assert!(events.structural_failure, "G was {}", state.g_load);
        assert_eq!(state.phase, Phase::Failed);
    }

    #[test]
    fn hard_sea_skim_violation_is_tracked_after_boost() {
        let terrain = Terrain::flat();
        let mut e = env(&terrain);
        e.hard_skimming = true;
        let mut state = initial_state([0.0, 0.0, 100.0], 0.0);
        state.phase = Phase::Ramjet;
        state.booster_attached = false;
        state.booster_jettisoned = true;
        state.booster_fuel = 0.0;
        state.ramjet_ignited = true;
        state.time = 6.0;
        state.vel = [900.0, 0.0, 0.0];
        let _ = step(&mut state, &e, &FlightControls::default(), 0.01);
        assert!(state.sea_skim_violation);
        let _ = Tier::Hard;
    }
}
