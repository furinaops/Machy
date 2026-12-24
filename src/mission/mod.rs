//! Seeded procedural mission generator.

pub mod scoring;

use crate::model::{PhysicsState, Tier, Vec3, G0, HARD_POPUP_RANGE_M, TICK_HZ};

const TAU: f64 = std::f64::consts::TAU;

/// Deterministic SplitMix64 PRNG.
#[derive(Clone, Debug)]
pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self {
            state: seed.wrapping_add(0x9E37_79B9_7F4A_7C15),
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    pub fn f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.f64()
    }

    pub fn signed(&mut self) -> f64 {
        self.range(-1.0, 1.0)
    }
}

/// Stateless deterministic hash helpers for per-tick sensor noise. Using tick
/// and channel indices keeps noise independent of module call order.
pub fn hash_u64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

fn unit_channel(seed: u64, tick: u64, channel: u64) -> f64 {
    let h = hash_u64(
        seed ^ tick.wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ channel.wrapping_mul(0xD1B5_4A32_D192_ED03),
    );
    ((h >> 11) as f64 / (1u64 << 53) as f64).clamp(1e-12, 1.0 - 1e-12)
}

/// Standard normal sample from two hashed uniforms.
pub fn gaussian(seed: u64, tick: u64, channel: u64) -> f64 {
    let u1 = unit_channel(seed, tick, channel);
    let u2 = unit_channel(seed, tick, channel.wrapping_add(1000));
    (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TerrainKind {
    Flat,
    Ridges,
}

#[derive(Clone, Debug)]
pub struct Terrain {
    kind: TerrainKind,
    axis: [f64; 2],
    phase1: f64,
    phase2: f64,
    phase3: f64,
    /// Target location and its height, used to keep the terminal approach
    /// corridor clear so a sea-skimming missile can pop up and hit the target
    /// instead of clipping a wave just short of it.
    target: Option<[f64; 2]>,
    target_height: f64,
}

impl Terrain {
    pub fn flat() -> Self {
        Self {
            kind: TerrainKind::Flat,
            axis: [1.0, 0.0],
            phase1: 0.0,
            phase2: 0.0,
            phase3: 0.0,
            target: None,
            target_height: 0.0,
        }
    }

    fn ridges(axis: [f64; 2], seed: u64, target: [f64; 2]) -> Self {
        let mut rng = Rng::new(seed ^ 0x7E11_A1F3);
        let mut terrain = Self {
            kind: TerrainKind::Ridges,
            axis,
            phase1: rng.range(0.0, TAU),
            phase2: rng.range(0.0, TAU),
            phase3: rng.range(0.0, TAU),
            target: None,
            target_height: 0.0,
        };
        terrain.target = Some(target);
        terrain.target_height = terrain.raw_height(target[0], target[1]);
        terrain
    }

    fn raw_height(&self, x: f64, y: f64) -> f64 {
        match self.kind {
            TerrainKind::Flat => 0.0,
            TerrainKind::Ridges => {
                let [ux, uy] = self.axis;
                let along = x * ux + y * uy;
                let across = -x * uy + y * ux;
                // Low ocean waves / rolling ridges on the direct flight
                // corridor, staying in a 12-24 m band below the 35 m
                // sea-skimming ceiling with gentle slopes the missile can
                // follow at supersonic speed.
                let waves = 18.0
                    + 4.0 * (along * 0.0007 + self.phase1).sin()
                    + 2.0 * (along * 0.0019 + self.phase2).sin()
                    + 0.5 * (along * 0.0041 + self.phase3).cos();
                // Taller ridges away from the direct corridor.
                let ridge_center = 7000.0 + 1800.0 * (along * 0.00045 + self.phase1).sin();
                let ridge_a = 120.0
                    * (0.5 + 0.5 * (along * 0.0007 + self.phase2).sin())
                    * (-((across - ridge_center) / 2600.0).powi(2)).exp();
                let ridge_b = 90.0
                    * (0.5 + 0.5 * (along * 0.0009 + self.phase3).cos())
                    * (-((across + ridge_center) / 3000.0).powi(2)).exp();
                (waves + ridge_a + ridge_b).max(0.0)
            }
        }
    }

    /// Terrain height in meters at ENU `(x, y)`.
    pub fn height_at(&self, x: f64, y: f64) -> f64 {
        if self.kind == TerrainKind::Flat {
            return 0.0;
        }
        let raw = self.raw_height(x, y);
        if let Some([tx, ty]) = self.target {
            let d = ((x - tx).powi(2) + (y - ty).powi(2)).sqrt();
            // Flatten the last 3.5 km around the target smoothly down to a
            // level pad at the target's height.
            const INNER: f64 = 800.0;
            const OUTER: f64 = 3800.0;
            if d < OUTER {
                let t = ((d - INNER) / (OUTER - INNER)).clamp(0.0, 1.0);
                let w = t * t * (3.0 - 2.0 * t);
                return self.target_height + (raw - self.target_height) * w;
            }
        }
        raw
    }
}

#[derive(Clone, Debug)]
pub struct Wind {
    pub base: Vec3,
    pub gust_amplitude: f64,
    pub gust_period_s: f64,
    pub gust_phase: f64,
}

impl Wind {
    pub fn at(&self, time: f64) -> Vec3 {
        let gust = self.gust_amplitude
            * (TAU * time / self.gust_period_s.max(0.1) + self.gust_phase).sin();
        [self.base[0] + gust, self.base[1] - gust * 0.6, 0.0]
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SensorConfig {
    pub gps_noise_m: f64,
    pub imu_accel_noise_m_s2: f64,
    pub gyro_noise_rad_s: f64,
    pub gps_dropouts: bool,
    pub gps_blackout_range_m: Option<f64>,
}

impl SensorConfig {
    pub fn clean() -> Self {
        Self {
            gps_noise_m: 0.0,
            imu_accel_noise_m_s2: 0.0,
            gyro_noise_rad_s: 0.0,
            gps_dropouts: false,
            gps_blackout_range_m: None,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SensorSnapshot {
    pub gps_pos: Vec3,
    pub imu_accel: Vec3,
    pub imu_gyro: Vec3,
    pub gps_valid: bool,
}

#[derive(Clone, Debug)]
pub struct Decoy {
    pub id: u32,
    pub pos: Vec3,
    pub vel: Vec3,
    pub rcs: f64,
    pub age: f64,
}

#[derive(Clone, Debug)]
pub struct Target {
    pub pos: Vec3,
    pub vel: Vec3,
    pub initial_pos: Vec3,
    pub speed_m_s: f64,
    pub rcs: f64,
    pub evasive_triggered: bool,
    pub evasive_time_left: f64,
    pub evasive_sign: f64,
    pub chaff_deployed: bool,
}

#[derive(Clone, Debug)]
pub struct Mission {
    pub tier: Tier,
    pub seed: u64,
    pub origin: Vec3,
    pub terrain: Terrain,
    pub target: Target,
    pub decoys: Vec<Decoy>,
    pub wind: Wind,
    pub sensor: SensorConfig,
    pub popup_range_m: f64,
    pub target_axis: [f64; 2],
    pub initial_target_range_m: f64,
    pub chaff_range_m: f64,
    pub evasive_range_m: f64,
    pub gps_blackout_range_m: Option<f64>,
    /// Radar centroid height above ground. Hard targets are ground/naval
    /// emplacements whose aim point sits a few metres above sea/ground level.
    pub target_clearance_m: f64,
}

impl Mission {
    pub fn generate(tier: Tier, seed: u64) -> Self {
        Self::generate_with_range(tier, seed, None)
    }

    pub fn generate_with_range(tier: Tier, seed: u64, range_override: Option<f64>) -> Self {
        let mut rng = Rng::new(seed ^ ((tier as u64) << 32));
        // Launch heading is East; choose targets in a forward sector so every
        // tier is reachable from the known-zero initial attitude.
        let bearing = rng.range(-0.75, 0.75);
        let dir = [bearing.cos(), bearing.sin()];
        let range = range_override.unwrap_or_else(|| match tier {
            Tier::Easy => rng.range(30_000.0, 60_000.0),
            _ => rng.range(30_000.0, 55_000.0),
        });
        let range = range.clamp(5_000.0, 90_000.0);
        let tx = dir[0] * range;
        let ty = dir[1] * range;

        let terrain = match tier {
            Tier::Hard | Tier::Custom => Terrain::ridges(dir, seed, [tx, ty]),
            Tier::Easy | Tier::Intermediate => Terrain::flat(),
        };
        // Easy/Intermediate launch from a 500 m elevation so the missile can
        // glide down onto a ground target. Hard/Custom start low over the
        // water so the sea-skimming ceiling can be met by the time boost ends.
        let launch_agl = match tier {
            Tier::Hard | Tier::Custom => 26.0,
            Tier::Easy | Tier::Intermediate => 500.0,
        };
        let origin_z = terrain.height_at(0.0, 0.0) + launch_agl;
        let target_clearance = match tier {
            Tier::Hard | Tier::Custom => 4.0,
            Tier::Easy | Tier::Intermediate => 2.0,
        };
        let target_z = terrain.height_at(tx, ty) + target_clearance;
        let origin = [0.0, 0.0, origin_z];

        let (target_speed, target_dir) = match tier {
            Tier::Easy => {
                if rng.f64() < 0.65 {
                    (0.0, rng.range(0.0, TAU))
                } else {
                    (rng.range(1.0, 3.0), rng.range(0.0, TAU))
                }
            }
            Tier::Intermediate => (rng.range(15.0, 35.0), rng.range(0.0, TAU)),
            Tier::Hard | Tier::Custom => (rng.range(15.0, 35.0), rng.range(0.0, TAU)),
        };
        let target_vel = [
            target_speed * target_dir.cos(),
            target_speed * target_dir.sin(),
            0.0,
        ];
        let target_pos = [tx, ty, target_z];

        // Wind: Intermediate has a seeded crosswind of 10-25 m/s.
        let perpendicular = [-dir[1], dir[0]];
        let cross = match tier {
            Tier::Easy => rng.range(0.0, 3.0) * if rng.f64() < 0.5 { -1.0 } else { 1.0 },
            Tier::Intermediate => rng.range(10.0, 25.0) * if rng.f64() < 0.5 { -1.0 } else { 1.0 },
            Tier::Hard | Tier::Custom => {
                rng.range(4.0, 14.0) * if rng.f64() < 0.5 { -1.0 } else { 1.0 }
            }
        };
        let wind = Wind {
            base: [perpendicular[0] * cross, perpendicular[1] * cross, 0.0],
            gust_amplitude: match tier {
                Tier::Easy => 0.4,
                Tier::Intermediate => 2.5,
                Tier::Hard | Tier::Custom => 2.0,
            },
            gust_period_s: rng.range(5.0, 11.0),
            gust_phase: rng.range(0.0, TAU),
        };

        let sensor = match tier {
            Tier::Easy => SensorConfig::clean(),
            Tier::Intermediate => SensorConfig {
                gps_noise_m: 1.5,
                imu_accel_noise_m_s2: 0.08,
                gyro_noise_rad_s: 0.002,
                gps_dropouts: true,
                gps_blackout_range_m: None,
            },
            Tier::Hard | Tier::Custom => SensorConfig {
                gps_noise_m: 2.5,
                imu_accel_noise_m_s2: 0.15,
                gyro_noise_rad_s: 0.004,
                gps_dropouts: true,
                gps_blackout_range_m: Some(10_000.0),
            },
        };

        let evasive_sign = if rng.f64() < 0.5 { -1.0 } else { 1.0 };

        Mission {
            tier,
            seed,
            origin,
            terrain,
            target: Target {
                pos: target_pos,
                vel: target_vel,
                initial_pos: target_pos,
                speed_m_s: target_speed,
                rcs: 2.5,
                evasive_triggered: false,
                evasive_time_left: 0.0,
                evasive_sign,
                chaff_deployed: false,
            },
            decoys: Vec::new(),
            wind,
            sensor,
            popup_range_m: HARD_POPUP_RANGE_M,
            target_axis: dir,
            initial_target_range_m: range,
            chaff_range_m: 10_000.0,
            evasive_range_m: 12_000.0,
            gps_blackout_range_m: sensor.gps_blackout_range_m,
            target_clearance_m: target_clearance,
        }
    }

    pub fn is_hard_rules(&self) -> bool {
        matches!(self.tier, Tier::Hard | Tier::Custom)
    }

    pub fn target_range_from(&self, pos: Vec3) -> f64 {
        distance(pos, self.target.pos)
    }

    /// Advance the target, evasive manoeuvre, and chaff decoys by one tick.
    pub fn update(&mut self, missile_pos: Vec3, time: f64, dt: f64) {
        let range = distance(missile_pos, self.target.pos);

        if self.is_hard_rules()
            && !self.target.evasive_triggered
            && range < self.evasive_range_m
            && self.target.speed_m_s > 0.1
        {
            self.target.evasive_triggered = true;
            self.target.evasive_time_left = 1.2;
        }
        if self.target.evasive_time_left > 0.0 && self.target.speed_m_s > 0.1 {
            let omega = 6.0 * G0 / self.target.speed_m_s;
            let angle = self.target.evasive_sign * omega * dt;
            let (s, c) = angle.sin_cos();
            let vx = self.target.vel[0];
            let vy = self.target.vel[1];
            self.target.vel[0] = vx * c - vy * s;
            self.target.vel[1] = vx * s + vy * c;
            self.target.evasive_time_left = (self.target.evasive_time_left - dt).max(0.0);
        }

        self.target.pos[0] += self.target.vel[0] * dt;
        self.target.pos[1] += self.target.vel[1] * dt;
        self.target.pos[2] = self
            .terrain
            .height_at(self.target.pos[0], self.target.pos[1])
            + self.target_clearance_m;

        if self.is_hard_rules() && !self.target.chaff_deployed && range < self.chaff_range_m {
            self.target.chaff_deployed = true;
            self.spawn_decoys(time);
        }

        let wind = self.wind.at(time);
        for decoy in &mut self.decoys {
            decoy.age += dt;
            let decay = (-0.9 * dt).exp();
            for (i, wind_component) in wind.iter().enumerate() {
                decoy.vel[i] = wind_component + (decoy.vel[i] - wind_component) * decay;
            }
            decoy.pos[0] += decoy.vel[0] * dt;
            decoy.pos[1] += decoy.vel[1] * dt;
            decoy.pos[2] += decoy.vel[2] * dt;
            let ground = self.terrain.height_at(decoy.pos[0], decoy.pos[1]);
            if decoy.pos[2] < ground {
                decoy.pos[2] = ground;
            }
        }
        self.decoys.retain(|d| d.age < 8.0);
    }

    fn spawn_decoys(&mut self, time: f64) {
        let tick = (time * TICK_HZ).round() as u64;
        for id in 1..=5u32 {
            let base = self.seed ^ ((id as u64) << 24) ^ tick;
            let ox = (unit_channel(base, 1, 1) * 2.0 - 1.0) * 220.0;
            let oy = (unit_channel(base, 1, 2) * 2.0 - 1.0) * 220.0;
            let oz = (unit_channel(base, 1, 3) * 2.0 - 1.0) * 40.0 + 15.0;
            let vx = self.target.vel[0] + (unit_channel(base, 1, 4) * 2.0 - 1.0) * 28.0;
            let vy = self.target.vel[1] + (unit_channel(base, 1, 5) * 2.0 - 1.0) * 28.0;
            let vz = (unit_channel(base, 1, 6) * 2.0 - 1.0) * 8.0;
            let rcs = 0.35 + 0.5 * unit_channel(base, 1, 7);
            self.decoys.push(Decoy {
                id,
                pos: [
                    self.target.pos[0] + ox,
                    self.target.pos[1] + oy,
                    (self.target.pos[2] + oz).max(
                        self.terrain
                            .height_at(self.target.pos[0] + ox, self.target.pos[1] + oy),
                    ),
                ],
                vel: [vx, vy, vz],
                rcs,
                age: 0.0,
            });
        }
    }

    pub fn gps_valid(&self, time: f64, missile_pos: Vec3) -> bool {
        if let Some(blackout) = self.sensor.gps_blackout_range_m {
            if distance(missile_pos, self.target.pos) < blackout {
                return false;
            }
        }
        if self.sensor.gps_dropouts {
            // Deterministic intermittent dropouts: 3 seconds out of every 12.
            let slot = time.rem_euclid(12.0);
            if (4.0..6.0).contains(&slot) || (9.0..10.0).contains(&slot) {
                return false;
            }
        }
        true
    }

    pub fn sensor_snapshot(&self, state: &PhysicsState) -> SensorSnapshot {
        let tick = state.tick + 1;
        let seed = self.seed;
        let gps_valid = self.gps_valid(state.time, state.pos);
        let n = self.sensor.gps_noise_m;
        let gps_pos = [
            state.pos[0] + n * gaussian(seed, tick, 1),
            state.pos[1] + n * gaussian(seed, tick, 2),
            state.pos[2] + n * gaussian(seed, tick, 3),
        ];
        let an = self.sensor.imu_accel_noise_m_s2;
        let imu_accel = [
            state.last_specific_force[0] + an * gaussian(seed, tick, 4),
            state.last_specific_force[1] + an * gaussian(seed, tick, 5),
            state.last_specific_force[2] + an * gaussian(seed, tick, 6),
        ];
        let gn = self.sensor.gyro_noise_rad_s;
        let imu_gyro = [
            state.angular_vel[0] + gn * gaussian(seed, tick, 7),
            state.angular_vel[1] + gn * gaussian(seed, tick, 8),
            state.angular_vel[2] + gn * gaussian(seed, tick, 9),
        ];
        SensorSnapshot {
            gps_pos,
            imu_accel,
            imu_gyro,
            gps_valid,
        }
    }
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_seed_produces_identical_mission() {
        for tier in [Tier::Easy, Tier::Intermediate, Tier::Hard, Tier::Custom] {
            let a = Mission::generate(tier, 8492);
            let b = Mission::generate(tier, 8492);
            assert_eq!(a.target.initial_pos, b.target.initial_pos);
            assert_eq!(a.wind.base, b.wind.base);
            assert_eq!(a.target_axis, b.target_axis);
            assert_eq!(
                a.terrain.height_at(1234.5, 678.9),
                b.terrain.height_at(1234.5, 678.9)
            );
        }
    }

    #[test]
    fn different_seed_changes_mission() {
        let a = Mission::generate(Tier::Easy, 1);
        let b = Mission::generate(Tier::Easy, 2);
        assert_ne!(a.target.initial_pos, b.target.initial_pos);
    }

    #[test]
    fn tier_ranges_and_environment_match_spec() {
        let easy = Mission::generate(Tier::Easy, 7);
        let r = easy.initial_target_range_m;
        assert!((30_000.0..=60_000.0).contains(&r));

        let mut saw_crosswind = false;
        for seed in 0..20 {
            let mid = Mission::generate(Tier::Intermediate, seed);
            let speed = (mid.wind.base[0].powi(2) + mid.wind.base[1].powi(2)).sqrt();
            if (10.0..=25.0).contains(&speed) {
                saw_crosswind = true;
            }
            assert!((15.0..=35.0).contains(&mid.target.speed_m_s));
        }
        assert!(saw_crosswind);

        let hard = Mission::generate(Tier::Hard, 99);
        assert!(hard.is_hard_rules());
        assert_eq!(hard.popup_range_m, HARD_POPUP_RANGE_M);
        let h = hard.terrain.height_at(1000.0, 1000.0);
        assert!((0.0..=300.0).contains(&h));
    }

    #[test]
    fn hard_target_deploys_chaff_and_evades_near_target() {
        let mut m = Mission::generate_with_range(Tier::Hard, 5, Some(40_000.0));
        let axis = m.target_axis;
        let near = [
            m.target.pos[0] - axis[0] * 11_000.0,
            m.target.pos[1] - axis[1] * 11_000.0,
            100.0,
        ];
        m.update(near, 10.0, 0.01);
        assert!(m.target.evasive_triggered);
        let closer = [
            m.target.pos[0] - axis[0] * 9_000.0,
            m.target.pos[1] - axis[1] * 9_000.0,
            100.0,
        ];
        m.update(closer, 10.01, 0.01);
        assert!(m.target.chaff_deployed);
        assert_eq!(m.decoys.len(), 5);
        assert!(m.target.rcs > m.decoys.iter().map(|d| d.rcs).fold(0.0, f64::max));
    }

    #[test]
    fn sensor_snapshot_is_deterministic_and_noisy_only_above_easy() {
        let mut state = crate::physics::initial_state([0.0, 0.0, 100.0], 0.0);
        state.tick = 12;
        state.time = 0.12;
        let easy = Mission::generate(Tier::Easy, 3);
        let s = easy.sensor_snapshot(&state);
        assert_eq!(s.gps_pos, state.pos);
        let mid = Mission::generate(Tier::Intermediate, 3);
        let a = mid.sensor_snapshot(&state);
        let b = mid.sensor_snapshot(&state);
        assert_eq!(a.gps_pos, b.gps_pos);
        assert_ne!(a.gps_pos, state.pos);
        assert!(
            (15.0..=35.0).contains(&(mid.wind.base[0].powi(2) + mid.wind.base[1].powi(2)).sqrt())
        );
    }
}
