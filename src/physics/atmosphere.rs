//! International Standard Atmosphere helpers.

pub const GAMMA: f64 = 1.4;
pub const R_AIR: f64 = 287.052_87;
pub const G0: f64 = 9.806_65;

#[derive(Clone, Copy, Debug)]
pub struct Atmosphere {
    pub density_kg_m3: f64,
    pub pressure_pa: f64,
    pub temperature_k: f64,
    pub speed_of_sound_m_s: f64,
}

impl Atmosphere {
    pub fn temperature_c(&self) -> f64 {
        self.temperature_k - 273.15
    }
}

/// ISA model from sea level up to 25 km. Altitudes outside that range are
/// clamped so a misbehaving flight cannot produce NaN atmosphere values.
pub fn atmosphere(altitude_m: f64) -> Atmosphere {
    let h = altitude_m.clamp(0.0, 25_000.0);
    let (temperature_k, pressure_pa) = if h <= 11_000.0 {
        let t = 288.15 - 0.0065 * h;
        let p = 101_325.0 * (t / 288.15).powf(5.255_88);
        (t, p)
    } else {
        let t = 216.65;
        let p = 22_632.1 * (-G0 * (h - 11_000.0) / (R_AIR * t)).exp();
        (t, p)
    };
    let density_kg_m3 = pressure_pa / (R_AIR * temperature_k);
    let speed_of_sound_m_s = (GAMMA * R_AIR * temperature_k).sqrt();
    Atmosphere {
        density_kg_m3,
        pressure_pa,
        temperature_k,
        speed_of_sound_m_s,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sea_level_matches_isa() {
        let a = atmosphere(0.0);
        assert!((a.temperature_k - 288.15).abs() < 1e-6);
        assert!((a.pressure_pa - 101_325.0).abs() < 1.0);
        assert!((a.density_kg_m3 - 1.225).abs() < 0.002);
        assert!((a.speed_of_sound_m_s - 340.29).abs() < 0.2);
    }

    #[test]
    fn tropopause_and_above_are_continuous() {
        let below = atmosphere(11_000.0 - 1e-3);
        let above = atmosphere(11_000.0 + 1e-3);
        assert!((below.temperature_k - above.temperature_k).abs() < 0.01);
        assert!((below.density_kg_m3 - above.density_kg_m3).abs() < 0.01);
        let high = atmosphere(20_000.0);
        assert!(high.density_kg_m3 < 0.15);
        assert!(high.density_kg_m3 > 0.05);
        assert!((atmosphere(-500.0).density_kg_m3 - 1.225).abs() < 0.002);
    }
}
