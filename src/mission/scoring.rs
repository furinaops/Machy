//! Pass/fail evaluation and debris-style debrief metrics.

use crate::mission::Mission;
use crate::model::{PhysicsState, Tier, HARD_ALTITUDE_LIMIT_M, HARD_SKIN_TEMP_LIMIT_C};

#[derive(Clone, Debug)]
pub struct Criterion {
    pub name: String,
    pub passed: bool,
    pub detail: String,
}

#[derive(Clone, Debug)]
pub struct Scorecard {
    pub tier: Tier,
    pub seed: u64,
    pub passed: bool,
    pub criteria: Vec<Criterion>,
    pub miss_distance_m: f64,
    pub impact_mach: f64,
    pub peak_mach: f64,
    pub peak_g: f64,
    pub peak_skin_temp_c: f64,
    pub fuel_remaining_pct: f64,
    pub flight_time_s: f64,
    pub ticks: u64,
    pub avg_latency_us: f64,
    pub failure_reason: Option<String>,
    pub valid_jettison: bool,
    pub ramjet_ignited: bool,
    pub ramjet_flameout: bool,
    pub sea_skim_violation: bool,
    pub max_agl_before_popup: f64,
}

impl Scorecard {
    pub fn cep_limit_for(tier: Tier) -> f64 {
        match tier {
            Tier::Easy => 5.0,
            Tier::Intermediate => 3.0,
            Tier::Hard | Tier::Custom => 2.0,
        }
    }

    pub fn summary_line(&self) -> String {
        let verdict = if self.passed { "PASS" } else { "FAIL" };
        format!(
            "{} · {} · seed {} · miss {:.1} m · Mach {:.2} · {:.1}s",
            verdict,
            self.tier.as_str(),
            self.seed,
            self.miss_distance_m,
            self.impact_mach,
            self.flight_time_s
        )
    }
}

pub fn evaluate(
    mission: &Mission,
    state: &PhysicsState,
    ticks: u64,
    avg_latency_us: f64,
) -> Scorecard {
    let tier = mission.tier;
    let cep_limit = Scorecard::cep_limit_for(tier);
    let mut criteria = Vec::new();

    let completed = state.phase == crate::model::Phase::Impact && state.failure_reason.is_none();
    criteria.push(Criterion {
        name: "IMPACT".to_string(),
        passed: completed,
        detail: match &state.failure_reason {
            Some(reason) => reason.clone(),
            None => state.phase.as_str().to_string(),
        },
    });

    let miss = state.miss_distance_m;
    let cep_ok = miss.is_finite() && miss <= cep_limit;
    criteria.push(Criterion {
        name: "CEP".to_string(),
        passed: cep_ok,
        detail: if miss.is_finite() {
            format!("{miss:.2} m (limit {cep_limit:.1} m)")
        } else {
            "no terminal approach".to_string()
        },
    });

    let impact_mach_ok = state.mach >= 2.5;
    criteria.push(Criterion {
        name: "IMPACT SPEED".to_string(),
        passed: impact_mach_ok,
        detail: format!("Mach {:.2} (need >= 2.50)", state.mach),
    });

    if matches!(tier, Tier::Intermediate | Tier::Hard | Tier::Custom) {
        criteria.push(Criterion {
            name: "BOOSTER JETTISON".to_string(),
            passed: state.valid_jettison,
            detail: if state.booster_jettisoned {
                format!(
                    "M {:.2} at {:.2}s{}",
                    state.jettison_mach.unwrap_or(0.0),
                    state.jettison_time.unwrap_or(0.0),
                    if state.valid_jettison {
                        ""
                    } else {
                        " (invalid staging)"
                    }
                )
            } else {
                "booster never jettisoned".to_string()
            },
        });
        criteria.push(Criterion {
            name: "NO FLAMEOUT".to_string(),
            passed: !state.ramjet_flameout,
            detail: if state.ramjet_flameout {
                "ramjet flameout".to_string()
            } else if state.ramjet_ignited {
                "ramjet nominal".to_string()
            } else {
                "ramjet never ignited".to_string()
            },
        });
    }

    if matches!(tier, Tier::Hard | Tier::Custom) {
        criteria.push(Criterion {
            name: format!("SEA-SKIM < {:.0} m", HARD_ALTITUDE_LIMIT_M),
            passed: !state.sea_skim_violation,
            detail: format!("max AGL before pop-up {:.1} m", state.max_agl_before_popup),
        });
        criteria.push(Criterion {
            name: format!("SKIN TEMP < {:.0} C", HARD_SKIN_TEMP_LIMIT_C),
            passed: state.peak_skin_temp_c < HARD_SKIN_TEMP_LIMIT_C,
            detail: format!("peak {:.0} C", state.peak_skin_temp_c),
        });
    }

    let passed = criteria.iter().all(|c| c.passed);

    Scorecard {
        tier,
        seed: mission.seed,
        passed,
        criteria,
        miss_distance_m: miss,
        impact_mach: state.mach,
        peak_mach: state.peak_mach,
        peak_g: state.peak_g,
        peak_skin_temp_c: state.peak_skin_temp_c,
        fuel_remaining_pct: state.fuel_fraction() * 100.0,
        flight_time_s: state.time,
        ticks,
        avg_latency_us,
        failure_reason: state.failure_reason.clone(),
        valid_jettison: state.valid_jettison,
        ramjet_ignited: state.ramjet_ignited,
        ramjet_flameout: state.ramjet_flameout,
        sea_skim_violation: state.sea_skim_violation,
        max_agl_before_popup: state.max_agl_before_popup,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Phase;

    #[test]
    fn miss_thresholds_match_tiers() {
        assert_eq!(Scorecard::cep_limit_for(Tier::Easy), 5.0);
        assert_eq!(Scorecard::cep_limit_for(Tier::Intermediate), 3.0);
        assert_eq!(Scorecard::cep_limit_for(Tier::Hard), 2.0);
    }

    #[test]
    fn failed_flight_produces_failed_scorecard() {
        let mission = Mission::generate(Tier::Easy, 1);
        let mut state = crate::physics::initial_state(mission.origin, 0.0);
        state.phase = Phase::Failed;
        state.failure_reason = Some("TEST FAILURE".to_string());
        state.miss_distance_m = 1.0;
        state.mach = 3.0;
        let score = evaluate(&mission, &state, 10, 20.0);
        assert!(!score.passed);
        assert_eq!(score.failure_reason.as_deref(), Some("TEST FAILURE"));
    }
}
