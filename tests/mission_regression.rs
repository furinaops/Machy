use missile_sim::config::Config;
use missile_sim::model::{FlightStatus, Tier};
use missile_sim::sim::Simulation;

fn fly(tier: Tier, seed: u64, force_stock: bool) -> Simulation {
    let mut sim = Simulation::new(Config::default(), tier, seed, force_stock).unwrap();
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying);
    for _ in 0..18_000 {
        sim.step_tick();
        if sim.status != FlightStatus::Flying {
            break;
        }
    }
    sim
}

#[test]
fn stock_missions_pass_across_seeded_samples() {
    let seeds = [8492u64, 8629, 8766, 8903, 9040];
    for tier in [Tier::Easy, Tier::Intermediate, Tier::Hard, Tier::Custom] {
        let limit = missile_sim::mission::scoring::Scorecard::cep_limit_for(tier);
        for seed in seeds {
            let sim = fly(tier, seed, true);
            let score = sim.score.as_ref().expect("scorecard");
            assert!(
                score.passed,
                "{} seed {} failed: {:?}",
                tier.as_str(),
                seed,
                score.criteria
            );
            assert!(
                score.miss_distance_m <= limit,
                "{} seed {} miss {:.2} > {:.1}",
                tier.as_str(),
                seed,
                score.miss_distance_m,
                limit
            );
            assert!(score.impact_mach >= 2.5);
            if tier != Tier::Easy {
                assert!(score.valid_jettison, "{} seed {}", tier.as_str(), seed);
                assert!(score.ramjet_ignited, "{} seed {}", tier.as_str(), seed);
                assert!(!score.ramjet_flameout, "{} seed {}", tier.as_str(), seed);
            }
            if matches!(tier, Tier::Hard | Tier::Custom) {
                assert!(!score.sea_skim_violation, "{} seed {}", tier.as_str(), seed);
                assert!(
                    score.peak_skin_temp_c < 650.0,
                    "{} seed {} peak skin {:.1}",
                    tier.as_str(),
                    seed,
                    score.peak_skin_temp_c
                );
            }
        }
    }
}

#[test]
fn identical_seed_is_bit_for_bit_deterministic() {
    for tier in [Tier::Intermediate, Tier::Hard] {
        let a = fly(tier, 8492, true);
        let b = fly(tier, 8492, true);
        assert_eq!(a.state.pos, b.state.pos);
        assert_eq!(a.state.vel, b.state.vel);
        assert_eq!(a.state.time, b.state.time);
        assert_eq!(
            a.score.as_ref().unwrap().miss_distance_m,
            b.score.as_ref().unwrap().miss_distance_m
        );
        assert_eq!(
            a.score.as_ref().unwrap().ticks,
            b.score.as_ref().unwrap().ticks
        );
        let logs_a: Vec<_> = a.logs.iter().map(|l| l.text.clone()).collect();
        let logs_b: Vec<_> = b.logs.iter().map(|l| l.text.clone()).collect();
        assert_eq!(logs_a, logs_b);
    }
}

#[test]
fn failed_tier_reconfiguration_keeps_previous_state() {
    let mut sim = Simulation::new(Config::default(), Tier::Easy, 8492, false).unwrap();
    let banner_before = sim.logs.front().unwrap().text.clone();
    let err = sim.reconfigure(Tier::Hard, 123, None).unwrap_err();
    assert!(
        err.contains("guidance") || err.contains("no module configured"),
        "{err}"
    );
    assert_eq!(sim.tier, Tier::Easy);
    assert_eq!(sim.seed, 8492);
    assert_eq!(sim.status, FlightStatus::Ready);
    assert_eq!(sim.logs.front().unwrap().text, banner_before);
}
