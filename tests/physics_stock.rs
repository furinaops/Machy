use missile_sim::config::Config;
use missile_sim::model::{FlightStatus, Phase, Tier};
use missile_sim::sim::Simulation;

#[test]
fn stock_missile_easy_40km() {
    let config = Config::default();
    let mut sim = Simulation::new_with_range(config, Tier::Easy, 8492, true, 40_000.0).unwrap();
    assert_eq!(sim.mission.initial_target_range_m, 40_000.0);
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying);
    let mut jettison_tick = None;
    for _ in 0..18_000 {
        sim.step_tick();
        if jettison_tick.is_none() && sim.state.booster_jettisoned {
            jettison_tick = Some(sim.state.tick);
        }
        if sim.status != FlightStatus::Flying {
            break;
        }
    }

    assert!(jettison_tick.is_some(), "booster was never jettisoned");
    let jettison_mach = sim.state.jettison_mach.expect("jettison Mach recorded");
    assert!(
        jettison_mach >= 2.8,
        "booster should stage at Mach >= 2.8, was {jettison_mach:.2}"
    );
    assert!(sim.state.valid_jettison, "staging outside valid envelope");
    assert!(sim.state.ramjet_ignited, "ramjet did not ignite");
    assert!(!sim.state.ramjet_flameout, "ramjet flamed out");
    assert_eq!(sim.status, FlightStatus::Finished);
    assert_eq!(sim.state.phase, Phase::Impact);

    let score = sim.score.as_ref().expect("scorecard");
    assert!(score.passed, "score failed: {:?}", score.criteria);
    assert!(
        score.miss_distance_m <= 5.0,
        "miss {:.2} m",
        score.miss_distance_m
    );
    assert!(
        score.impact_mach >= 2.5,
        "impact Mach {:.2}",
        score.impact_mach
    );
    assert!(score.peak_mach >= 2.8);
    assert!(score.ramjet_ignited);
    assert!(score.fuel_remaining_pct > 0.0);
    assert!(sim.logs.iter().any(|l| l.text.contains("BOOSTER JETTISON")));
    assert!(sim.logs.iter().any(|l| l.text.contains("RAMJET ignition")));
    assert!(sim.logs.iter().any(|l| l.text.contains("DEBRIEF · PASS")));
}
