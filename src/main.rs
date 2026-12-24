//! `missile-sim` binary: CLI argument parsing, headless runner, and the
//! interactive ratatui event loop.

use std::io::IsTerminal;
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use missile_sim::config::Config;
use missile_sim::model::{FlightStatus, Tier};
use missile_sim::sim::{LogKind, Simulation};
use missile_sim::tui::{self, UiState};
use ratatui::crossterm::event::{self, Event, KeyCode, KeyEventKind, KeyModifiers};

const HELP: &str = "\
missile-sim — tactical supersonic missile avionics & flight simulator

USAGE:
    missile-sim [OPTIONS]

OPTIONS:
    --config <PATH>   Load loadout.toml from PATH (default: ./loadout.toml)
    --tier <TIER>     EASY | INTERMEDIATE | HARD | CUSTOM
    --seed <N>        Deterministic mission seed
    --range <METERS>  Override target range (useful for tests)
    --stock           Force built-in stock modules for every tier
    --headless        Run at full speed without the TUI and print debrief
    -h, --help        Show this help
    -V, --version     Show version

KEYBINDINGS (TUI):
    Space  Launch / Abort missile
    R      Re-roll mission seed (reloads modules on next launch)
    Tab    Cycle difficulty tier
    1      Cycle telemetry detail (compact / detailed / debug)
    2      Pause / resume
    3 / 4  Replay scrub backward / forward (10 ticks)
    Q      Quit cleanly (terminates all child module processes)
";

#[derive(Debug, Default)]
struct Cli {
    config: Option<PathBuf>,
    tier: Option<Tier>,
    seed: Option<u64>,
    range: Option<f64>,
    force_stock: bool,
    headless: bool,
}

enum ParseOutcome {
    Run(Cli),
    Help,
    Version,
}

fn parse_args() -> Result<ParseOutcome, String> {
    let mut cli = Cli::default();
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let (flag, inline) = match arg.split_once('=') {
            Some((f, v)) => (f, Some(v.to_string())),
            None => (arg.as_str(), None),
        };
        let mut take_value = |name: &str| -> Result<String, String> {
            if let Some(v) = inline.clone() {
                Ok(v)
            } else {
                args.next()
                    .ok_or_else(|| format!("missing value for {name}"))
            }
        };
        match flag {
            "-h" | "--help" => return Ok(ParseOutcome::Help),
            "-V" | "--version" => return Ok(ParseOutcome::Version),
            "--headless" => cli.headless = true,
            "--stock" => cli.force_stock = true,
            "--config" => cli.config = Some(PathBuf::from(take_value("--config")?)),
            "--tier" => {
                let value = take_value("--tier")?;
                cli.tier = Some(Tier::parse(&value).ok_or_else(|| {
                    format!("unknown tier '{value}' (expected EASY, INTERMEDIATE, HARD, CUSTOM)")
                })?);
            }
            "--seed" => {
                let value = take_value("--seed")?;
                cli.seed = Some(
                    value
                        .parse::<u64>()
                        .map_err(|_| format!("invalid seed '{value}'"))?,
                );
            }
            "--range" => {
                let value = take_value("--range")?;
                let range = value
                    .parse::<f64>()
                    .map_err(|_| format!("invalid range '{value}'"))?;
                if !range.is_finite() || !(5_000.0..=90_000.0).contains(&range) {
                    return Err("--range must be between 5000 and 90000 metres".to_string());
                }
                cli.range = Some(range);
            }
            other => return Err(format!("unknown option '{other}' (try --help)")),
        }
    }
    Ok(ParseOutcome::Run(cli))
}

fn build_simulation(cli: &Cli) -> Result<Simulation, String> {
    let config = Config::load(cli.config.as_deref(), cli.config.is_some())?;
    let tier = cli.tier.unwrap_or(config.mission_tier);
    let seed = cli.seed.unwrap_or(config.mission_seed);
    match cli.range {
        Some(range) => Simulation::new_with_range(config, tier, seed, cli.force_stock, range),
        None => Simulation::new(config, tier, seed, cli.force_stock),
    }
}

fn run_headless(mut sim: Simulation) -> i32 {
    sim.launch();
    if sim.status == FlightStatus::Ready {
        for entry in &sim.logs {
            println!("{:>6.2} {:?} {}", entry.time, entry.kind, entry.text);
        }
        eprintln!(
            "preflight failed: {}",
            sim.logs
                .back()
                .map(|l| l.text.as_str())
                .unwrap_or("unknown error")
        );
        return 2;
    }
    while sim.status == FlightStatus::Flying {
        sim.step_tick();
    }
    for entry in &sim.logs {
        println!("{:>6.2} {:?} {}", entry.time, entry.kind, entry.text);
    }
    if let Some(score) = &sim.score {
        println!();
        println!("{}", score.summary_line());
        for criterion in &score.criteria {
            println!(
                "[{}] {:<20} {}",
                if criterion.passed { "OK" } else { "FAIL" },
                criterion.name,
                criterion.detail
            );
        }
        println!(
            "METRICS miss={:.3}m impact_mach={:.3} peak_mach={:.3} peak_g={:.2} peak_skin_temp={:.1}C fuel_remaining={:.1}% avg_latency={:.1}us ticks={}",
            score.miss_distance_m,
            score.impact_mach,
            score.peak_mach,
            score.peak_g,
            score.peak_skin_temp_c,
            score.fuel_remaining_pct,
            score.avg_latency_us,
            score.ticks
        );
        if score.passed {
            0
        } else {
            1
        }
    } else {
        eprintln!("flight ended without a scorecard");
        3
    }
}

fn derive_seed(old: u64) -> u64 {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    old.rotate_left(17) ^ nanos ^ 0x9E37_79B9_7F4A_7C15
}

fn handle_key(
    code: KeyCode,
    modifiers: KeyModifiers,
    sim: &mut Simulation,
    ui: &mut UiState,
) -> bool {
    if modifiers.contains(KeyModifiers::CONTROL)
        && matches!(code, KeyCode::Char('c') | KeyCode::Char('C'))
    {
        return false;
    }
    match code {
        KeyCode::Char('q') | KeyCode::Char('Q') => return false,
        KeyCode::Char(' ') => {
            if sim.status == FlightStatus::Flying {
                sim.abort();
            } else {
                sim.launch();
                ui.reset_transport();
            }
        }
        KeyCode::Char('r') | KeyCode::Char('R') => {
            let next_seed = derive_seed(sim.seed);
            let override_range = sim.target_range_override;
            if let Err(err) = sim.reconfigure(sim.tier, next_seed, override_range) {
                sim.push_log(LogKind::Fault, format!("RELOAD FAILED · {err}"));
            } else {
                ui.reset_transport();
            }
        }
        KeyCode::Tab => {
            let next = sim.tier.next();
            let override_range = sim.target_range_override;
            if let Err(err) = sim.reconfigure(next, sim.seed, override_range) {
                sim.push_log(
                    LogKind::Fault,
                    format!("TIER {} UNAVAILABLE · {err}", next.as_str()),
                );
            } else {
                ui.reset_transport();
            }
        }
        KeyCode::Char('1') => ui.cycle_detail(),
        KeyCode::Char('2') => ui.toggle_pause(),
        KeyCode::Char('3') => ui.scrub_back(sim),
        KeyCode::Char('4') => ui.scrub_forward(sim),
        _ => {}
    }
    true
}

fn run_tui(mut sim: Simulation) -> Result<(), String> {
    let mut terminal =
        ratatui::try_init().map_err(|e| format!("failed to initialize terminal: {e}"))?;
    let mut ui = UiState::default();
    let tick_dt = Duration::from_millis(10);
    let frame_dt = Duration::from_millis(33);
    let mut next_tick = Instant::now();
    let mut next_draw = Instant::now();
    let result = (|| -> Result<(), String> {
        loop {
            let now = Instant::now();
            let replaying = ui.paused || ui.replay_index.is_some();
            if sim.status == FlightStatus::Flying && !replaying {
                let mut steps = 0;
                while now >= next_tick && steps < 8 && sim.status == FlightStatus::Flying {
                    sim.step_tick();
                    next_tick += tick_dt;
                    steps += 1;
                }
                if now > next_tick + Duration::from_millis(250) {
                    next_tick = now;
                }
            } else {
                next_tick = now;
            }

            if now >= next_draw {
                terminal
                    .draw(|frame| tui::render(frame, &sim, &ui))
                    .map_err(|e| format!("terminal draw failed: {e}"))?;
                next_draw = Instant::now() + frame_dt;
            }

            let now = Instant::now();
            let mut timeout = next_draw.saturating_duration_since(now);
            if sim.status == FlightStatus::Flying && !replaying {
                timeout = timeout.min(next_tick.saturating_duration_since(now));
            }
            if event::poll(timeout).map_err(|e| format!("event poll failed: {e}"))? {
                let mut quit = false;
                loop {
                    match event::read().map_err(|e| format!("event read failed: {e}"))? {
                        Event::Key(key) if key.kind == KeyEventKind::Press => {
                            if !handle_key(key.code, key.modifiers, &mut sim, &mut ui) {
                                quit = true;
                                break;
                            }
                            next_draw = Instant::now();
                        }
                        Event::Resize(_, _) => {
                            next_draw = Instant::now();
                        }
                        _ => {}
                    }
                    if !event::poll(Duration::ZERO)
                        .map_err(|e| format!("event poll failed: {e}"))?
                    {
                        break;
                    }
                }
                if quit {
                    break;
                }
            }
        }
        Ok(())
    })();
    let _ = ratatui::try_restore();
    result
}

fn main() {
    let outcome = match parse_args() {
        Ok(outcome) => outcome,
        Err(err) => {
            eprintln!("error: {err}");
            std::process::exit(64);
        }
    };
    let cli = match outcome {
        ParseOutcome::Help => {
            print!("{HELP}");
            return;
        }
        ParseOutcome::Version => {
            println!("missile-sim {}", env!("CARGO_PKG_VERSION"));
            return;
        }
        ParseOutcome::Run(cli) => cli,
    };

    let sim = match build_simulation(&cli) {
        Ok(sim) => sim,
        Err(err) => {
            eprintln!("error: {err}");
            std::process::exit(2);
        }
    };

    if cli.headless {
        std::process::exit(run_headless(sim));
    }
    if !std::io::stdin().is_terminal() || !std::io::stdout().is_terminal() {
        eprintln!("error: interactive TUI requires a terminal (use --headless for scripts)");
        std::process::exit(2);
    }
    if let Err(err) = run_tui(sim) {
        eprintln!("error: {err}");
        std::process::exit(1);
    }
}
