use std::fs;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use missile_sim::bus::ModuleStatus;
use missile_sim::config::Config;
use missile_sim::model::{FlightStatus, Phase, Slot, Tier};
use missile_sim::sim::{LogKind, Simulation};
use missile_sim::tui::{self, UiState};
use ratatui::backend::TestBackend;
use ratatui::Terminal;

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(name: &str) -> Self {
        let mut path = std::env::temp_dir();
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        path.push(format!(
            "missile-sim-{name}-{}-{}-{}",
            std::process::id(),
            COUNTER.fetch_add(1, Ordering::Relaxed),
            nanos
        ));
        fs::create_dir_all(&path).unwrap();
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn write(&self, name: &str, content: &str) -> PathBuf {
        let path = self.path.join(name);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).unwrap();
        }
        fs::write(&path, content).unwrap();
        path
    }

    fn write_executable(&self, name: &str, content: &str) -> PathBuf {
        let path = self.write(name, content);
        fs::set_permissions(&path, fs::Permissions::from_mode(0o755)).unwrap();
        path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn script(body: &str) -> String {
    format!("#!/bin/sh\n{body}")
}

fn config_with_slot(dir: &Path, tier: Tier, slot: &str, value: &str) -> Config {
    let text = format!(
        "[mission]\ntier = \"{}\"\nseed = 8492\n\n[loadout]\n{slot} = {value}\n",
        tier.as_str()
    );
    Config::from_toml_str(&text, dir).unwrap()
}

fn screen_text(terminal: &Terminal<TestBackend>) -> String {
    let buffer = terminal.backend().buffer();
    let width = buffer.area.width as usize;
    let mut out = String::new();
    for (i, cell) in buffer.content().iter().enumerate() {
        if i > 0 && i % width == 0 {
            out.push('\n');
        }
        out.push_str(cell.symbol());
    }
    out
}

#[test]
fn contract_violation_fails_flight_and_locks_fins() {
    let dir = TempDir::new("contract");
    dir.write_executable(
        "bad.sh",
        &script("while read line; do echo '{\"desired_pitch\":0.1}'; done\n"),
    );
    let cfg = config_with_slot(dir.path(), Tier::Easy, "guidance", "\"bad.sh\"");
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying);
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Finished);
    assert_eq!(sim.state.phase, Phase::Failed);
    assert_eq!(sim.state.fins, [0.0; 3]);
    let reason = sim.state.failure_reason.clone().unwrap_or_default();
    assert!(reason.contains("CONTRACT_VIOLATION"), "{reason}");
    assert!(sim
        .logs
        .iter()
        .any(|l| l.kind == LogKind::Fault && l.text.contains("CONTRACT_VIOLATION")));
    let guidance = &sim.bus.modules[sim.bus.index_of(Slot::Guidance).unwrap()];
    assert_eq!(guidance.status, ModuleStatus::Fault);
    assert!(guidance
        .last_error
        .as_deref()
        .unwrap_or("")
        .contains("contract"));
    assert!(!sim.score.as_ref().unwrap().passed);
}

#[test]
fn out_of_range_control_surface_is_a_contract_violation() {
    let dir = TempDir::new("range");
    // A syntactically valid autopilot response whose fin deflection is out of
    // the strict [-1.0, 1.0] contract range.
    dir.write_executable(
        "bad_ap.sh",
        &script("while read line; do echo '{\"fin_pitch\":1.2,\"fin_yaw\":0.0,\"fin_roll\":0.0}'; done\n"),
    );
    let cfg = config_with_slot(dir.path(), Tier::Easy, "autopilot", "\"bad_ap.sh\"");
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Finished);
    let reason = sim.state.failure_reason.clone().unwrap_or_default();
    assert!(reason.contains("CONTRACT_VIOLATION"), "{reason}");
    assert!(reason.contains("out of range"), "{reason}");
}

#[test]
fn oversized_output_line_is_a_contract_violation() {
    let dir = TempDir::new("oversize");
    dir.write_executable(
        "huge.sh",
        &script("while read line; do yes a | head -c 140000 | tr -d '\\n'; echo; done\n"),
    );
    let cfg = config_with_slot(dir.path(), Tier::Easy, "guidance", "\"huge.sh\"");
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Finished);
    let reason = sim.state.failure_reason.clone().unwrap_or_default();
    assert!(reason.contains("CONTRACT_VIOLATION"), "{reason}");
    assert!(reason.contains("exceeds"), "{reason}");
}

#[test]
fn watchdog_timeout_enforced_after_startup_grace() {
    let dir = TempDir::new("timeout");
    dir.write_executable(
        "slow.sh",
        &script(
            "n=0\nwhile read line; do\n  n=$((n+1))\n  sleep 0.05\n  echo '{\"desired_pitch\":0.0,\"desired_yaw\":0.0}'\ndone\n",
        ),
    );
    let cfg = config_with_slot(dir.path(), Tier::Easy, "guidance", "\"slow.sh\"");
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying);
    // First tick is allowed the startup grace period.
    sim.step_tick();
    assert_eq!(
        sim.status,
        FlightStatus::Flying,
        "first tick should pass grace"
    );
    assert_eq!(sim.state.tick, 1);
    // Subsequence calls are bounded by the strict 5 ms watchdog.
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Finished);
    assert_eq!(sim.state.phase, Phase::Failed);
    let reason = sim.state.failure_reason.clone().unwrap_or_default();
    assert!(reason.contains("WATCHDOG_TIMEOUT"), "{reason}");
    assert!(sim
        .logs
        .iter()
        .any(|l| l.kind == LogKind::Fault && l.text.contains("WATCHDOG_TIMEOUT")));
    let guidance = &sim.bus.modules[sim.bus.index_of(Slot::Guidance).unwrap()];
    assert_eq!(guidance.status, ModuleStatus::Timeout);
    assert_eq!(guidance.status.badge(), "[TIMEOUT]");
}

#[test]
fn process_crash_captures_stderr_into_fault_log() {
    let dir = TempDir::new("crash");
    dir.write_executable(
        "crash.sh",
        &script(
            "read line1\necho '{\"desired_pitch\":0.0,\"desired_yaw\":0.0}'\nread line2\necho 'segfault simulated in guidance' >&2\nexit 7\n",
        ),
    );
    let cfg = config_with_slot(dir.path(), Tier::Easy, "guidance", "\"crash.sh\"");
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Flying, "first response is valid");
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Finished);
    assert_eq!(sim.state.phase, Phase::Failed);
    let reason = sim.state.failure_reason.clone().unwrap_or_default();
    assert!(reason.contains("PROCESS_CRASH"), "{reason}");
    assert!(
        reason.contains("segfault simulated in guidance"),
        "{reason}"
    );
    assert!(sim.logs.iter().any(|l| {
        l.kind == LogKind::Fault
            && l.text.contains("PROCESS_CRASH")
            && l.text.contains("segfault simulated in guidance")
    }));
    let guidance = &sim.bus.modules[sim.bus.index_of(Slot::Guidance).unwrap()];
    assert_eq!(guidance.status, ModuleStatus::Fault);
    assert!(guidance
        .stderr_tail
        .iter()
        .any(|line| line.contains("segfault simulated in guidance")));
}

fn pid_script(pidfile: &Path) -> String {
    script(&format!(
        "echo $$ > '{}'\nwhile read line; do echo '{{\"desired_pitch\":0.0,\"desired_yaw\":0.0}}'; done\n",
        pidfile.display()
    ))
}

fn wait_for_pid(pidfile: &Path) -> u32 {
    for _ in 0..200 {
        if let Ok(text) = fs::read_to_string(pidfile) {
            if let Ok(pid) = text.trim().parse::<u32>() {
                return pid;
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
    panic!("module did not write pidfile {}", pidfile.display());
}

fn pid_alive(pid: u32) -> bool {
    Path::new("/proc").join(pid.to_string()).exists()
}

#[test]
fn abort_and_drop_clean_up_child_processes() {
    let dir = TempDir::new("cleanup");
    let pidfile = dir.path().join("abort.pid");
    dir.write_executable("abort.sh", &pid_script(&pidfile));
    let cfg = config_with_slot(dir.path(), Tier::Easy, "guidance", "\"abort.sh\"");
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    let pid = wait_for_pid(&pidfile);
    assert!(pid_alive(pid));
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Flying);
    sim.abort();
    assert_eq!(sim.status, FlightStatus::Finished);
    assert!(!pid_alive(pid), "child {pid} survived abort");

    let drop_pidfile = dir.path().join("drop.pid");
    dir.write_executable("drop.sh", &pid_script(&drop_pidfile));
    let cfg = config_with_slot(dir.path(), Tier::Easy, "guidance", "\"drop.sh\"");
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    let drop_pid = wait_for_pid(&drop_pidfile);
    assert!(pid_alive(drop_pid));
    sim.step_tick();
    drop(sim);
    assert!(
        !pid_alive(drop_pid),
        "child {drop_pid} survived Simulation drop"
    );
}

#[test]
fn build_hook_failure_reports_compiler_stderr_in_logs_and_tui() {
    let dir = TempDir::new("build_fail");
    fs::create_dir_all(dir.path().join("compiled")).unwrap();
    let toml = r#"
[mission]
tier = "EASY"
seed = 8492

[loadout]
guidance = { path = "compiled/guidance_bin", build_cmd = "echo synthetic_compile_error_xyz >&2; exit 3" }
"#;
    let cfg = Config::from_toml_str(toml, dir.path()).unwrap();
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    assert_eq!(
        sim.status,
        FlightStatus::Ready,
        "build failure blocks launch"
    );
    let fault_log = sim
        .logs
        .iter()
        .find(|l| l.kind == LogKind::Fault)
        .expect("fault log");
    assert!(
        fault_log.text.contains("build failed"),
        "{}",
        fault_log.text
    );
    assert!(
        fault_log.text.contains("synthetic_compile_error_xyz"),
        "{}",
        fault_log.text
    );
    let guidance = &sim.bus.modules[sim.bus.index_of(Slot::Guidance).unwrap()];
    assert_eq!(guidance.status, ModuleStatus::Fault);
    assert!(guidance
        .last_error
        .as_deref()
        .unwrap_or("")
        .contains("synthetic_compile_error_xyz"));
    assert!(!guidance.stderr_tail.is_empty());
    assert!(guidance
        .stderr_tail
        .iter()
        .any(|line| line.contains("synthetic_compile_error_xyz")));

    let mut terminal = Terminal::new(TestBackend::new(140, 44)).unwrap();
    let ui = UiState::default();
    terminal.draw(|f| tui::render(f, &sim, &ui)).unwrap();
    let screen = screen_text(&terminal);
    assert!(
        screen.contains("synthetic_compile_error_xyz"),
        "compiler stderr missing from TUI: {screen}"
    );
    assert!(screen.contains("FAULT") || screen.contains("PREFLIGHT_ERROR"));
}

fn generated_guidance_script() -> &'static str {
    "#!/bin/sh\ncat > guidance_bin <<'MOD'\n#!/bin/sh\nwhile read line; do echo '{\"desired_pitch\":0.0,\"desired_yaw\":0.0}'; done\nMOD\nchmod +x guidance_bin\n"
}

#[test]
fn explicit_build_command_generates_missing_module_binary() {
    let dir = TempDir::new("build_ok");
    let generated = dir.path().join("generated");
    fs::create_dir_all(&generated).unwrap();
    fs::write(
        generated.join("make_guidance.sh"),
        generated_guidance_script(),
    )
    .unwrap();
    let toml = r#"
[mission]
tier = "EASY"
seed = 8492

[loadout]
guidance = { path = "generated/guidance_bin", build_cmd = "sh make_guidance.sh" }
"#;
    let cfg = Config::from_toml_str(toml, dir.path()).unwrap();
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying, "logs: {:?}", sim.logs);
    assert!(generated.join("guidance_bin").exists());
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Flying);
    let guidance = &sim.bus.modules[sim.bus.index_of(Slot::Guidance).unwrap()];
    assert_eq!(guidance.status, ModuleStatus::Ok);
    sim.abort();
}

#[test]
fn implicit_dot_build_script_runs_before_spawn() {
    let dir = TempDir::new("build_implicit");
    let generated = dir.path().join("implicit");
    fs::create_dir_all(&generated).unwrap();
    fs::write(
        generated.join("guidance_bin.build"),
        generated_guidance_script(),
    )
    .unwrap();
    fs::set_permissions(
        generated.join("guidance_bin.build"),
        fs::Permissions::from_mode(0o755),
    )
    .unwrap();
    let cfg = config_with_slot(
        dir.path(),
        Tier::Easy,
        "guidance",
        "\"implicit/guidance_bin\"",
    );
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying, "logs: {:?}", sim.logs);
    assert!(generated.join("guidance_bin").exists());
    sim.step_tick();
    assert_eq!(sim.status, FlightStatus::Flying);
    assert_eq!(
        sim.bus.modules[sim.bus.index_of(Slot::Guidance).unwrap()].status,
        ModuleStatus::Ok
    );
    sim.abort();
}

fn python_available() -> bool {
    std::process::Command::new("python3")
        .arg("--version")
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

fn example(name: &str) -> String {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name)
        .display()
        .to_string()
}

#[test]
fn python_clock_example_syncs_on_custom_tier() {
    if !python_available() {
        eprintln!("python3 not available; skipping");
        return;
    }
    let dir = TempDir::new("clock");
    let toml = format!(
        r#"
[mission]
tier = "CUSTOM"
seed = 8492

[loadout]
clock = "{}"
nav = "stock"
ins_filter = "stock"
guidance = "stock"
autopilot = "stock"
propulsion = "stock"
seeker = "stock"
altimeter = "stock"
air_data = "stock"
"#,
        example("python/timer.py")
    );
    let cfg = Config::from_toml_str(&toml, dir.path()).unwrap();
    let mut sim = Simulation::new(cfg, Tier::Custom, 8492, false).unwrap();
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying, "logs: {:?}", sim.logs);
    for _ in 0..100 {
        sim.step_tick();
        if sim.status != FlightStatus::Flying {
            break;
        }
    }
    assert_eq!(sim.status, FlightStatus::Flying, "logs: {:?}", sim.logs);
    assert_eq!(sim.state.tick, 100);
    let clock = &sim.bus.modules[sim.bus.index_of(Slot::Clock).unwrap()];
    assert_eq!(clock.status, ModuleStatus::Ok);
    assert_eq!(clock.calls, 100);
    assert_eq!(
        clock.last_debug.as_ref().and_then(|d| d.get("clock")),
        Some(&serde_json::Value::String("sync".to_string()))
    );
}

#[test]
fn python_external_guidance_flies_and_hits() {
    if !python_available() {
        eprintln!("python3 not available; skipping");
        return;
    }
    let dir = TempDir::new("python_guidance");
    let toml = format!(
        r#"
[mission]
tier = "EASY"
seed = 8492

[loadout]
guidance = "{}"
"#,
        example("python/guidance.py")
    );
    let cfg = Config::from_toml_str(&toml, dir.path()).unwrap();
    let mut sim = Simulation::new(cfg, Tier::Easy, 8492, false).unwrap();
    sim.launch();
    assert_eq!(sim.status, FlightStatus::Flying, "logs: {:?}", sim.logs);
    for _ in 0..8_000 {
        sim.step_tick();
        if sim.status != FlightStatus::Flying {
            break;
        }
    }
    assert_eq!(sim.status, FlightStatus::Finished, "logs: {:?}", sim.logs);
    let score = sim.score.as_ref().expect("scorecard");
    assert!(score.passed, "criteria: {:?}", score.criteria);
    assert!(score.miss_distance_m <= 5.0);
    assert!(score.impact_mach >= 2.5);
    let guidance = &sim.bus.modules[sim.bus.index_of(Slot::Guidance).unwrap()];
    assert_eq!(guidance.status, ModuleStatus::Ok);
    assert!(guidance.calls > 1_000);
    assert!(guidance.avg_latency_us() > 0.0);
    assert!(
        guidance.last_debug.is_some(),
        "debug JSON should be exposed"
    );
}
