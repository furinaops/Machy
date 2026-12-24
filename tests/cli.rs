use std::process::Command;

fn binary() -> &'static str {
    env!("CARGO_BIN_EXE_missile-sim")
}

#[test]
fn help_and_version_exit_cleanly() {
    let help = Command::new(binary()).arg("--help").output().unwrap();
    assert!(help.status.success());
    let text = String::from_utf8_lossy(&help.stdout);
    assert!(text.contains("--headless"));
    assert!(text.contains("Space"));
    assert!(text.contains("Tab"));

    let version = Command::new(binary()).arg("--version").output().unwrap();
    assert!(version.status.success());
    assert!(String::from_utf8_lossy(&version.stdout).contains("missile-sim"));
}

#[test]
fn headless_easy_stock_run_prints_debrief_and_exits_zero() {
    let out = Command::new(binary())
        .args([
            "--headless",
            "--stock",
            "--config",
            "/dev/null",
            "--seed",
            "8492",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("PASS · EASY · seed 8492"), "{stdout}");
    assert!(stdout.contains("[OK] CEP"));
    assert!(stdout.contains("METRICS miss="));
    assert!(stdout.contains("avg_latency="));
}

#[test]
fn headless_hard_without_loadout_fails_preflight() {
    let out = Command::new(binary())
        .args(["--headless", "--config", "/dev/null", "--tier", "HARD"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("slot 'nav'"), "{stderr}");
    assert!(stderr.contains("HARD requires"), "{stderr}");
}
