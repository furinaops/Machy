# SPEC.md — Tactical Supersonic Missile Avionics & Flight Simulator (TUI)

## 1. Project Overview
A native, single-binary **Terminal User Interface (TUI) tactical flight simulator and programming game** inspired by *TIS-100*, *Shenzhen I/O*, and *Kerbal Space Program*. 

Players write standalone software modules in **any programming language** (Python, C++, Rust, Go, JS, Lua, etc.) and point missile avionics slots to local file paths (e.g., `~/modules/clock/timer.py` or `~/build/guidance_cpp`). During flight, the simulator spawns each module as a child process and communicates over strict, static **JSON-over-`stdin`/`stdout` I/O contracts** at a fixed tick rate, rendering a monochrome phosphor-green tactical radar console in real time.

---

## 2. Tech Stack & Architecture
* **Host Language:** **Rust** (recommended for single-binary native distribution, sub-millisecond IPC precision, and zero runtime dependencies) OR **Go**.
* **TUI Library:** `ratatui` + `crossterm` (Rust) using Unicode Braille (`Canvas` widget) for sub-character high-resolution radar trajectories and terrain profiles.
* **Serialization:** `serde` + `serde_json` for line-delimited JSON (`NDJSON`) over `stdin`/`stdout`.
* **Config Parsing:** `toml` for `loadout.toml`.

### Directory Structure
```text
missile-sim/
├── Cargo.toml
├── SPEC.md
├── loadout.toml                 # Default player module path mapping
├── src/
│   ├── main.rs                  # CLI args, terminal setup, main event loop
│   ├── config.rs                # Parse loadout.toml & resolve ~/ file paths
│   ├── physics/
│   │   ├── mod.rs               # 3-DOF / 6-DOF point-mass & attitude integration (100 Hz)
│   │   ├── atmosphere.rs        # ISA air density, speed of sound, wind gusts
│   │   └── propulsion.rs        # Solid booster -> Jettison -> Ramjet thrust/fuel model
│   ├── bus/
│   │   ├── mod.rs               # Avionics bus orchestrator & tick scheduler
│   │   ├── runner.rs            # Child process spawner, interpreter resolver, pipe IPC
│   │   ├── schemas.rs           # Strict static I/O structs & runtime schema validation
│   │   └── stock.rs             # Built-in fallback modules for Easy/Intermediate tiers
│   ├── mission/
│   │   ├── mod.rs               # Seeded procedural mission generator
│   │   └── scoring.rs           # Pass/fail criteria, CEP accuracy, microsecond benchmarks
│   └── tui/
│       ├── mod.rs               # 4-pane military radar dashboard layout
│       ├── radar_widget.rs      # Top-down PPI radar scope (Braille curves + blinking target)
│       ├── terrain_widget.rs    # Side-view altitude & sea-skimming profile
│       └── telemetry_widget.rs  # Avionics bus health, tick latency, fault logs
└── examples/                    # "LeetCode-style" zero-boilerplate starter templates
    ├── python/
    │   ├── timer.py
    │   ├── nav.py
    │   ├── guidance.py
    │   └── autopilot.py
    ├── cpp/
    │   └── guidance.cpp
    └── rust/
        └── guidance.rs
```

---

## 3. Player Configuration (`loadout.toml`)
Players map each avionics slot to a local executable or script path. Unassigned slots on `EASY` or `INTERMEDIATE` tiers automatically fall back to built-in `stock` modules.

```toml
[mission]
tier = "EASY"          # EASY (3 modules), INTERMEDIATE (5), HARD (8), CUSTOM (11)
seed = 8492            # Random seed for target, wind, and terrain

[loadout]
# Format: slot_name = "path/to/file"
clock      = "~/modules/clock/timer.py"        # Input-less module
nav        = "~/modules/nav/kalman_filter"     # Compiled binary
guidance   = "~/modules/guidance/prop_nav.py"  # Interpreted script
autopilot  = "~/modules/control/pid_fins"      # Compiled binary
# propulsion = ""  <-- Empty slots use built-in stock modules on lower tiers
```

### Smart Execution Resolution (`src/bus/runner.rs`)
When launching a configured path:
1. Expand `~` to the user's home directory and verify the file exists.
2. Check extension / executable bit:
   * `.py` -> spawn `python3 -u <path>` (`-u` forces unbuffered `stdout`)
   * `.js` -> spawn `node <path>`
   * `.lua` -> spawn `lua <path>`
   * Executable bit set (`chmod +x`) or `.exe` -> execute `<path>` directly.
3. Optional pre-launch build hook: if `<path>.build` or a `build_cmd` is configured, run it before ignition and display compiler stderr in the TUI if compilation fails.

---

## 4. Strict Static I/O Contracts (NDJSON Protocol)
Communication happens via single-line JSON messages (`\n` terminated) at **100 Hz (`dt = 0.01s`)** with a strict **5.0 ms per-tick watchdog timeout**.

### Failure & Fault Rules
* **`CONTRACT_VIOLATION`**: Missing required field, wrong JSON type, `NaN`/`Infinity`, or out-of-range control value (e.g., `fin_deflection > 1.0`). Immediately locks fins and fails the flight.
* **`WATCHDOG_TIMEOUT`**: Module fails to flush a line within `5.0 ms` (including an input-less module blocking on `stdin`).
* **`PROCESS_CRASH`**: Child process exits non-zero (e.g., segfault or unhandled Python exception); capture `stderr` into the TUI fault log.
* **Optional Dynamic Debug Field**: Every output JSON may include an optional `"debug": { ... }` object. The physics engine ignores it, and the TUI renders its key-value pairs live.

### Module Schemas by Tier

#### A. Input-Less Module: `clock` (Custom / Hardcore Tier)
* **Input (`stdin`):** *None* (Simulator sends no data; module must emit ticks autonomously at simulation sync intervals or respond to a bare newline `\n` trigger).
* **Expected Output (`stdout`):**
  ```json
  { "tick": 142, "sim_time_s": 1.42 }
  ```

#### B. Easy Tier Core Modules (3 Modules)
1. **`nav` (Navigation State)**
   * **Input:** `{"gps_pos": [x, y, z], "imu_accel": [ax, ay, az], "imu_gyro": [p, q, r], "gps_valid": true}`
   * **Expected Output:** `{"pos": [x, y, z], "vel": [vx, vy, vz], "attitude": [roll, pitch, yaw]}`
2. **`guidance` (Target Intercept Law)**
   * **Input:** `{"pos": [x, y, z], "vel": [vx, vy, vz], "target_pos": [tx, ty, tz], "target_vel": [tvx, tvy, tvz]}`
   * **Expected Output:** `{"desired_pitch": 0.12, "desired_yaw": -0.04}` *(radians)*
3. **`autopilot` (Fin Control Surfaces)**
   * **Input:** `{"desired_pitch": 0.12, "desired_yaw": -0.04, "attitude": [roll, pitch, yaw], "angular_vel": [p, q, r], "mach": 3.1}`
   * **Expected Output:** `{"fin_pitch": 0.35, "fin_yaw": -0.10, "fin_roll": 0.0}` *(clamped strictly to `[-1.0, 1.0]`)*

#### C. Intermediate Tier Additions (+2 Modules = 5 Total)
4. **`ins_filter` (Noisy Sensor Fusion):** Replaces clean `nav`; receives Gaussian noise + GPS dropouts and outputs filtered state.
5. **`propulsion` (Booster Staging & Ramjet Control):**
   * **Input:** `{"mach": 2.9, "altitude": 450.0, "booster_fuel": 0.0, "ramjet_fuel": 85.4, "air_density": 1.18}`
   * **Expected Output:** `{"jettison_booster": true, "ignite_ramjet": true, "throttle": 0.85}`

#### D. Hard Tier Additions (+3 Modules = 8 Total)
6. **`seeker` (Terminal Radar/IR Gimbal & Chaff Rejection):** Receives list of radar returns (true target + decoys) -> outputs locked `target_pos` & `target_vel`.
7. **`altimeter` (Terrain Following / Sea-Skimming):** Receives downward radar distance + forward terrain slope -> outputs `altitude_bias_cmd`.
8. **`air_data` (Thermal & Structural Limiter):** Receives dynamic pressure `Q` and hull skin temp `C` -> outputs `max_g_limit` and `max_throttle_cap`.

---

## 5. Physics & Flight Simulation Model (`src/physics/`)
* **Coordinate System:** ENU (East-North-Up) in meters (`x` = East, `y` = North, `z` = Altitude).
* **Flight Phases:**
  1. **Boost Phase (`0` to `~4s`):** High solid-rocket thrust (`~45 kN`), rapid mass loss, accelerates missile from `0` to `Mach 2.8+`.
  2. **Separation Event:** Triggered by `jettison_booster == true`. Drops empty booster mass (`~120 kg`) and unblocks ramjet intake.
  3. **Ramjet Cruise Phase:** Thrust scales with air density $\rho$, Mach number ($M \in [2.5, 4.5]$), and `throttle`. If $M < 2.2$ or altitude $> 22,000\text{ m}$, ramjet suffers **Flameout**.
* **Aerodynamics:**
  * Supersonic wave drag spike around $M = 1.0$ (Prandtl-Glauert / empirical $C_d(M)$ lookup curve).
  * Control authority scales with dynamic pressure $q = \frac{1}{2}\rho v^2$ (high speed = sensitive fins; over-deflecting at $M > 3.5$ triggers structural failure if $G > 22$).

---

## 6. Procedural Mission Generator & Objectives (`src/mission/`)
Every run uses a deterministic PRNG seeded by `seed`:
* **EASY:** Stationary or slow-moving naval/ground target (`30–60 km` away). Pass: Impact `< 5.0m` CEP at `>= Mach 2.5`.
* **INTERMEDIATE:** Moving target (`15–35 m/s`), crosswinds (`10–25 m/s`), noisy IMU + intermittent GPS. Pass: Impact `< 3.0m` CEP, valid booster jettison, no ramjet flameout.
* **HARD:** Procedural terrain ridges / ocean waves, GPS blackout within `10 km` of target, target deploys chaff decoys + executes `6G` evasive maneuver at `< 12 km`. Pass: Impact `< 2.0m` CEP, sea-skimming `< 35m` altitude until pop-up, skin temp `< 650°C`.

---

## 7. Radar TUI Design (`src/tui/`)
* **Color Palette:** Monochrome phosphor green (`#33FF33` primary, `#116611` grid lines, `#FFB000` amber warnings, `#FF3333` red bus/thermal faults) on pure black background.
* **4-Pane Layout:**
  1. **Top-Left (55% width, 60% height) — PPI Radar Scope:** Unicode Braille top-down map showing launch origin, curved missile trail, range rings (`10km`, `25km`, `50km`), and blinking target marker `⌖`.
  2. **Bottom-Left (55% width, 40% height) — Elevation / Terrain Profile:** Side-view Braille graph showing terrain height and missile altitude curve.
  3. **Top-Right (45% width, 45% height) — Avionics Bus & Module Status:** Table of active slots, file paths, status (`[OK]`, `[FAULT]`, `[TIMEOUT]`), and rolling average compute time in microseconds (`µs`).

4. Bottom-Right (45% width, 55% height) — Live Telemetry & Bus Log: Mach, Altitude, Dynamic Pressure, Skin Temp, Fuel %, plus scrolling event logs and player debug JSON output.
• Keybindings:
	• Space: Launch / Abort missile
	• R: Re-roll new random mission seed (or recompile & reload modules)
	• Tab: Cycle difficulty tier (EASY -> INTERMEDIATE -> HARD -> CUSTOM)
	• 1-4: Toggle telemetry detail / pause replay scrubbing
	• Q: Quit cleanly (terminates all child module processes)

8. Phased Implementation Plan for Coding Agent

Build and verify in strict order:
1. Step 1 (Core Physics + Stock Modules): Implement src/physics/ and src/bus/stock.rs. Write a unit test proving a stock missile launches, jettisons booster at Mach 2.8, cruises on ramjet, and hits a target 40 km away.
2. Step 2 (IPC Runner & Schema Validator): Implement src/bus/runner.rs and src/bus/schemas.rs with 5ms timeout enforcement, unbuffered Python/binary spawning, and examples/python/ starter files.
3. Step 3 (TUI Radar Console): Implement src/tui/ with ratatui Braille rendering, 4-pane layout, keybindings, and live telemetry updates.
4. Step 4 (Procedural Missions & Debrief Scorecard): Implement src/mission/ with seeded terrain, decoys, jamming zones, and end-of-flight LeetCode-style performance metrics (CEP accuracy, peak Mach, fuel remaining, avg µs/tick).

## 9. Radar Console Requirements
The PPI radar scope is implemented natively in `src/tui/radar_widget.rs` using `ratatui` Braille canvas rendering with an ASCII fallback:

1. **Rendering Layer:**
   * Provide `render_canvas`, `render_ascii`, `render_selection_panel`, `Marker::Braille` plotting, aspect-ratio correction (`settings.aspect`), concentric range rings, a rotating sweep line (`SWEEP_PERIOD_MS`), and a monochrome phosphor-green `RadarTheme`.
   * Plot points in direct Cartesian `(x, y)` kilometre coordinates from the simulation state (`Missile`, `Target`, `JettisonedBooster`, and `ChaffDecoys`).
   * Map the missile's historical coordinates to a dim trail, the active missile to a blinking phosphor dot, and the target to a steady yellow triangle.
   * The floating `TARGET TRACK` overlay must display target `RNG/BRG (km / deg)`, `ALT (m)`, and `CLOSING SPEED (Mach)`.
2. **Side Panels:**
   * **Top Pane:** Avionics Bus table (`clock`, `nav`, `ins_filter`, `guidance`, `autopilot`, `propulsion`, `seeker`, `altimeter`, `air_data`) showing active module paths, `[OK]` / `[FAULT]` / `[TIMEOUT]` / `[IDLE]` status badges, and rolling average execution latency in microseconds (`us`).
   * **Bottom Pane:** Side-view Braille altitude/terrain profile, live telemetry (`Mach`, altitude, AGL, dynamic pressure, skin temperature, G load, throttle, fuel percent, closing Mach), player `debug` output, scrolling bus event logs, and the end-of-flight debrief scorecard.
