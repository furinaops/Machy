# missile-sim

A single-binary tactical supersonic missile avionics and flight simulator for
the terminal, written in Rust. The simulator runs a fixed 100 Hz flight model
and drives the missile through external player-written modules that speak a
strict NDJSON protocol over stdin/stdout. A monochrome phosphor-green console
renders a PPI radar scope, an elevation/terrain profile, the avionics bus
table, live telemetry, player debug output, event logs, and an end-of-flight
debrief.

The project is self-contained. It has no network access, no external services
and no non-standard runtime dependencies beyond the compiled binary and
whatever interpreters or compilers your player modules use.

## Demo

![missile-sim interactive console demo](assets/gifs/mach.gif)

![missile-sim console screenshot](assets/Screenshots/workspace-1-terminal.png)

A stock EASY flight in the interactive console, trimmed from 10s to 35s and
scaled to 800x600, followed by a still of the launch-ready console.

---

## 1. Requirements

To build and run the simulator:

- A Unix-like operating system (Linux or macOS).
- A stable Rust toolchain with Cargo (`rustc` and `cargo`).
- A terminal with Braille and box-drawing font support for the interactive TUI.

Optional, only for the bundled example modules:

- Python 3 (`python3`) for `examples/python/*.py`.
- `g++` with C++17 support for `examples/cpp/guidance.cpp`.
- `rustc` for `examples/rust/guidance.rs`.

Check your toolchain:

```sh
rustc --version
cargo --version
```

---

## 2. Install and build

From the project root:

```sh
cd missile-sim
cargo build --release
```

The binary is written to:

```sh
target/release/missile-sim
```

For development you can use `cargo run -- ...` instead of invoking the binary
path directly. The examples in this guide use the release binary.

Run the test suite before your first flight:

```sh
cargo test
```

All tests should pass. The suite includes the required 40 km stock flight,
external module IPC fault handling, watchdog timeouts, process crash capture,
build hooks, Python clock synchronization, external Python guidance, seeded
tier regression, determinism checks and TUI rendering checks.

---

## 3. Quick start

The fastest way to see a complete flight is headless mode. It runs the
simulation at full speed without the TUI, prints the event log, the debrief
scorecard and a metrics line, then exits.

```sh
./target/release/missile-sim --headless --config /dev/null --seed 8492
```

With the default `loadout.toml` in the project root, this command is
equivalent:

```sh
./target/release/missile-sim --headless
```

Expected result: the built-in stock modules fly an EASY mission, stage the
booster, ignite the ramjet, hit the target and print `DEBRIEF - PASS` with exit
code `0`.

To open the interactive console:

```sh
./target/release/missile-sim
```

The console starts in `READY` state with the mission generated from the seed in
`loadout.toml`. Press `Space` to launch the missile. When the flight ends, the
debrief appears in the bottom-right pane. Press `Space` or `R` to fly again,
and `Q` to quit cleanly.

---

## 4. Guided first flight

This section walks through a complete session from an empty state to a scored
debrief.

### Step 1: Check the configuration

Open `loadout.toml` in the project root. The default configuration is:

```toml
[mission]
tier = "EASY"
seed = 8492

[loadout]
# All slots commented out: EASY uses built-in stock modules.
```

- `tier = "EASY"` selects the three-slot EASY mission.
- `seed = 8492` fixes the target bearing and range, wind, terrain and sensor
  noise.
- With no loadout entries, the simulator falls back to the built-in stock
  modules. This is allowed on EASY and INTERMEDIATE only.

### Step 2: Confirm preflight

Before launching, the simulator resolves every active slot and starts the
corresponding module process or stock backend. If a path is missing, a build
hook fails, or a required HARD/CUSTOM slot is unassigned, launch is refused
with `PREFLIGHT_ERROR`. The cause is printed in the bus table and event log.

For a first run, the stock EASY loadout should pass preflight without extra
setup.

### Step 3: Launch the flight

In the TUI, press `Space`. The header status changes from `READY` to `LIVE`
and the simulation starts advancing at 100 ticks per second.

The missile follows this sequence:

1. Boost phase: the solid booster accelerates the missile from launch.
2. Staging: the booster is jettisoned when the propulsion logic commands it,
   and the ramjet is ignited.
3. Cruise/guidance: the guidance module steers toward the target using the
   navigation state.
4. Terminal: the missile closes on the target and resolves as an impact.

On HARD and CUSTOM, the missile also holds a low-altitude sea-skimming profile
until it reaches the pop-up range near the target.

### Step 4: Read the console

While flying, watch:

- The PPI radar scope for the missile trail, blinking missile dot, target
  triangle and sweep.
- The elevation profile for altitude and terrain clearance.
- The avionics bus for slot status and per-module latency.
- The telemetry pane for speed, altitude, fuel, thermal load and event log.

### Step 5: Read the debrief

When the flight ends, the status changes to `DEBRIEF` and the bottom-right pane
shows the scorecard:

- Overall `PASS` or `FAIL`.
- Tier, seed and flight time.
- CEP miss distance, impact Mach, peak Mach, peak G, fuel remaining and average
  bus latency.
- One line per criterion with `[OK]` or `[FAIL]`.

The same scorecard is printed by headless mode.

### Step 6: Fly again

- Press `Space` after a finished flight to reload and launch again with the
  same mission.
- Press `R` to derive a new random seed and rebuild the mission. Build hooks
  run again on the next launch.
- Press `Tab` to cycle tiers: `EASY -> INTERMEDIATE -> HARD -> CUSTOM`. If the
  selected tier cannot be resolved (for example HARD with no loadout slots), a
  fault is logged and the previous state is kept.

---

## 5. Command-line interface

```text
missile-sim [OPTIONS]

Options:
  --config <PATH>    Load loadout.toml from PATH (default: ./loadout.toml)
  --tier <TIER>      EASY | INTERMEDIATE | HARD | CUSTOM
  --seed <N>         Deterministic mission seed
  --range <METERS>   Override target range, 5000 to 90000 metres
  --stock            Force built-in stock modules for every tier
  --headless         Run without the TUI and print the debrief
  -h, --help         Show help
  -V, --version      Show version
```

Notes:

- CLI values override values read from `loadout.toml`.
- `--config /dev/null` is a convenient way to use built-in defaults without a
  configuration file. The working directory is used as the base directory for
  relative module paths in that case.
- If no `--config` is supplied and `./loadout.toml` does not exist, the
  simulator falls back to built-in EASY defaults with stock modules.
- `--range` is intended for targeted tests. It must be finite and within the
  stated interval.
- `--stock` forces stock modules on every active slot and tier, including HARD
  and CUSTOM, without editing the configuration file.

Examples:

```sh
# Deterministic stock EASY flight
./target/release/missile-sim --headless --stock --tier EASY --seed 8492

# Stock HARD flight with a specific mission seed
./target/release/missile-sim --headless --stock --tier HARD --seed 8492

# Custom configuration and 60 km target range
./target/release/missile-sim --config ./my-loadout.toml --range 60000
```

Headless exit codes:

| Code | Meaning |
| --- | --- |
| 0 | Flight completed and passed all criteria |
| 1 | Flight completed and failed one or more criteria |
| 2 | Preflight failed before launch |
| 3 | Flight ended without producing a scorecard |

In headless mode, log lines and the debrief go to stdout. A preflight failure
prints the log and a short error to stderr.

---

## 6. Interactive console

### Layout

The screen is divided into a header, a footer and four panes:

- Top-left (55% width, 60% height): PPI radar scope. Braille canvas with
  concentric 10/25/50 km range rings, bearing ticks, rotating phosphor sweep,
  launch marker, missile trail, blinking missile dot, yellow target triangle
  with `TGT` label, booster debris marker, chaff decoys and the `TARGET TRACK`
  overlay.
- Bottom-left (55% width, 40% height): elevation and terrain profile. Braille
  terrain outline, altitude axis, distance ticks, launch and target markers,
  missile altitude trace and, on HARD/CUSTOM, the 35 m sea-skimming limit line.
- Top-right (45% width, 45% height): avionics bus table. Slot name, module
  path or `stock`, status badge (`[OK]`, `[IDLE]`, `[FAULT]`, `[TIMEOUT]`) and
  average latency in microseconds. The last module error is shown on a warning
  line.
- Bottom-right (45% width, 55% height): telemetry and bus log. Mode
  annunciator, phase, mission clock, tick, tape gauges, attitude/rate details
  in detailed mode, peak values, live player debug rows, scrolling tagged log
  entries and the final debrief scorecard.

The display is a monochrome phosphor-green CRT palette on black. Hierarchy is
carried by luminance, bold text, inverse-video annunciators and tape gauges.
The only non-green accent is the yellow target triangle on the radar scope.

### Keybindings

| Key | Action |
| --- | --- |
| `Space` | Launch missile / abort the current flight |
| `R` | Re-roll mission seed and reload modules on next launch |
| `Tab` | Cycle tier EASY -> INTERMEDIATE -> HARD -> CUSTOM |
| `1` | Cycle telemetry detail: COMPACT -> DETAILED -> DEBUG |
| `2` | Pause / resume the simulation |
| `3` | Scrub replay backward 10 ticks |
| `4` | Scrub replay forward 10 ticks; reaching the live edge resumes |
| `Q` or `Ctrl-C` | Quit cleanly and terminate all child module processes |

### Telemetry detail levels

- `COMPACT`: primary flight readouts and one debug row.
- `DETAILED`: adds attitude, angular rates, peak Mach/G/temperature and up to
  three debug rows.
- `DEBUG`: adds velocity and target velocity vectors and all debug rows.

### Bus log tags

| Tag | Meaning |
| --- | --- |
| `INF` | Informational message, such as mission setup |
| `EVT` | Flight event, such as launch, staging, ignition or impact |
| `WRN` | Warning |
| `FLT` | Fault: contract violation, timeout, crash or preflight failure |
| `DBG` | Player debug output |

Missing, wrong-type, non-finite, unknown or out-of-range module output is
reported as `CONTRACT_VIOLATION`. No line before the deadline is
`WATCHDOG_TIMEOUT`. An unexpected exit or closed pipe is `PROCESS_CRASH` and
includes captured stderr.

---

## 7. Simulation model

The simulation runs at a fixed timestep of `dt = 0.01` seconds (100 Hz). Ticks
are never skipped. Coordinates are East-North-Up in metres; the launch heading
is East (`+x`) and initial attitude is `[0, 0, 0]`.

### Atmosphere and aerodynamics

- ISA atmosphere model for density, speed of sound and temperature.
- Supersonic wave-drag rise near Mach 1.
- Dynamic-pressure-scaled control authority and damping on all three axes.
- Wind field applied by the mission generator.
- Aerodynamic lift capped by the `air_data` G limit on HARD/CUSTOM.

### Propulsion

- Solid booster with 18 kg of propellant at launch. It accelerates the missile
  into the supersonic regime.
- Booster staging is valid when booster fuel is at most 0.75 kg and Mach is at
  least 2.2. Staging drops the 120 kg booster casing and allows ramjet
  ignition.
- Ramjet fuel is 20 kg at launch. Ignition requires a jettisoned booster,
  remaining ramjet fuel, Mach at least 2.2 and altitude at most 22 km.
- An ignited ramjet flames out if Mach later drops below 2.2 or altitude
  exceeds 22 km.
- Ramjet thrust scales with air density, Mach (roughly 2.2 to 4.5) and the
  commanded throttle.

### Flight rules and limits

- Impact speed requirement: at least Mach 2.5.
- HARD/CUSTOM: launch 26 m above terrain. Terrain includes low waves and
  ridges away from the target corridor, flattening to a cleared pad at the
  target.
- HARD/CUSTOM: GPS is blacked out inside 10 km of the target.
- HARD/CUSTOM: target deploy chaff decoys at 10 km and performs an evasive
  turn at 12 km.
- HARD/CUSTOM: sea-skimming requires AGL below 35 m after boost ends until the
  missile is within 2 km of the target (pop-up range).
- HARD/CUSTOM: peak skin temperature must remain below 650 C.
- Ramjet flames out outside its envelope; structural failure occurs above
  Mach 3.5 at more than 22 G.
- CEP is the minimum three-dimensional miss distance between the target point
  and the missile trajectory.

### Determinism

Missions are generated from the seed using a SplitMix64 PRNG plus deterministic
per-tick hashed Gaussian sensor noise. Running the same seed with the same
modules produces identical trajectories, logs and scores.

---

## 8. Tiers and scoring

| Tier | Active contracts | Stock fallback | CEP requirement | Extra repeated criteria |
| --- | --- | --- | --- | --- |
| EASY | nav, guidance, autopilot (automatic stock propulsion) | Yes | at most 5 m | Impact Mach at least 2.5 |
| INTERMEDIATE | nav, ins_filter, guidance, autopilot, propulsion | Yes | at most 3 m | Valid jettison, no ramjet flameout |
| HARD | above plus seeker, altimeter, air_data | No | at most 2 m | Valid jettison, no flameout, sea-skim under 35 m, peak skin under 650 C |
| CUSTOM | HARD set plus clock | No | at most 2 m | Same as HARD |

Slot notes:

- `ins_filter` uses the same input and output schema as `nav`. When present it
  replaces `nav` as the navigation source used by guidance and autopilot. If
  it is absent, `nav` is used.
- EASY has three player slots. The simulator runs a stock propulsion
  controller internally.
- CUSTOM defines nine contracts including `clock`. The tier advertises eleven
  slots; two slots are reserved for future contracts and are not used.
- `CUSTOM` has the HARD rules and limits.
- Empty string values in `loadout.toml` are treated as unassigned.

Scoring is computed from recorded flight state, not from module-reported
values. A failed criterion is shown in the debrief as `[FAIL]` with the reason.

---

## 9. Configuration reference

The default configuration file is `loadout.toml` in the current directory, or
the file passed with `--config`.

### Mission section

```toml
[mission]
tier = "EASY"
seed = 8492
```

`tier` is one of `EASY`, `INTERMEDIATE`, `HARD`, `CUSTOM`. `seed` is an
unsigned integer used to generate the mission.

### Loadout section

Each slot accepts one of:

```toml
[loadout]
# A path to an interpreter script or executable
nav = "examples/python/nav.py"

# Explicit stock backend
autopilot = "stock"

# A table with an explicit build hook
guidance = { path = "examples/cpp/guidance_cpp", build_cmd = "g++ -O2 -std=c++17 -o guidance_cpp guidance.cpp" }
```

Available slots:

`clock`, `nav`, `ins_filter`, `guidance`, `autopilot`, `propulsion`, `seeker`,
`altimeter`, `air_data`.

### Stock fallback rules

- EASY and INTERMEDIATE: any unassigned slot falls back to the built-in stock
  module.
- HARD and CUSTOM: unassigned slots do not fall back. Every active slot must
  be assigned a path, an explicit `"stock"` marker, or a table with a path.
  Missing slots produce `PREFLIGHT_ERROR`.
- `--stock` forces stock modules everywhere, including HARD and CUSTOM.
- Assigning `"stock"` is the only way to use stock modules on HARD/CUSTOM
  without `--stock`.

### Path resolution

- Relative paths resolve against the directory containing the configuration
  file.
- A leading `~` expands to the current user's home directory.
- `.py` files run as `python3 -u <path>`.
- `.js` files run as `node <path>`.
- `.lua` files run as `lua <path>`.
- Executable files and `.exe` files run directly.
- Any other non-executable file fails preflight.

### Build hooks

A module can be built before launch in either of two ways:

1. Explicit permission in the slot table:

```toml
guidance = { path = "examples/cpp/guidance_cpp", build_cmd = "g++ -O2 -std=c++17 -o guidance_cpp guidance.cpp" }
```

2. An implicit executable script at `<path>.build`. If it exists, it is run
   with no arguments before the module is spawned.

Build hooks run with their working directory set to the module's directory.
A compiled module path may be missing before the build hook runs; it is
resolved after the hook finishes. A non-zero hook exit or spawn failure blocks
launch and logs the hook stdout/stderr, including compiler errors, in the bus
fault and event log. The TUI shows the compiler stderr tail in the telemetry
pane and the last error in the bus pane.

### Example configurations

Python EASY loadout:

```toml
[mission]
tier = "EASY"
seed = 8492

[loadout]
nav = "examples/python/nav.py"
guidance = "examples/python/guidance.py"
autopilot = "examples/python/autopilot.py"
```

Python CUSTOM loadout with clock:

```toml
[mission]
tier = "CUSTOM"
seed = 8492

[loadout]
clock = "examples/python/timer.py"
nav = "stock"
ins_filter = "stock"
guidance = "stock"
autopilot = "stock"
propulsion = "stock"
seeker = "stock"
altimeter = "stock"
air_data = "stock"
```

C++ guidance with build hook:

```toml
[mission]
tier = "EASY"
seed = 8492

[loadout]
guidance = "examples/cpp/guidance_cpp"
```

The bundled `examples/cpp/guidance_cpp.build` compiles the source on first
launch. The explicit `build_cmd` form is also supported.

Rust guidance with build hook:

```toml
[mission]
tier = "EASY"
seed = 8492

[loadout]
guidance = "examples/rust/guidance_rs"
```

`examples/rust/guidance_rs.build` compiles `guidance.rs` before launch.

All paths above are relative to the configuration file. If you place a
configuration outside the project directory, use absolute paths or copy the
examples next to it.

---

## 10. Player module architecture

Player modules are ordinary standalone programs or scripts. The simulator
starts one child process per assigned external slot and keeps it alive for the
flight. On every tick it writes one compact JSON line terminated by a newline
to the module's stdin and reads one JSON object line from stdout. The module
must write and flush its response immediately.

The full machine-readable contract for every slot is in
[`docs/PROTOCOL.md`](docs/PROTOCOL.md). The summary below is enough to write
a first module.

### Lifecycle and timing

1. Resolve the path and run any build hook.
2. Spawn the process with pipes for stdin, stdout and stderr.
3. The first tick of a launch gets a 1500 ms startup grace period so
   interpreters can warm up.
4. Every later module call has a strict 5 ms watchdog.
5. Stderr is drained continuously into a bounded 40-line tail.
6. On abort, flight completion, reload, quit or drop, every child is
   terminated and reaped.

### Validation rules

A response is rejected as `CONTRACT_VIOLATION` for any of:

- invalid JSON, missing required field, unknown extra field;
- wrong type, such as a string or float where an integer is required;
- `NaN` or `Infinity`;
- non-finite or out-of-range numeric values;
- a `debug` field that is not a JSON object;
- an oversized output line;
- a clock tick or time mismatch.

A missing response before the deadline is `WATCHDOG_TIMEOUT`. A non-zero exit,
closed stdout or pipe error is `PROCESS_CRASH` with captured stderr.

### Optional debug field

Every response may include an additional `debug` object. The physics engine
ignores it. The TUI renders its key/value pairs as `DBG` rows in the telemetry
pane, subject to the selected detail level.

```json
{ "desired_pitch": 0.12, "desired_yaw": -0.04, "debug": { "mode": "pursuit", "err": 0.02 } }
```

### Slot summary

| Slot | Input | Output |
| --- | --- | --- |
| clock | bare newline | `{"tick": u64, "sim_time_s": f64}` matching simulation state |
| nav | gps_pos, imu_accel, imu_gyro, gps_valid | pos, vel, attitude (3-vectors) |
| ins_filter | same as nav | same as nav; replaces nav when present |
| guidance | pos, vel, target_pos, target_vel | desired_pitch, desired_yaw in radians, within -1.5 to 1.5 |
| autopilot | desired_pitch, desired_yaw, attitude, angular_vel, mach | fin_pitch, fin_yaw, fin_roll in -1.0 to 1.0 |
| propulsion | mach, altitude, booster_fuel, ramjet_fuel, air_density | jettison_booster, ignite_ramjet, throttle in 0.0 to 1.0 |
| seeker | returns list with id, pos, vel, rcs | target_pos, target_vel (3-vectors) |
| altimeter | radar_altitude, terrain_slope, range_to_target | altitude_bias_cmd in radians, within -0.6 to 0.6 |
| air_data | dynamic_pressure, skin_temp_c | max_g_limit in 1 to 60, max_throttle_cap in 0 to 1 |

Call order each tick: `clock`, navigation (`ins_filter` if present, otherwise
`nav`), `seeker`, `altimeter`, `guidance`, `air_data`, `autopilot`,
`propulsion`. A fault in any call ends the flight on that tick with neutral
fins and a failed scorecard.

### Minimal module pattern

Python example structure:

```python
import json
import sys

for line in sys.stdin:
    msg = json.loads(line)
    # compute output from msg here
    out = {"desired_pitch": 0.0, "desired_yaw": 0.0}
    sys.stdout.write(json.dumps(out) + "\n")
    sys.stdout.flush()
```

Use `python3 -u` or explicit flushing. Language examples:

- `examples/python/timer.py` - CUSTOM clock, verifies tick/time sync.
- `examples/python/nav.py` - clean GPS differentiation navigation.
- `examples/python/guidance.py` - pursuit guidance with gravity compensation.
- `examples/python/autopilot.py` - PD attitude controller with Mach-scaled
  authority.
- `examples/python/propulsion.py` - staging and ramjet throttle controller.
- `examples/cpp/guidance.cpp` - C++ guidance with `guidance_cpp.build`.
- `examples/rust/guidance.rs` - Rust guidance with `guidance_rs.build`.

---

## 11. Running the bundled examples

### Python EASY flight

Create a configuration file, for example `examples-python.toml` in the project
root:

```toml
[mission]
tier = "EASY"
seed = 8492

[loadout]
nav = "examples/python/nav.py"
guidance = "examples/python/guidance.py"
autopilot = "examples/python/autopilot.py"
```

Run:

```sh
./target/release/missile-sim --config examples-python.toml
```

Press `Space` to launch and `Q` to quit. In headless mode:

```sh
./target/release/missile-sim --headless --config examples-python.toml
```

### Python CUSTOM clock

Use a configuration with all required slots assigned, with
`clock = "examples/python/timer.py"` and the other slots set to `"stock"`.
This verifies synchronous clock responses on every tick.

### C++ guidance

```toml
[mission]
tier = "EASY"
seed = 8492

[loadout]
guidance = "examples/cpp/guidance_cpp"
```

Run `--config` with that file. On launch, the implicit `guidance_cpp.build`
script compiles `guidance.cpp` into `guidance_cpp` using `g++ -O2 -std=c++17`.
The compiled binary is written next to the source. If `g++` is missing or
compilation fails, preflight reports the compiler stderr and does not launch.

### Rust guidance

```toml
[mission]
tier = "EASY"
seed = 8492

[loadout]
guidance = "examples/rust/guidance_rs"
```

`guidance_rs.build` compiles `guidance.rs` with `rustc -O` into
`guidance_rs`. The compiled binary is written next to the source.

You can remove generated example binaries at any time; the build hooks create
them again on the next launch.

---

## 12. Writing and debugging your own module

1. Pick a slot and read its schema in `docs/PROTOCOL.md`.
2. Write a module that reads one JSON line from stdin per tick and writes one
   JSON line to stdout per tick.
3. Keep responses fast. After the first tick, the entire call must finish
   inside 5 ms. Write a native binary or use an efficient runtime for tight
   slots. The stock modules are in-process and typically measure a few
   microseconds per call.
4. Add your module path to `loadout.toml`, or pass a separate config with
   `--config`.
5. Launch the TUI and check the avionics bus table. `[OK]` means the module
   is responding and validated. Latency is shown in microseconds per call.
6. Use the `debug` object in responses to surface controller state in the
   telemetry pane. Press `1` to cycle to `DETAILED` or `DEBUG` when more rows
   are needed.
7. If the flight fails, read the `FLT` log line and the last error line in the
   bus pane. They include the fault kind, slot name, module stderr tail and a
   message describing the rejected field or timeout.
8. Press `R` to reload the loadout for the next launch after editing a
   module, or restart the simulator.

Common pitfalls:

- Do not print anything except the JSON response on stdout. Logs belong on
  stderr, or inside the optional `debug` object.
- Always flush stdout after every line. Python is run with `python3 -u` when
  using a `.py` path, but explicit `flush()` is still good practice.
- Values declared as unsigned integers in the schema must not be sent as
  strings or floats.
- Booleans must be JSON booleans, not `0` or `1`.
- Out-of-range control surfaces are contract violations, not clamped inputs.
- The first tick may take longer due to startup grace; later ticks do not.
- If a build hook generates a binary, make sure its output path matches the
  slot path exactly.

---

## 13. Project layout

```text
missile-sim/
  Cargo.toml                 Rust package manifest and dependencies
  Cargo.lock                 Locked dependency versions
  LICENSE                    MIT license
  README.md                  This guide
  SPEC.md                    Project specification
  loadout.toml               Default player configuration
  assets/
    gifs/                    README demo recording (mach.gif)
    Screenshots/             Console screenshots
  docs/
    PROTOCOL.md              Full slot schema and IPC protocol reference
  examples/
    python/                  Python reference modules
    cpp/                     C++ guidance source and build hook
    rust/                    Rust guidance source and build hook
  src/
    main.rs                  CLI, headless runner, TUI event loop
    lib.rs                   Library entry point
    config.rs                loadout.toml parsing and slot resolution
    model.rs                 Shared types, tiers, slots and constants
    sim.rs                   Flight loop, history, event logs, debrief handoff
    physics/
      mod.rs                 Aerodynamics, attitude dynamics, flight integration
      atmosphere.rs          ISA atmosphere, wind support
      propulsion.rs          Booster, staging, ramjet and fuel model
    mission/
      mod.rs                 Seeded mission, terrain, wind, decoys
      scoring.rs             CEP calculation, criteria, scorecard metrics
    bus/
      mod.rs                 Avionics bus orchestration, validation, stock dispatch
      runner.rs              Process spawning, build hooks, IPC workers, watchdog
      schemas.rs             Strict input/output schemas and validators
      stock.rs               Built-in stock modules
    tui/
      mod.rs                 Four-pane layout, header/footer, UI state
      theme.rs               Monochrome phosphor palette and styles
      radar_widget.rs        PPI radar scope and target overlay
      terrain_widget.rs      Elevation profile and sea-skim limit line
      telemetry_widget.rs    Bus table, telemetry, debug rows, log, debrief
  tests/
    physics_stock.rs         40 km stock flight test
    ipc.rs                   Contract, watchdog, crash, cleanup, hooks, examples
    mission_regression.rs    Seeded tier regression and determinism
    cli.rs                   CLI help, version, headless exit behavior
```

---

## 14. Development

Run all checks:

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test
```

Run the release build:

```sh
cargo build --release
```

Run a deterministic headless flight for each tier with stock modules:

```sh
./target/release/missile-sim --headless --stock --tier EASY --seed 8492
./target/release/missile-sim --headless --stock --tier INTERMEDIATE --seed 8492
./target/release/missile-sim --headless --stock --tier HARD --seed 8492
./target/release/missile-sim --headless --stock --tier CUSTOM --seed 8492
```

The test suite covers the full stock flight, external IPC failure modes,
watchdog timing, clean child shutdown, build hook behavior, bundled examples,
seeded mission regression, determinism and TUI rendering. Generated example
binaries are not required to be checked in; build hooks recreate them.

---

## 15. Troubleshooting

### Preflight fails before launch

Read the `PREFLIGHT_ERROR` line in the log. Typical causes:

- A HARD or CUSTOM tier was selected but one or more slots are unassigned.
  Assign every active slot, set `"stock"` explicitly, or use `--stock`.
- A relative module path does not exist relative to the configuration file's
  directory. Use absolute paths if the configuration lives elsewhere.
- The file is not executable and has an unknown extension.
- A build hook failed. The compiler stderr is included in the fault line and
  the bus pane. Fix the compile error, then press `R` or relaunch.
- The `clock` slot is missing on CUSTOM, or a clock response did not match
  the simulation tick/time.

### `CONTRACT_VIOLATION`

The module returned invalid output. The fault line names the slot and the
rejected field or range. Check that stdout contains only one complete JSON
object per input line and that all schema fields are present with the correct
types.

### `WATCHDOG_TIMEOUT`

The module did not return a complete line within 5 ms. Check for blocking
sleeps, heavy computation, missing stdout flush, or interpreter startup work
that was not completed during the first-tick grace period. Use a compiled
module or optimize the hot path.

### `PROCESS_CRASH`

The module exited unexpectedly or closed stdout. The captured stderr tail is
appended to the fault message. Fix the crash, ensure the module loops until
stdin closes, and reload.

### Interactive console does not start

The TUI requires an interactive terminal. In a non-TTY environment use
`--headless`. Make sure `TERM` is set to a terminal type that supports color
and Unicode box-drawing/Braille characters.

### Stale example binaries

Build hooks compile next to the source files:

```sh
rm -f examples/cpp/guidance_cpp examples/rust/guidance_rs
```

They are rebuilt automatically on the next launch.

---

## 16. License

This project is released under the MIT License. See [`LICENSE`](LICENSE) for
the full text.
