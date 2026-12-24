# Player Module NDJSON Protocol

Every player module is a standalone process connected to the simulator by pipes. On each simulation tick (100 Hz, `dt = 0.01 s`) the avionics bus writes **one compact JSON line** (`\n` terminated) to the module's `stdin` and expects **one JSON object line** back on `stdout` within the watchdog budget. Output lines must be flushed immediately (Python is spawned with `python3 -u`).

## Timing, watchdogs, and faults

| Rule | Behaviour |
| --- | --- |
| Tick rate | Fixed 100 Hz, deterministic. Ticks are never skipped; an overrun faults the flight. |
| Watchdog | **5.0 ms** per module call after the first tick. The first tick of a launch allows a **1500 ms startup grace** so interpreters/processes can warm up. |
| `CONTRACT_VIOLATION` | Invalid JSON, missing field, wrong type, unknown extra field, non-finite value (`NaN`/`Infinity`), a `debug` value that is not an object, oversized line (> 64 KiB) / debug (> 8 KiB), out-of-range value, or clock tick/time mismatch. Child is terminated, fins are locked to neutral and the flight ends immediately. |
| `WATCHDOG_TIMEOUT` | No complete output line before the deadline. Child is killed and reaped; module badge becomes `[TIMEOUT]`, flight fails. |
| `PROCESS_CRASH` | Child exits unexpectedly / closes stdout / pipe error. Non-zero exit status (or any exit before shutdown) is reported; captured `stderr` lines are appended to the fault log. Badge becomes `[FAULT]`. |
| `PREFLIGHT_ERROR` | Missing/unconfigured slot, unresolved path, unsupported file type, failed build hook, or spawn failure. Launch is refused and the status remains `READY` (with compiler stderr shown). The first tick of a failed call locks fins and ends the flight. |

`stderr` is drained continuously into a bounded 40-line tail and included in fault messages and the bus table. On abort, flight completion, reload, launch failure, or `Q`/drop, every child process is killed and reaped.

Each input line is a JSON object with exactly the fields listed below (the simulator emits compact JSON, no spaces). Every module output may additionally contain an optional object:

```json
"debug": { "key": "value", ... }
```

The physics engine ignores `debug`; the TUI renders its key/value pairs as `DBG` rows in a secondary phosphor shade (up to one line in compact mode, three in detailed, all in debug detail).

Finite floats are required everywhere. Booleans must be JSON booleans, integers where specified must be JSON unsigned integers (no floats/strings).

## Shared slot schemas

### `clock` (CUSTOM only, input-less)

`stdin` trigger: **a bare newline** (`\n`, zero-length payload) on every tick. The module must output the current tick and time synchronously.

Input: none.

Output:

```json
{ "tick": 142, "sim_time_s": 1.42 }
```

* `tick` (`u64`) must equal the simulation tick counter (starts at 0).
* `sim_time_s` must be finite and equal `tick * 0.01` within `1e-4` seconds.

### `nav` and `ins_filter`

`ins_filter` uses the identical schema and replaces clean `nav` as the guidance state source on INTERMEDIATE/HARD/CUSTOM.

Input (`NavInput`):

```json
{
  "gps_pos": [x, y, z],
  "imu_accel": [ax, ay, az],
  "imu_gyro": [p, q, r],
  "gps_valid": true
}
```

* `gps_pos`: meters, ENU, with deterministic Gaussian noise scaled by tier (EASY 0, INTERMEDIATE 1.5 m, HARD/CUSTOM 2.5 m).
* `imu_accel`: specific force (acceleration excluding gravity, m/s²) plus tier-scaled noise; integrate as `accel + [0, 0, -g]`.
* `imu_gyro`: body angular rates `[roll_rate, pitch_rate, yaw_rate]` rad/s plus noise.
* `gps_valid`: `false` during intermittent dropouts (INTERMEDIATE: 2 s in every 12 s window) and during the HARD/CUSTOM blackout inside 10 km of the target.

Output (`NavOutput`):

```json
{
  "pos": [x, y, z],
  "vel": [vx, vy, vz],
  "attitude": [roll, pitch, yaw]
}
```

* All three vectors must contain exactly 3 finite numbers.
* `attitude` is radians; pitch is clamped by physics to `[-1.35, 1.35]` and roll/yaw wrap. Initial attitude is `[0, 0, 0]`, so the IMU can integrate attitude directly.
* `pos` and `vel` feed guidance; EASY and stock `nav` simply differentiate exact GPS.

### `guidance`

Input (`GuidanceInput`):

```json
{
  "pos": [x, y, z],
  "vel": [vx, vy, vz],
  "target_pos": [tx, ty, tz],
  "target_vel": [tvx, tvy, tvz]
}
```

`pos`/`vel` come from the navigation source; `target_pos`/`target_vel` come from the mission target, or from `seeker` when present.

Output (`GuidanceOutput`):

```json
{ "desired_pitch": 0.12, "desired_yaw": -0.04 }
```

* `desired_pitch` and `desired_yaw` are radians, finite, each within `[-1.5, 1.5]`; out-of-range or non-finite values are `CONTRACT_VIOLATION`.
* On HARD/CUSTOM the simulator adds `altitude_bias_cmd` from `altimeter` to `desired_pitch` (clamped ±1.5) before sending it to `autopilot`.

### `autopilot`

Input (`AutopilotInput`):

```json
{
  "desired_pitch": 0.12,
  "desired_yaw": -0.04,
  "attitude": [roll, pitch, yaw],
  "angular_vel": [p, q, r],
  "mach": 3.1
}
```

`attitude` and `angular_vel` come from the navigation source; `mach` uses air-relative speed and ISA speed of sound.

Output (`AutopilotOutput`):

```json
{ "fin_pitch": 0.35, "fin_yaw": -0.10, "fin_roll": 0.0 }
```

* Every fin value must be finite and strictly within `[-1.0, 1.0]`; anything outside is `CONTRACT_VIOLATION` (e.g. `fin_pitch: 1.2`).
* `fin_pitch` controls pitch, `fin_yaw` controls yaw, `fin_roll` controls roll. Control authority in physics scales with dynamic pressure.

### `propulsion` (INTERMEDIATE+)

Input (`PropulsionInput`):

```json
{
  "mach": 2.9,
  "altitude": 450.0,
  "booster_fuel": 0.0,
  "ramjet_fuel": 85.4,
  "air_density": 1.18
}
```

`booster_fuel` and `ramjet_fuel` are remaining propellant masses in kilograms (18 kg of solid booster propellant and 20 kg of ramjet fuel at launch); `air_density` is ISA kg/m³. EASY has no propulsion slot and runs the stock controller automatically.

Output (`PropulsionOutput`):

```json
{ "jettison_booster": true, "ignite_ramjet": true, "throttle": 0.85 }
```

* `throttle` must be finite and within `[0.0, 1.0]`.
* Jettison is valid when `booster_fuel ≤ 0.75 kg` and `Mach ≥ 2.2`; otherwise staging is flagged invalid and INTERMEDIATE+ fails the debrief.
* Ramjet ignition succeeds only after booster separation, with `ramjet_fuel > 0` and `Mach ≥ 2.2` at altitude `≤ 22 km`; otherwise it flames out. An ignited ramjet flames out if Mach later drops below 2.2 or altitude exceeds 22 km.
* Pass criteria require valid staging and no flameout. `air_data.max_throttle_cap` further caps the commanded throttle.

### `seeker` (HARD+)

Input (`SeekerInput`):

```json
{
  "returns": [
    { "id": 0, "pos": [x, y, z], "vel": [vx, vy, vz], "rcs": 2.5 },
    { "id": 1, "pos": [x, y, z], "vel": [vx, vy, vz], "rcs": 0.6 }
  ]
}
```

* ID `0` is the true target (`rcs = 2.5`); IDs `1..=5` are chaff decoys deployed when HARD/CUSTOM target range drops below 10 km (`rcs` ~0.35–0.85, drifting with wind, 8 s lifetime).
* On HARD/CUSTOM returns carry deterministic Gaussian noise (σ ≈ 1.2 m position, 0.4 m/s velocity). On CUSTOM stock rules are identical to HARD.

Output (`SeekerOutput`):

```json
{ "target_pos": [tx, ty, tz], "target_vel": [tvx, tvy, tvz] }
```

Both vectors must contain 3 finite numbers. This becomes the aim point for guidance.

### `altimeter` (HARD+)

Input (`AltimeterInput`):

```json
{ "radar_altitude": 22.4, "terrain_slope": 0.003, "range_to_target": 18400.0 }
```

* `radar_altitude`: meters AGL from the terrain lookup directly below the missile.
* `terrain_slope`: terrain height change per forward meter, sampled 250 m ahead along current yaw.
* `range_to_target`: straight-line meters to the seeker/true target.

Output (`AltimeterOutput`):

```json
{ "altitude_bias_cmd": 0.02 }
```

* `altitude_bias_cmd` is radians, finite, within `[-0.6, 0.6]`; added to guidance `desired_pitch`.
* Sea-skimming rule on HARD/CUSTOM: AGL must stay `< 35 m` after boost ends until the missile is within the pop-up range (`2 km`); violating it fails the debrief. Set the bias to 0 near the target to release the sea-skimming clamp for pop-up.

### `air_data` (HARD+)

Input (`AirDataInput`):

```json
{ "dynamic_pressure": 185000.0, "skin_temp_c": 420.0 }
```

`dynamic_pressure` in pascals; `skin_temp_c` is the current hull skin temperature in °C.

Output (`AirDataOutput`):

```json
{ "max_g_limit": 22.0, "max_throttle_cap": 1.0 }
```

* `max_g_limit` must be finite within `[1.0, 60.0]` (applied as a cap on aerodynamic lift acceleration in G).
* `max_throttle_cap` must be finite within `[0.0, 1.0]`.
* The debrief fails HARD/CUSTOM if peak skin temperature reaches `650 °C`.

## Tiers and slot counts

| Tier | Slots (in call order) | Count | Stock fallback |
| --- | --- | --- | --- |
| EASY | `nav`, `guidance`, `autopilot` (stock propulsion transparent) | 3 | yes |
| INTERMEDIATE | `nav`, `ins_filter`, `guidance`, `autopilot`, `propulsion` | 5 | yes |
| HARD | above + `seeker`, `altimeter`, `air_data` | 8 | no (explicit paths or `"stock"`) |
| CUSTOM | `clock` + HARD set | 9 defined / 11 capacity | no (explicit paths or `"stock"`) |

`clock` is called first each tick, then navigation (`nav`/`ins_filter`), seeker, altimeter, guidance, air data, autopilot, and propulsion. A fault in any call ends the flight that tick.

## Launching modules

Configured path resolution:

1. Expand `~` and resolve relative paths against the `loadout.toml` directory.
2. Run build hook: `build_cmd` if provided, else an executable `<path>.build` script if present, with working directory = module directory. Non-zero exit or spawn error blocks launch; stdout/stderr is logged (stderr shown in the TUI fault log).
3. Verify `<path>` exists.
4. Resolve interpreter: `.py` → `python3 -u <path>`; `.js` → `node <path>`; `.lua` → `lua <path>`; executable bit or `.exe` → `<path>` directly. Anything else is a preflight error.

## Stock reference behaviour (for pass thresholds)

* **Guidance:** iterative lead pursuit with velocity-vector alignment and gravity feed-forward; `desired_pitch = u_pitch + 8(u_pitch − v_pitch) + α_g`, `desired_yaw = u_yaw + 8(u_yaw − v_yaw)` clamped ±1.5.
* **Autopilot:** PD controller with Mach-scaled authority `((M/3)² · 2.5).clamp(0.18, 3.0)`; `fin = (20·e − 5·rate) / authority` clamped ±1.
* **Propulsion:** jettison when `booster_fuel ≤ 0.75 kg && Mach ≥ 2.70`, ignite immediately; ramjet throttle `(0.55 + (3.3 − M)·0.6).clamp(0.2, 1.0)`.
* **INS filter:** IMU propagation with alpha-beta GPS correction (`α = 0.005`, `β = 0.00001`) to bound velocity drift through dropouts/blackout.
* **Seeker:** picks highest-RCS return consistent with previous lock.
* **Altimeter:** holds 20 m AGL with terrain-slope feed-forward, releases at `≤ 2 km`.
* **Air data:** `(10 g, 0.4)` above 620 °C, `(16 g, 0.7)` above 560 °C or `Q > 500 kPa`, else `(22 g, 1.0)`.

## Scoring / pass thresholds

Common requirement: successful impact at `Mach ≥ 2.5`. CEP is the minimum 3D miss distance between the target point and the missile's per-tick trajectory segments.

| Tier | CEP | Extra requirements |
| --- | --- | --- |
| EASY | `< 5 m` | — |
| INTERMEDIATE | `< 3 m` | valid booster jettison, no ramjet flameout |
| HARD / CUSTOM | `< 2 m` | jettison/flameout + sea-skim `< 35 m` before pop-up + peak skin temp `< 650 °C` |

Debrief metrics: CEP miss, impact Mach, peak Mach, peak G, peak skin temp, fuel remaining %, flight time, ticks, average module latency (µs/tick), and per-criterion `[OK]`/`[FAIL]` lines.
