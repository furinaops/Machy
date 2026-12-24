# Machy Physics Model

This document records the equations, numerical methods, constants, and
deterministic environmental models used by the Machy flight engine. It is
written against the current implementation in `src/physics/`, `src/mission/`,
`src/sim.rs`, and the stock controller reference in `src/bus/stock.rs`.

All quantities use SI units unless stated otherwise:

- metres (m), kilograms (kg), seconds (s), newtons (N), pascals (Pa), kelvin (K),
  radians (rad), and degrees Celsius (C) where explicitly labelled.
- `clamp(x, a, b) = min(max(x, a), b)`.
- Vectors are written as column vectors in the East-North-Up frame:
  `p = [x, y, z]^T`, where `+x` is East, `+y` is North, and `+z` is Up.
- `|v|` is the Euclidean norm of a vector.

---

## 1. State, Frame, and Time Step

### 1.1 Coordinate frame

Machy uses a local East-North-Up (ENU) Cartesian frame. The launch point is
translated to `(x, y) = (0, 0)`; the vertical coordinate is metres above mean
sea level. The initial launch heading is East (`+x`).

Attitude is stored as Euler angles in radians:

```text
attitude = [roll, pitch, yaw]
```

- `pitch` is rotation about the body's lateral axis; positive pitch raises the
  nose toward `+z`.
- `yaw` is rotation about `+z`, measured counter-clockwise from `+x` toward
  `+y` (East toward North).
- `roll` is rotation about the body's longitudinal axis; it is tracked for the
  attitude controller and damping model.
- Angular velocity is `omega = [p, q, r]`, matching `[roll_rate, pitch_rate,
  yaw_rate]`.

### 1.2 State variables

The integrated flight state is:

| Symbol | Meaning | Units |
| --- | --- | --- |
| `p` | Position `[x, y, z]` | m |
| `v` | Inertial velocity `[vx, vy, vz]` | m/s |
| `Theta = [phi, theta, psi]` | Attitude `[roll, pitch, yaw]` | rad |
| `omega = [p, q, r]` | Body angular velocity | rad/s |
| `m` | Current total vehicle mass | kg |
| `m_b` | Remaining solid-booster propellant mass | kg |
| `m_r` | Remaining ramjet fuel mass | kg |
| `t` | Simulation time | s |
| `tick` | Simulation tick counter | integer |

Derived quantities include altitude `z`, AGL height, true/air-relative speed,
Mach number, dynamic pressure, air density, skin temperature, g-load, fuel
fraction, and closest-approach miss distance.

### 1.3 Fixed time step

```text
dt = 0.01 s
f = 1 / dt = 100 Hz
```

The simulator always advances by exactly `dt`; ticks are never skipped.
Maximum flight duration is:

```text
t_max = 180.0 s
```

The flight ends in failure at `t >= 180.0 s` if it has not already ended.

---

## 2. Constants

### 2.1 Physical and atmosphere constants

| Symbol | Value | Units | Meaning |
| --- | ---: | --- | --- |
| `g_0` | 9.80665 | m/s^2 | Standard gravity |
| `gamma` | 1.4 | -- | Ratio of specific heats for air |
| `R` | 287.05287 | J/(kg K) | Specific gas constant for dry air |

### 2.2 Vehicle and aerodynamic constants

| Symbol | Value | Units | Meaning |
| --- | ---: | --- | --- |
| `A` | 0.05 | m^2 | Aerodynamic reference area |
| `C_Lalpha` | 2.0 | 1/rad | Lift-curve slope |
| `G_default` | 30.0 | g | Default aerodynamic lift limit |
| `m_dry` | 32.0 | kg | Airframe dry mass |
| `m_booster_dry` | 120.0 | kg | Booster casing dry mass |
| `m_b0` | 18.0 | kg | Initial booster propellant |
| `m_r0` | 20.0 | kg | Initial ramjet fuel |
| `T_boost` | 45,000 | N | Solid-booster thrust |
| `t_burn` | 4.5 | s | Booster burn duration |
| `T_r0` | 18,000 | N | Ramjet sea-level base thrust |
| `SFC_r` | 0.00004 | kg/(N s) | Ramjet fuel mass flow per newton |

Initial total mass:

```text
m_0 = m_dry + m_booster_dry + m_b0 + m_r0
    = 32 + 120 + 18 + 20
    = 190 kg
```

### 2.3 Limits and event thresholds

| Symbol | Value | Meaning |
| --- | ---: | --- |
| `M_min` | 2.2 | Ramjet minimum Mach and minimum valid staging Mach |
| `M_max` | 4.5 | Upper Mach used by the ramjet thrust curve |
| `H_max` | 22,000 m | Ramjet altitude ceiling |
| `M_struct` | 3.5 | Mach above which the structural g-limit applies |
| `n_struct` | 22 g | Structural g-load limit above `M_struct` |
| `m_b_stage` | 0.75 kg | Maximum booster propellant for valid jettison |
| `h_ceiling_skim` | 35 m | Hard-tier sea-skimming ceiling |
| `T_peak_limit` | 650 C | Hard-tier peak skin-temperature limit |
| `r_popup` | 2,000 m | Hard-tier pop-up range (end of sea-skim rule) |

---

## 3. Initial Conditions and Mission Geometry

### 3.1 Vehicle initial state

At launch (`t = 0`):

```text
p(0)      = [0, 0, z_launch]
v(0)      = [0, 0, 0]
Theta(0)  = [0, 0, 0]
omega(0)  = [0, 0, 0]
m(0)      = 190 kg
m_b(0)    = 18 kg
m_r(0)    = 20 kg
T_skin(0) = 15 C
```

The flight phase begins as `BOOST` when the solid booster is ignited.

### 3.2 Mission generator geometry

For seed `s` and tier `tau`, the mission RNG picks a bearing:

```text
beta ~ Uniform(-0.75, +0.75) rad
u    = [cos(beta), sin(beta)]
```

The target range `R` is drawn uniformly:

```text
EASY:                        R ~ Uniform(30,000, 60,000) m
INTERMEDIATE/HARD/CUSTOM:    R ~ Uniform(30,000, 55,000) m
```

and then clamped to `[5,000, 90,000] m` or overridden by an explicit range.
The target horizontal position is:

```text
p_T,xy = R * [cos(beta), sin(beta)]
```

Terrain type:

```text
EASY/INTERMEDIATE: flat terrain, h(x, y) = 0
HARD/CUSTOM:       ridge/ocean-wave terrain, h(x, y) as in Section 12.1
```

Launch and target heights above terrain:

```text
launch_agl = 26 m    for HARD/CUSTOM
             500 m   for EASY/INTERMEDIATE

z_launch = h(0, 0) + launch_agl

target_clearance = 4 m   for HARD/CUSTOM
                   2 m   for EASY/INTERMEDIATE

z_target = h(x_T, y_T) + target_clearance
```

The target altitude is continuously tied to the terrain under its current
horizontal position plus `target_clearance` (Section 12.3).

### 3.3 Target initial velocity

| Tier | Target speed | Direction |
| --- | --- | --- |
| EASY | `0` with probability 0.65; otherwise `Uniform(1, 3)` m/s | `Uniform(0, 2*pi)` rad |
| INTERMEDIATE | `Uniform(15, 35)` m/s | `Uniform(0, 2*pi)` rad |
| HARD/CUSTOM | `Uniform(15, 35)` m/s | `Uniform(0, 2*pi)` rad |

```text
v_T,xy = v_T * [cos(psi_T), sin(psi_T)]
v_T,z  = 0
```

---

## 4. Atmosphere Model

The atmosphere is a piecewise International Standard Atmosphere (ISA) model
evaluated at geometric altitude. Altitude passed to the model is clamped:

```text
h = clamp(z, 0, 25,000) m
```

### 4.1 Troposphere (`0 <= h <= 11,000 m`)

```text
L = 0.0065 K/m

T(h) = 288.15 - L * h
P(h) = 101,325 * (T(h) / 288.15)^5.25588
```

### 4.2 Lower stratosphere (`11,000 m < h <= 25,000 m`)

```text
T(h) = 216.65 K
P(h) = 22,632.1 * exp(-g_0 * (h - 11,000) / (R * T(h)))
```

### 4.3 Derived atmosphere properties

```text
rho(h) = P(h) / (R * T(h))
a(h)   = sqrt(gamma * R * T(h))
T_C(h) = T(h) - 273.15
```

where:

- `rho` is air density in kg/m^3,
- `a` is the local speed of sound in m/s,
- `T_C` is ambient temperature in degrees Celsius.

The engine evaluates the atmosphere at the start of each tick using
`z = max(p_z, 0)` and the ISA model's own `[0, 25 km]` clamp. Below sea level,
the ISA values at `h = 0` are used.

---

## 5. Air-Relative Flow and Air Data

Wind is a time-varying horizontal vector `w(t)` (Section 12.2). Air-relative
velocity is:

```text
v_rel = v - w(t)
V     = |v_rel|
```

Local Mach number and dynamic pressure are:

```text
M = V / a(h)
q = 0.5 * rho(h) * V^2
```

AGL height under the vehicle is:

```text
AGL = p_z - h_terrain(p_x, p_y)
```

Peak Mach is tracked as:

```text
M_peak(t + dt) = max(M_peak(t), M)
```

The values `altitude = p_z`, `agl`, `mach = M`, `air_density = rho(h)`, and
`dynamic_pressure = q` are refreshed from the current state each tick.

---

## 6. Attitude and Rotational Dynamics

### 6.1 Body-forward direction

The body-forward unit vector is computed from pitch `theta` and yaw `psi`:

```text
f_forward = [cos(theta) * cos(psi),
             cos(theta) * sin(psi),
             sin(theta)]
```

Roll does not alter the forward vector in this point-mass model; it is tracked
for rotational dynamics and controller stability.

### 6.2 Fin mapping

Validated fin commands are ordered `[fin_pitch, fin_yaw, fin_roll]`, each in
`[-1, 1]`. They are mapped to body axes `[roll, pitch, yaw]` as:

```text
f_axis = [fin_roll, fin_pitch, fin_yaw]
```

### 6.3 Control authority

Dynamic-pressure-scaled control authority is:

```text
K_q = clamp(q / 100,000, 0.08, 4.0)
```

### 6.4 Angular acceleration, rate, and angle updates

For each body axis `i` in `{roll, pitch, yaw}` (indices 0, 1, 2):

```text
alpha_ang_i = 7.0 * K_q * f_axis_i - 2.2 * omega_i

omega_i_next = clamp(omega_i + alpha_ang_i * dt, -6.0, 6.0)

Theta_i_next = Theta_i + omega_i_next * dt
```

After integration, angles are constrained:

```text
roll  = wrap(roll to [-pi, pi])
pitch = clamp(pitch, -1.35, 1.35) rad
yaw   = wrap(yaw to [-pi, pi])
```

The angular rate update is implicit in the sense that the updated
`omega_i_next` is used to integrate the angle on the same tick.

---

## 7. Mass Flow and Propulsion

### 7.1 Solid booster burn

While the booster is attached and `m_b > 0`:

```text
mdot_b = m_b0 / t_burn = 18 / 4.5 = 4.0 kg/s
burn   = min(mdot_b * dt, m_b)

m_b_next = m_b - burn
m_next   = max(m - burn, m_dry + m_r)
```

When `m_b_next <= 1e-9`:

```text
m_b = 0
booster_depleted event = true
if phase == BOOST: phase = COAST
```

Booster thrust is produced later in the same tick only if the booster remains
attached and `m_b > 0` after this burn step:

```text
T_boost = 45,000 N  (when booster attached and m_b > 0)
```

### 7.2 Booster jettison

A jettison command is accepted when the booster is attached. It is valid if:

```text
m_b <= 0.75 kg  AND  M >= 2.2
```

On jettison:

```text
m = max(m - m_booster_dry - m_b, m_dry + m_r)
    = max(m - 120 - m_b, 32 + m_r)

m_b = 0
booster_attached = false
booster_jettisoned = true
valid_jettison = (m_b <= 0.75) AND (M >= 2.2)  # evaluated before zeroing
jettison_time = t
jettison_mach = M
phase = COAST  (if it was BOOST or COAST)
```

A debris body is created at the current position and velocity (Section 11).
The valid/invalid jettison outcome is recorded for scoring even if the
jettison was invalid.

### 7.3 Ramjet ignition and operating envelope

The ramjet operating envelope is:

```text
M >= M_min = 2.2
and
h_alt <= H_max = 22,000 m
```

where `h_alt = max(p_z, 0)`.

Ignition request requires:

```text
ignite_ramjet == true
and not yet ignited
and booster is not attached
```

If the envelope is satisfied and `m_r > 0`:

```text
ramjet_ignited = true
phase = RAMJET
ramjet_ignited event = true
```

Otherwise the ignition attempt immediately causes failure:

```text
ramjet_flameout = true
phase = FAILED
failure_reason = "RAMJET FLAMEOUT (ignition outside envelope)"
```

and the tick terminates before attitude, thrust, force, or position updates.

Once lit, the ramjet is checked every subsequent tick. If the operating
envelope is violated:

```text
ramjet_flameout = true
phase = FAILED
failure_reason = "RAMJET FLAMEOUT (M ..., alt ...)"
```

and again the tick returns before integration. The flameout is permanent for
that flight.

### 7.4 Ramjet thrust

Effective throttle is the minimum of the commanded throttle and the air-data
throttle cap:

```text
tau_eff = min(clamp(throttle_cmd, 0, 1), clamp(max_throttle_cap, 0, 1))
```

The ramjet operates when it is ignited, not flamed out, and has fuel remaining.
Its thrust is zero if `tau_eff <= 0` or `M <= 2.2`. Otherwise:

Density ratio and density factor:

```text
rho_ratio = clamp(rho(h) / 1.225, 0.0, 1.5)
f_rho     = rho_ratio^0.7
```

Mach factor:

```text
if M <= 3.5:
    f_M = 0.35 + 0.65 * clamp((M - 2.2) / (3.5 - 2.2), 0.0, 1.0)
else:
    f_M = max(1.0 - 0.35 * clamp((M - 3.5) / (4.5 - 3.5), 0.0, 1.0), 0.45)
```

Ramjet thrust:

```text
T_r = tau_eff * 18,000 * f_rho * f_M   [N]
```

Shape of `f_M`:

- zero at `M <= 2.2` (hard cutoff), rising from about 0.35 just above 2.2,
- 1.0 from `M = 3.5` through the branch transition,
- decaying linearly to 0.65 at `M = 4.5` and remaining at 0.65 above it.

Ramjet fuel flow and mass update:

```text
mdot_r = 0.00004 * max(T_r, 0)   [kg/s]
burn   = min(mdot_r * dt, m_r)

m_r_next = m_r - burn
m_next   = max(m - burn, m_dry)
```

When the ramjet is not producing thrust, throttle state is set to zero.

### 7.5 Total thrust vector

```text
T =
  T_boost * f_forward     if booster attached and m_b > 0
  T_r     * f_forward     else if ramjet ignited, not flamed out, m_r > 0
  0                       otherwise
```

The booster has no throttle input; when burning it always produces 45,000 N.

---

## 8. Aerodynamic Forces

### 8.1 Drag coefficient

`C_d(M)` is tabulated and linearly interpolated between the points:

| Mach `M` | `C_d` |
| ---: | ---: |
| 0.00 | 0.18 |
| 0.75 | 0.18 |
| 0.92 | 0.27 |
| 1.02 | 0.62 |
| 1.18 | 0.52 |
| 1.50 | 0.39 |
| 2.00 | 0.31 |
| 2.80 | 0.25 |
| 3.50 | 0.23 |
| 4.50 | 0.21 |
| 6.00 | 0.19 |

For `M` between two points `(M_0, C_0)` and `(M_1, C_1)`:

```text
t = (M - M_0) / (M_1 - M_0)
C_d(M) = C_0 + (C_1 - C_0) * t
```

or exactly: `C_d = 0.18` for `M <= 0`, and `C_d = 0.19` for `M > 6.0`.
The spike around Mach 1 models transonic wave drag.

### 8.2 Drag force

For `V > 1e-6`:

```text
D = -(q * C_d(M) * A) * (v_rel / V)
```

otherwise `D = 0`. `D` opposes the air-relative velocity vector.

### 8.3 Lift and angle of attack

Let `v_hat = v_rel / V` when `V > 0`. The component of the body-forward
vector perpendicular to the air-relative velocity is:

```text
a_along = dot(f_forward, v_hat)
l       = f_forward - a_along * v_hat
sinalpha = |l|
```

If `sinalpha > 1e-6`, the lateral unit direction is `l_hat = l / |l|` and the
uncapped lift acceleration magnitude is:

```text
a_L,raw = q * A * C_Lalpha * sinalpha / m
        = q * 0.05 * 2.0 * sinalpha / m
```

The aerodynamic lift acceleration is capped by the air-data/structural g
limit:

```text
G_max = clamp(max_g_limit, 1.0, 60.0)
a_L   = min(a_L,raw, G_max * g_0)
L     = l_hat * a_L * m
```

`max_g_limit` defaults to 30 g; when an `air_data` module or stock air-data
controller is active it supplies the limit (stock values are 22, 16, or 10 g,
see Section 14). Lift is always directed along `+l_hat`; the model uses the
magnitude of the angle-of-attack sine.

### 8.4 Specific force, acceleration, and g-load

With total mass floor `m_safe = max(m, 1.0)`:

```text
f_s = (T + D + L) / m_safe
a   = f_s + [0, 0, -g_0]^T
```

`f_s` is the non-gravitational specific force. It is stored as the ideal
accelerometer signal for the IMU sensors (Section 12.4).

The displayed g-load is:

```text
n = |f_s| / g_0
```

`peak_g` starts at 1.0 and is updated as `max(peak_g, n)`.

### 8.5 Structural failure

If:

```text
M > 3.5  AND  n > 22.0
```

then:

```text
phase = FAILED
failure_reason = "STRUCTURAL FAILURE (M ..., ... G)"
```

and the tick returns before translational integration or clock advance.

---

## 9. Translational Integration

The engine uses semi-implicit (symplectic) Euler integration at 100 Hz:

```text
v_(n+1) = v_n + a_n * dt
p_(n+1) = p_n + v_(n+1) * dt
```

Because the updated velocity is used for the position update, the position
step uses `a_n * dt^2` implicitly.

### 9.1 Exact per-tick evaluation order

Within `physics::step` for a flying phase (`BOOST`, `COAST`, or `RAMJET`):

1. Save `p_prev = p`.
2. Evaluate atmosphere at `max(p_z, 0)`; compute `v_rel`, `V`, `M`, `q`,
   `AGL`, and peak Mach.
3. Burn booster propellant and update mass.
4. Apply booster jettison if commanded.
5. Check ramjet ignition/envelope; may fail and return.
6. Update angular velocity and attitude using the fin commands.
7. Compute `f_forward`, ramjet throttle/thrust, fuel burn, and thrust vector.
8. Compute drag, lift, total force, specific force, acceleration, g-load;
   structural check may fail and return.
9. Integrate velocity and position.
10. Update skin temperature.
11. Advance booster debris.
12. Update closest-approach miss distance against the target point.
13. Check hard-tier sea-skimming violation.
14. Check terrain impact and snap `p_z` to terrain if hit.
15. Refresh derived air data, increment simulation time by `dt`, increment
    tick, and return events.

Before `physics::step`, `Simulation::step_tick` first advances the target and
decoys with `mission.update(p, t, dt)`, then calls the avionics bus for this
tick using the current state and mission, and evaluates wind at the current
time. After `step`, the simulation logs events, records trail/history, and
evaluates end-of-flight conditions.

---

## 10. Thermal Model

Skin temperature is a first-order lag toward an aerodynamic heating target
based on Mach number and ambient temperature:

```text
T_ambient_C = T_K - 273.15
T_target_C  = T_ambient_C + 0.12 * T_K * M^2
```

with relaxation time constant `tau = 8.0 s` and exact discrete lag factor:

```text
alpha_T = 1 - exp(-dt / 8.0)

T_skin_(n+1) = T_skin_n + (T_target_C - T_skin_n) * alpha_T
```

`T_skin` starts at 15 C. Peak skin temperature:

```text
T_peak = max(T_peak, T_skin)
```

`T_peak < 650 C` is required on HARD and CUSTOM. The stock air-data controller
uses advisory thresholds of 560 C and 620 C to reduce the G and throttle
limits before the hard 650 C failure limit is reached.

---

## 11. Booster Debris Motion

On jettison, the discarded booster becomes a ballistic debris object with:

```text
p_debris(0) = p_missile
v_debris(0) = v_missile
age = 0
```

Each tick:

```text
age = age + dt

v_debris,z = v_debris,z - g_0 * dt
v_debris   = v_debris * exp(-0.015 * dt)
p_debris   = p_debris + v_debris * dt
```

The debris is removed when `age > 25 s` or when its `z` coordinate is below
the terrain height at its `(x, y)` position.

---

## 12. Environment, Target, Countermeasures, and Sensors

### 12.1 Terrain

EASY/INTERMEDIATE use flat terrain:

```text
h_terrain(x, y) = 0
```

HARD/CUSTOM use seeded ocean waves plus ridges. The primary terrain axis is
the initial target direction:

```text
u = [u_x, u_y] = [cos(beta), sin(beta)]
```

Coordinates along and across that axis:

```text
s = x * u_x + y * u_y
c = -x * u_y + y * u_x
```

Three phases `phi_1, phi_2, phi_3 ~ Uniform(0, 2*pi)` are drawn from the
mission seed. Raw height:

```text
waves = 18.0
      + 4.0 * sin(0.0007 * s + phi_1)
      + 2.0 * sin(0.0019 * s + phi_2)
      + 0.5 * cos(0.0041 * s + phi_3)

ridge_center = 7000 + 1800 * sin(0.00045 * s + phi_1)

ridge_a = 120 * (0.5 + 0.5 * sin(0.0007 * s + phi_2))
              * exp(-((c - ridge_center) / 2600)^2)

ridge_b = 90 * (0.5 + 0.5 * cos(0.0009 * s + phi_3))
             * exp(-((c + ridge_center) / 3000)^2)

h_raw(x, y) = max(waves + ridge_a + ridge_b, 0)
```

The ocean-wave band stays roughly between 12 m and 24 m to remain below the
35 m sea-skimming ceiling while leaving room for the missile's clearance hold.

Terminal pad smoothing: let `h_target = h_raw(x_T, y_T)` and

```text
d = sqrt((x - x_T)^2 + (y - y_T)^2)
```

For `d < 3800 m`, with `INNER = 800 m`, `OUTER = 3800 m`:

```text
t_pad = clamp((d - INNER) / (OUTER - INNER), 0, 1)
w_pad = t_pad^2 * (3 - 2 * t_pad)
h_terrain(x, y) = h_target + (h_raw(x, y) - h_target) * w_pad
```

For `d >= 3800 m`, `h_terrain = h_raw`. The target sits on a flat pad at
`h_target` inside `d <= 800 m`.

### 12.2 Wind and gusts

The seeded base crosswind is perpendicular to the target bearing axis. Let

```text
n = [-u_y, u_x]
```

be the left-normal direction. A signed crosswind speed `W_c` is drawn:

| Tier | Crosswind magnitude `|W_c|` input | Sign |
| --- | --- | --- |
| EASY | Uniform(0, 3) m/s | random +/- |
| INTERMEDIATE | Uniform(10, 25) m/s | random +/- |
| HARD/CUSTOM | Uniform(4, 14) m/s | random +/- |

Base wind:

```text
w_base = W_c * n     (z component = 0)
```

Gust parameters:

| Tier | Amplitude `A_g` | Period `T_g` | Phase `phi_g` |
| --- | ---: | --- | --- |
| EASY | 0.4 m/s | Uniform(5, 11) s | Uniform(0, 2*pi) |
| INTERMEDIATE | 2.5 m/s | Uniform(5, 11) s | Uniform(0, 2*pi) |
| HARD/CUSTOM | 2.0 m/s | Uniform(5, 11) s | Uniform(0, 2*pi) |

Wind at time `t`:

```text
g(t) = A_g * sin(2*pi * t / max(T_g, 0.1) + phi_g)

w(t) = [w_base_x + g(t),
        w_base_y - 0.6 * g(t),
        0]
```

Wind is horizontal, uniform with altitude, and enters the physics only through
`v_rel = v - w(t)`.

### 12.3 Target motion and evasive manoeuvre

Every tick the target updates its horizontal position and resets its altitude
to the terrain beneath it:

```text
p_T,x <- p_T,x + v_T,x * dt
p_T,y <- p_T,y + v_T,y * dt
p_T,z  = h_terrain(p_T,x, p_T,y) + target_clearance
```

On HARD and CUSTOM only, an evasive turn triggers once when:

```text
distance(p_missile, p_T) < 12,000 m
and target speed > 0.1 m/s
```

The turn lasts `1.2 s`. While active, the target velocity vector rotates at
angular rate:

```text
omega_T = 6 * g_0 / v_T          [rad/s]
Delta_psi = sign * omega_T * dt  [rad]
```

where `sign` is a seeded `+1` or `-1`. The horizontal velocity is rotated:

```text
v_T,x_next = v_T,x * cos(Delta_psi) - v_T,y * sin(Delta_psi)
v_T,y_next = v_T,x * sin(Delta_psi) + v_T,y * cos(Delta_psi)
```

The remaining manoeuvre time is decremented by `dt` and floored at zero. The
target speed is preserved by this rotation.

### 12.4 Chaff decoys

On HARD/CUSTOM, when the missile-target range first drops below `10,000 m`,
five decoys (`id = 1..5`) are spawned once. Let `u_k in [0, 1)` be
deterministic uniform samples (Section 12.6) for `k = 1..7`:

```text
ox = (2*u_1 - 1) * 220 m
oy = (2*u_2 - 1) * 220 m
oz = (2*u_3 - 1) * 40 + 15 m

vx = v_T,x + (2*u_4 - 1) * 28 m/s
vy = v_T,y + (2*u_5 - 1) * 28 m/s
vz = (2*u_6 - 1) * 8 m/s

rcs = 0.35 + 0.5 * u_7

p_d(0) = [p_T,x + ox, p_T,y + oy,
          max(p_T,z + oz, h_terrain(p_T,x + ox, p_T,y + oy))]
v_d(0) = [vx, vy, vz]
age_d(0) = 0
```

Decoy drag toward the local wind is modeled as a first-order relaxation with
rate `0.9 s^-1`:

```text
age_d <- age_d + dt
decay  = exp(-0.9 * dt)

v_d = w(t) + (v_d - w(t)) * decay
p_d = p_d + v_d * dt
p_d,z = max(p_d,z, h_terrain(p_d,x, p_d,y))
```

Decoys are removed when `age_d >= 8.0 s`. The true target has radar cross
section `rcs_T = 2.5`; decoys have `0.35` to `0.85`.

### 12.5 GPS validity, dropouts, and blackout

`sensor.gps_valid(time, missile_pos)` returns false when any of the following
conditions hold:

1. HARD/CUSTOM blackout: the missile is within `10,000 m` of the target:

   ```text
   |p_missile - p_T| < 10,000 m
   ```

2. Intermittent dropouts (enabled on INTERMEDIATE, HARD, and CUSTOM): let
   `slot = time mod 12` in `[0, 12)`:

   ```text
   gps_valid = false if slot in [4, 6) or slot in [9, 10)
   ```

   This produces 3 seconds of outage in every 12-second window (2 s + 1 s).

EASY has clean sensors: zero noise, no dropouts, no blackout.

### 12.6 Sensor noise model

Every tick's sensor snapshot is keyed by `(seed, tick_index, channel)` and is
independent of module call order. The deterministic hash finalizer is
SplitMix64:

```text
mix(x):
    z = x + 0x9E3779B97F4A7C15
    z = (z XOR (z >> 30)) * 0xBF58476D1CE4E5B9
    z = (z XOR (z >> 27)) * 0x94D049BB133111EB
    return z XOR (z >> 31)
```

Uniform channel sample for `channel` (0.5 ULP shifted 53-bit fraction):

```text
u(seed, tick, channel) =
    ((mix(seed XOR (tick * 0x9E3779B97F4A7C15)
                XOR (channel * 0xD1B54A32D192ED03)) >> 11) / 2^53)

u is clamped to [1e-12, 1 - 1e-12]
```

Standard normal sample via Box-Muller using two uniform channels:

```text
u1 = u(seed, tick, channel)
u2 = u(seed, tick, channel + 1000)

g = sqrt(-2 * ln(u1)) * cos(2*pi * u2)
```

Sensor snapshot formulas (true value plus independent noise per axis channel):

```text
gps_pos_i   = p_i + sigma_gps * g_i                 (channels 1, 2, 3)
imu_accel_i = f_s,i + sigma_accel * g_i             (channels 4, 5, 6)
imu_gyro_i  = omega_i + sigma_gyro * g_i            (channels 7, 8, 9)
```

Noise amplitudes by tier:

| Tier | `sigma_gps` (m) | `sigma_accel` (m/s^2) | `sigma_gyro` (rad/s) |
| --- | ---: | ---: | ---: |
| EASY | 0.0 | 0.0 | 0.0 |
| INTERMEDIATE | 1.5 | 0.08 | 0.002 |
| HARD/CUSTOM | 2.5 | 0.15 | 0.004 |

The accelerometer measures the non-gravitational specific force `f_s` from
Section 8.4; navigation modules add gravity themselves when propagating
velocity. The snapshot uses tick index `state.tick + 1`.

### 12.7 Seeker returns

The seeker truth data (before module noise) consists of the true target and
any decoys:

```text
return_i = { id, pos, vel, rcs }
```

- ID 0 is the true target with `pos = p_T`, `vel = v_T`, `rcs = 2.5`.
- IDs `1..=5` are decoys while alive (`age < 8 s`).
- On HARD/CUSTOM, return position gets Gaussian noise of
  `sigma_pos = 1.2 m` and velocity gets noise of `sigma_vel = 0.4 m/s`
  (per-axis, deterministic from the tick hash).

---

## 13. Closest Approach, CEP, Limits, and Termination

### 13.1 Point-to-segment miss distance

On each integrated step, the target point `P = p_T` is tested against the
missile's traveled segment from `A = p_prev` to `B = p`. Let `d = B - A`:

```text
if |d|^2 <= 1e-12:
    dist = |P - A|
else:
    t* = clamp(dot(P - A, d) / |d|^2, 0, 1)
    C  = A + t* * d
    dist = |P - C|
```

The flight's CEP metric is the minimum segment distance over all ticks:

```text
miss = min(miss, dist)     with miss(0) = +infinity
```

### 13.2 Sea-skimming monitor

On HARD/CUSTOM, after integration, when:

```text
t > 4.5 s
and target distance > 2,000 m
```

the engine records:

```text
max_agl_before_popup = max(max_agl_before_popup, AGL)
if AGL > 35.0 m:
    sea_skim_violation = true
```

The monitor uses the terrain height sampled at the start-of-tick horizontal
position for that tick's AGL comparison; the terrain impact test below uses
the post-integration position. `max_agl_before_popup` is reported in the
debrief.

### 13.3 Terrain impact

After integration, let `ground = h_terrain(p_x, p_y)` using the new position.
If:

```text
t > 0.15 s  AND  p_z <= ground
```

then:

```text
p_z = ground
phase = IMPACT
terrain_impact event = true
```

The simulation then decides whether this counts as a target hit: if
`miss <= CEP_limit(tier)`, the log records a successful `IMPACT`; otherwise
the flight failure reason becomes `TERRAIN IMPACT · miss ...`. Terrain impact
always sets the phase to `IMPACT`.

### 13.4 Fly-past / target-passed termination

After integration and trail recording, let `u = [cos(beta), sin(beta)]` be
the initial target-axis direction and:

```text
rel = p_missile - p_T
along = rel_x * u_x + rel_y * u_y
dist  = |rel|
```

If:

```text
along > 800 m  AND  dist > 400 m  AND  t > 2.0 s
```

the flight ends with `phase = IMPACT`. If `miss <= CEP_limit(tier)`, the log
records `TARGET IMPACT`; otherwise the failure reason is
`MISSED TARGET by ... m` and a warning `TARGET PASSED` is logged.

### 13.5 Flight timeout

If `t >= 180.0 s`, the phase becomes `FAILED` with failure reason
`FLIGHT TIMEOUT · 180 s elapsed`.

### 13.6 CEP limits and scoring thresholds

| Tier | CEP limit `miss <=` | Impact speed | Other required criteria |
| --- | ---: | --- | --- |
| EASY | 5.0 m | `M >= 2.5` | successful impact |
| INTERMEDIATE | 3.0 m | `M >= 2.5` | valid jettison, no ramjet flameout |
| HARD | 2.0 m | `M >= 2.5` | valid jettison, no flameout, no sea-skim violation (> 35 m), `T_peak < 650 C` |
| CUSTOM | 2.0 m | `M >= 2.5` | same as HARD |

The impact criterion also requires `phase == IMPACT` and
`failure_reason == none`. Every criterion must pass for the debrief to report
`PASS`.

### 13.7 Derived debrief and telemetry quantities

Remaining fuel fraction:

```text
remaining = m_r + (m_b if booster attached else 0)
fuel_fraction = clamp(remaining / (20 + 18), 0.0, 1.0)
```

Closing speed between the missile and the moving target, where
`r = p_T - p_missile` and `v_rel,T = v_T - v_missile`:

```text
closing = -(dot(v_rel,T, r)) / |r|     if |r| > 1e-6, else 0
closing_Mach = closing / a(h)
```

`closing_Mach` uses the local speed of sound from the atmosphere model at the
missile's altitude.

History frames record position, velocity, attitude, angular velocity, target
position/velocity, Mach, AGL, dynamic pressure, skin temperature, g-load,
fuel fraction, throttle, target range, and closing Mach for replay and the
elevation/telemetry panes.

---

## 14. Stock Avionics Control Laws

The built-in stock modules in `src/bus/stock.rs` are reference controllers
that execute through the same JSON contracts as player modules. They are not
part of the core force model, but their equations deterministically shape the
stock trajectories and are recorded here for completeness.

### 14.1 Navigation / INS (`nav`, `ins_filter`)

`TICK_DT = 0.01 s`, initial attitude `[0, 0, 0]`.

On the first call, the filter initializes with:

```text
pos = gps_pos
vel = [0, 0, 0]
attitude = [0, 0, 0]
last_gps = gps_pos
steps_since_gps = 0
```

Attitude integration (all modes, every call after initialization):

```text
attitude_roll  = wrap(attitude_roll  + imu_gyro_roll  * TICK_DT)
attitude_pitch = clamp(attitude_pitch + imu_gyro_pitch * TICK_DT, -1.35, 1.35)
attitude_yaw   = wrap(attitude_yaw   + imu_gyro_yaw   * TICK_DT)
```

**Clean navigation (`nav` without smoothing):**

If `gps_valid`:

```text
elapsed = (steps_since_gps + 1) * TICK_DT
gps_vel = (gps_pos - last_gps) / max(elapsed, TICK_DT)
pos = gps_pos
vel = gps_vel
last_gps = gps_pos
steps_since_gps = 0
```

If `gps_valid == false`:

```text
steps_since_gps += 1
a_total = imu_accel + [0, 0, -g_0]
v_prev = vel
vel = vel + a_total * TICK_DT
pos = pos + 0.5 * (v_prev + vel) * TICK_DT
```

**Smooth INS (`ins_filter`):**

```text
steps_since_gps += 1

a_total     = imu_accel + [0, 0, -g_0]
v_pred      = vel + a_total * TICK_DT
p_pred      = pos + 0.5 * (vel + v_pred) * TICK_DT
```

If `gps_valid` with `alpha = 0.005`, `beta = 0.00001`:

```text
residual = gps_pos - p_pred
pos = p_pred + alpha * residual
vel = v_pred + (beta / TICK_DT) * residual
last_gps = gps_pos
steps_since_gps = 0
```

Otherwise:

```text
pos = p_pred
vel = v_pred
```

### 14.2 Guidance

Current tick index `k = state.ticks` (incremented each call), elapsed time
`t = k * TICK_DT`.

Initial time-to-go and three fixed-point lead iterations:

```text
to_target = target_pos - pos
distance0 = max(|to_target|, 1.0)
speed     = max(|vel|, 200.0)
t_go      = clamp(distance0 / speed, 0, 40)

repeat 3 times:
    predicted = target_pos + target_vel * t_go
    aim       = predicted - pos
    d_aim     = max(|aim|, 1.0)
    t_go      = clamp(d_aim / speed, 0, 40)
```

Line-of-sight direction `dir_hat = aim / max(|aim|, 1e-9)`:

```text
u_pitch = asin(dir_hat_z)
u_yaw   = atan2(dir_hat_y, dir_hat_x)
```

Velocity-vector direction when `|vel| > 5.0`:

```text
v_hat = vel / |vel|
v_pitch = clamp(asin(v_hat_z), -1.2, 1.2)
v_yaw   = atan2(v_hat_y, v_hat_x)
```

otherwise `v_pitch = u_pitch`, `v_yaw = u_yaw`.

Gravity feed-forward angle of attack using estimated mass and dynamic
pressure:

```text
m_est = 185.0 - 3.8 * t     if t < 4.4
        48.0                otherwise

q_est = 0.5 * rho(max(pos_z, 0)) * |vel|^2

alpha_g = 0.0                                      if q_est <= 1000
          clamp(g_0 * m_est / (q_est * 0.05 * 2.0), -0.2, 0.2)  otherwise
```

Control errors and commands:

```text
e_pitch = wrap(u_pitch - v_pitch)
e_yaw   = wrap(u_yaw - v_yaw)

desired_pitch = clamp(u_pitch + 8.0 * e_pitch + alpha_g, -1.2, 1.2)
desired_yaw   = clamp(u_yaw   + 8.0 * e_yaw,             -1.5, 1.5)
```

### 14.3 Autopilot

```text
e_pitch = wrap(desired_pitch - attitude_pitch)
e_yaw   = wrap(desired_yaw   - attitude_yaw)

authority = clamp((M / 3.0)^2 * 2.5, 0.18, 3.0)

fin_pitch = clamp((20.0 * e_pitch - 5.0 * omega_pitch) / authority, -1, 1)
fin_yaw   = clamp((20.0 * e_yaw   - 5.0 * omega_yaw)   / authority, -1, 1)
fin_roll  = clamp((2.0 * (0.0 - attitude_roll) - 0.5 * omega_roll) / authority, -1, 1)
```

### 14.4 Stock propulsion controller

```text
booster_empty = (booster_fuel <= 0.75)
jettison_booster = booster_empty AND (M >= 2.70)
ignite_ramjet    = jettison_booster AND (ramjet_fuel > 0)
```

Throttle command:

```text
if not booster_empty:
    throttle = 0.0
else if M > 4.0 or altitude > 18,000:
    throttle = 0.05
else:
    throttle = clamp(0.55 + (3.3 - M) * 0.6, 0.2, 1.0)
```

The propulsion module's `M` and `altitude` are the inputs from the simulation
at the current tick.

### 14.5 Stock seeker

The stock seeker keeps the previous lock `(p_lock, v_lock)` and predicts:

```text
p_pred = p_lock + v_lock * TICK_DT
```

For each return, the selection score is:

```text
if a previous lock exists:
    score = |return.pos - p_pred| - 18.0 * return.rcs
else:
    score = -100.0 * return.rcs + 0.001 * return.id
```

The return with minimum score is locked and returned as `target_pos` and
`target_vel`. If there are no returns and no previous lock, the module fails;
with a previous lock it coasts on the last lock.

### 14.6 Stock altimeter

```text
if range_to_target <= 2,000 m:
    altitude_bias_cmd = 0
else:
    error = 20.0 - radar_altitude
    cmd   = 0.006 * error + 0.9 * terrain_slope
    altitude_bias_cmd = clamp(cmd, -0.25, 0.25)
```

This holds a 20 m AGL setpoint with slope feed-forward and releases the clamp
inside the 2 km pop-up range.

### 14.7 Stock air-data limiter

```text
if skin_temp_c > 620.0:
    (max_g_limit, max_throttle_cap) = (10.0, 0.4)
else if skin_temp_c > 560.0 or dynamic_pressure > 500,000:
    (max_g_limit, max_throttle_cap) = (16.0, 0.7)
else:
    (max_g_limit, max_throttle_cap) = (22.0, 1.0)
```

The corresponding core physics limits are applied in Sections 7.4 and 8.3.

---

## 15. Determinism

Mission generation, gusts, terrain phases, sensor noise, decoy offsets, and
the target evasion sign are all derived from the integer mission seed. The
terrain and mission generators use SplitMix64 (`Rng`) with 53-bit uniform
fractions, and per-tick sensor noise uses the stateless hash construction in
Section 12.6. With the same seed, tier, configuration, and deterministic
modules, Machy produces identical trajectories, logs, and scorecards.

---

## 16. Source Map

| Area | Equations | Source file |
| --- | --- | --- |
| ISA atmosphere | Sections 4.1-4.3 | `src/physics/atmosphere.rs` |
| Propulsion constants and ramjet curve | Sections 2, 7.4 | `src/physics/propulsion.rs` |
| Force model, attitude, integration, thermal, debris, CEP, limits | Sections 5-11, 13 | `src/physics/mod.rs` |
| Terrain, wind, target, decoys, GPS, noise, seeker returns | Section 12 | `src/mission/mod.rs` |
| Flight loop, terminal conditions, history telemetry | Sections 1.3, 9.1, 13 | `src/sim.rs` |
| CEP limits and pass/fail criteria | Section 13.6 | `src/mission/scoring.rs` |
| Reference stock controllers | Section 14 | `src/bus/stock.rs` |
| Shared constants and state definitions | Sections 1-2 | `src/model.rs` |
