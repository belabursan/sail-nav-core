# sail-nav-core — Software Design Document

| | |
|---|---|
| Design version | 8.0 (successor to the v7 architecture PDF) |
| Date | 2026-12-04 |
| Code baseline | commit `0b1cfef` (Phase 1: types, projection, gate geometry) |
| Supersedes | `copilot_Sail_Nav_Core_Architecture_v6.pdf`, `google_Sail_Nav_Core_Architecture_v7.pdf` |
| Status | Proposed. Sections marked **[changed]** differ from v7 and need the owner's sign-off. |

This document is written so that a Rust developer can implement the remaining phases without making architectural decisions. Section 2 records what the design review found and what was changed as a result; the rest is the design itself.

---

## 1. Purpose and scope

`sail-nav-core` is a pure-Rust library that turns raw GNSS (and optional IMU) samples into what a racing sailor needs around a start or finish line:

- a filtered position and velocity with honest uncertainty,
- distance, closing speed and ETA to the line, measured from the bow,
- pre-start predictions (distance at gun, time to burn),
- line-crossing events with sub-sample timestamps,
- start legality (OCS) and finish detection,
- a recommended GNSS sampling rate.

Out of scope: UI, chart rendering, wind and polars, routing, NMEA/Signal K parsing, and all platform code (CoreLocation, Android location, Bluetooth). Those live in the host application, which feeds samples in and reads results out.

---

## 2. Design review

### 2.1 What is kept from v7

The core ideas are sound and stay as they are:

- three domains (Position, Tracking, Racing) with one-way dependencies,
- an anchored local East-North frame for all maths,
- a constant-velocity Kalman filter with velocity as the primary state,
- bow-based race geometry,
- closing-speed (VMG-to-line) ETA that returns `None` when sailing parallel,
- retroactive, interpolated crossing timestamps,
- zero runtime dependencies.

### 2.2 Design changes

| # | Area | v7 design | Problem | v8 design |
|---|---|---|---|---|
| D1 | Engine boundary | Engine owns a `GpsHardware` trait object and calls `set_sample_rate` | Puts I/O inside the core, complicates FFI (Rust calling back into Swift/Kotlin) and tests | Engine is a pure state machine: samples in, snapshots and events out. The rate recommendation is an event (§10) |
| D2 | Time | A "1.0 Hz tick" with no stated clock source | A library cannot own a timer; at the Low rate there is no sample for 5 s | Host calls `snapshot(now_ms)`; the engine extrapolates and reports fix age (§10.2) |
| D3 | UI smoothing | EMA (α = 0.25) on SOG, VMG and ETA | An EMA on a countdown lags by (1−α)/α samples: the ETA reads about 3 s late at 1 Hz. An EMA on degrees also breaks at the 359°→0° wrap | No smoothing on ETA, VMG or time to burn. Optional display smoothing on the velocity vector only, set as a time constant (§8.5) |
| D4 | Crossing detection | Stateless sign-change test on every step | A boat lingering on the line produces a burst of In/Out events from noise; the exact-zero case can lose an event | Side latch with a small deadband; the timestamp is still interpolated at the true zero crossing (§9.1) |
| D5 | Crossing quality | Three fixed thresholds on σ, speed and angle | Arbitrary and not configurable | One physical number, timing uncertainty σ_t = σ_pos / v_⊥, exposed on the event; the tier is derived from it (§9.2) |
| D6 | Race state | `PreStart`, `ClearStart`, `Ocs` | No state for "gun has gone, not yet crossed", no finish, transitions unspecified | Full state machine (§9.3) |
| D7 | OCS clearing | Bow crossing back out | The rules require the whole hull to return to the pre-start side; the bow leaves first, the stern last | Boat length is configured; clearing tests bow and stern (§9.3) |
| D8 | Bow offset | Presets: Cockpit = 6.0 m, Mast = 3.5 m | Boat-specific numbers baked into the library; 6 m is beyond the bow of a dinghy | `BoatGeometry { bow_offset_m, loa_m }` in metres, set by the host (§6.2) |
| D9 | Heading | AHRS heading, else COG | COG is noise at low speed, and a 6 m lever arm amplifies it into metres of bow error | Explicit source priority with a speed threshold and hold; the source is reported (§7.5) |
| D10 | Kalman details | Q unspecified; reset after 3 rejections; R = σ² | Not implementable as written; at 10 Hz three rejections is 0.3 s, so a brief glitch resets the filter onto the glitch; high-rate receivers get unearned trust | Full equations, time-based reset, R inflated for correlated fixes (§7.3–7.4) |
| D11 | Filter structure | Generic 4×4 Kalman | More code and maths than needed | Isotropic filter: three covariance scalars, no matrix inversion (§7.3) |
| D12 | IMU acceleration | World-frame acceleration drives the prediction step | Phone accelerometers carry tilt-induced bias (1° ≈ 0.17 m/s²) that the filter has no state for | Deferred. v1 uses yaw rate (process-noise boost) and AHRS heading only (§7.6) |
| D13 | Input validation | Accuracy range check | `NaN` passes every `<`/`>` check and would poison the filter permanently | Explicit finiteness and range validation at ingest (§7.2) |
| D14 | Discontinuities | Not addressed | A filter reset or gate edit between two steps creates a fake crossing | Track epoch and gate version; no crossing is evaluated across either (§9.1) |
| D15 | Projection | Sphere with equatorial radius; origin fixed forever | East scale is 0.2 % off at 56° N (north scale 0.7 % off at the equator); no longitude wrap; a far-away finish line cannot be handled | WGS84 radii of curvature at the origin, wrapped Δlon, defined re-anchoring (§7.1) |
| D16 | Snapshot shape | Line fields always present | Meaningless when no gate is set | Line fields grouped in `Option<LineTracking>` (§6.6) |
| D17 | Rate control | "Risk score with hysteresis" | Not specified | Explicit thresholds, hold time and pre-start override; advisory only (§10.3) |

### 2.3 Findings in the existing code

These are small and local. None has been changed yet; no Rust toolchain was available on the review machine, so the code was read but not compiled or tested.

| Location | Finding | Action |
|---|---|---|
| `src/main.rs` | "Hello, world" binary in a library crate | Remove; add `examples/replay.rs` later |
| `Cargo.toml:5` | Description promises Kalman filtering that does not exist yet | Fine once Phase 2 lands |
| `src/geo.rs:180-186` | `d0 == 0` matches neither branch, so In at exactly zero followed by a retreat loses the Out event | Replaced by the side latch (D4) |
| `src/geo.rs:198` | Doc says "strictly between" the pins, code is inclusive | Keep inclusive, fix the doc |
| `src/geo.rs:119-121` | ETA returns `Some(0.0)` whenever the bow is on the infinite line, even far outside the pins or moving away | Remove the special case |
| `src/geo.rs:148-149` | `predict_start` still produces values after the gun | Return a prediction only before the gun (§8.4) |
| `src/geo.rs:93` | `project_bow` is an associated function of `GateGeometry` but has nothing to do with gates | Move to `tracking::boat` |
| `src/geo.rs:227-233` | Quality thresholds hard-coded | Replaced by D5 |
| `src/geo.rs:21-23` | `pin_a`, `pin_b`, `inside_mark` are `pub` while values derived from them are private; mutating a pin desynchronises the geometry | Make private, add getters |
| `src/geo.rs:42,50` | Degenerate-gate thresholds are 1 mm and 1 µm; failure is an untyped `None` | 1 m minimums, `Result<_, GateError>` |
| `src/projection.rs:3` | Single spherical radius | D15 |
| `src/projection.rs:86` | Δlon not wrapped; breaks across the antimeridian | D15 |
| `src/projection.rs:17-25` | `add`/`sub` with a lint suppression | Implement `Add`, `Sub`, `Neg`, `Mul<f64>` |
| `src/types.rs:30` | `GpsHardware` trait | Remove (D1) |
| `src/types.rs:92` | Negative accuracy as an "invalid" sentinel | Validate at ingest (D13) |
| `src/types.rs:49-69` | `ReferencePoint` presets | Replace (D8) |
| `src/types.rs:226` | `ui_ema_alpha` depends on the tick rate | Replace with `display_tau_s` (D3) |
| Tests | Five unit tests; nothing covers crossing direction, bow projection or degenerate gates | §12 |

---

## 3. Requirements

### 3.1 Functional

| ID | Requirement |
|---|---|
| FR-1 | Accept GNSS fixes at any rate from 0.2 Hz to 20 Hz and IMU samples up to 100 Hz. |
| FR-2 | Reject invalid, implausible and outlier fixes without corrupting state. |
| FR-3 | Produce a filtered position, velocity and 1-σ uncertainty for each accepted fix. |
| FR-4 | Compute the bow position from the receiver position, heading and boat geometry. |
| FR-5 | For a configured gate: shortest distance to the line segment, signed cross-track distance, closing speed and ETA. |
| FR-6 | Before the start signal: distance at gun, time to burn and predicted crossing time. |
| FR-7 | Emit one event per real line crossing with direction, interpolated timestamp, position along the line, speed and timing uncertainty. |
| FR-8 | Track start legality: OCS at the signal, clearing, valid start. |
| FR-9 | Detect the finish on a gate with the Finish role. |
| FR-10 | Recommend a sampling rate (Low, Medium, High) or follow a manual override. |
| FR-11 | Provide a snapshot for any requested time, extrapolating from the last fix and reporting its age. |
| FR-12 | Allow the gate and start time to change at any moment without resetting the filter. |

### 3.2 Non-functional

| ID | Requirement |
|---|---|
| NFR-1 | No runtime dependencies. `std` only. Dev-dependencies are allowed for tests. |
| NFR-2 | No I/O, no clock reads, no threads, no global state inside the library. |
| NFR-3 | Deterministic: the same input sequence gives the same output on a given platform. Across platforms results agree to 1e-9 relative; bit-identity is not promised because `sin`/`cos`/`atan2` differ in the last bit between system maths libraries. |
| NFR-4 | No heap allocation after `NavEngine::new`. Buffers are fixed-capacity. |
| NFR-5 | No panics on any input. No `unsafe`. |
| NFR-6 | `push_gps` costs under 10 µs on a phone-class CPU. |
| NFR-7 | `NavEngine` is `Send`. It is not internally synchronised; the host serialises access. |
| NFR-8 | Crossing timestamp error under 0.3 s (1 σ) for a 1 Hz receiver with 2 m noise crossing at 3 m/s or more within 45° of perpendicular. Verified by simulation (§12). |

---

## 4. Architecture

### 4.1 Domains and data flow

```mermaid
flowchart LR
    H[Host: GNSS / IMU adapters, UI, timer] -->|GpsSample, ImuSample| E
    H -->|set_gate, set_race_start, snapshot now| E
    subgraph E[NavEngine]
        direction LR
        P[Position<br/>validate, project,<br/>Kalman, heading] -->|PositionEstimate| T[Tracking<br/>bow, distance,<br/>closing speed, ETA,<br/>prediction]
        T -->|bow track| R[Racing<br/>crossing detector,<br/>race state machine]
        R --> Q[Event queue]
        T --> C[Rate controller]
        C --> Q
    end
    E -->|NavSnapshot| H
    E -->|NavEvent| H
```

Dependency rule: `math`/`projection` ← `position` ← `tracking` ← `racing` ← `engine`. Nothing depends upward. Position knows nothing about gates; Tracking knows nothing about race state; Racing contains no filtering.

### 4.2 Module layout

```
src/
  lib.rs            re-exports
  types.rs          public data types (§6)
  config.rs         EngineConfig, BoatGeometry, validation
  error.rs          ConfigError, GateError
  math.rs           Vec2 with operator traits
  projection.rs     EnuProjector
  position/
    mod.rs          PositionFilter: the Position domain facade
    validate.rs     sample validation and kinematic gate
    kalman.rs       isotropic constant-velocity filter
    heading.rs      heading source selection
  tracking/
    mod.rs
    gate.rs         GateGeometry (today's geo.rs, minus bow and quality code)
    boat.rs         bow and stern projection
    predict.rs      ETA and start prediction
  racing/
    mod.rs
    crossing.rs     side latch and interpolation
    race.rs         race state machine
  engine/
    mod.rs          NavEngine
    rate.rs         rate controller
    events.rs       fixed-capacity event queue
examples/replay.rs  replays a recorded log through the engine
tests/              scenario tests and a track simulator
```

---

## 5. Conventions

- **Units.** SI throughout, shown by field suffix: `_m`, `_mps`, `_s`, `_ms`, `_deg`, `_rad_s`. The UI converts to knots.
- **Local frame.** `x` = East, `y` = North, metres, relative to the projector origin.
- **Bearings.** Degrees true, clockwise from North, in [0, 360).
- **Signed cross-track distance.** Positive on the course side of the line, negative on the pre-start side.
- **Time.** `i64` milliseconds since the Unix epoch. All timestamps passed to the engine (fix times, IMU times, `now_ms`, the race start time) must share one time base. Aligning them is the host adapter's job (§13, risk R1).
- **Uncertainty.** `sigma_pos_m` is the 1-σ error per axis, which is also the 1-σ error along any direction, including the line normal.

---

## 6. Data model

Types not listed here (`LatLon`, `SampleRate`, `RateControlMode`, `CrossingDirection`, `CrossingQuality`) stay as they are in `types.rs`. New public enums and config structs are `#[non_exhaustive]`.

### 6.1 Inputs

```rust
pub struct GpsSample {
    pub timestamp_ms: i64,
    pub position: LatLon,
    pub h_accuracy_m: f64,                 // 68 % radius as reported by the platform
    pub speed_mps: Option<f64>,            // Doppler SOG
    pub course_deg: Option<f64>,           // COG, true
    pub speed_accuracy_mps: Option<f64>,   // new; used for Doppler weighting
    pub true_heading_deg: Option<f64>,
}

pub struct ImuSample {
    pub timestamp_ms: i64,
    pub yaw_rate_rad_s: Option<f64>,       // positive = turning to starboard
    pub true_heading_deg: Option<f64>,
    pub accel_enu_mps2: Option<(f64, f64)>, // accepted, unused in v1 (§7.6)
}
```

The adapter maps platform sentinels (for example a negative speed or course on iOS) to `None`, and converts magnetic heading to true.

### 6.2 Boat and gate **[changed]**

```rust
pub struct BoatGeometry {
    pub bow_offset_m: f64,   // receiver to bow along the centreline, 0 ..= loa_m
    pub loa_m: f64,          // length overall, > 0
}

pub enum GateRole { Start, Finish }

pub struct Gate {
    pub pin_a: LatLon,
    pub pin_b: LatLon,
    pub course_side: LatLon, // any point clearly on the course side
    pub role: GateRole,
}
```

`Gate` replaces `GateTriangle`. The third point only selects which side of the line is the course side; the code never tests containment in a triangle. For a start line it is the first mark. For a finish line it is the last mark rounded, so boats finish by crossing *from* the course side.

Crossing directions are defined against that side: `In` = pre-start side to course side, `Out` = course side to pre-start side. A start is an `In` crossing; a finish is an `Out` crossing.

Gate validation (`GateError`): all coordinates finite and in range; line length ≥ 1 m; `course_side` at least 1 m from the infinite line.

### 6.3 Position output

```rust
pub enum HeadingSource { Sensor, Course, Held, None }

pub struct PositionEstimate {
    pub timestamp_ms: i64,
    pub x_m: f64, pub y_m: f64,
    pub vx_mps: f64, pub vy_mps: f64,
    pub sigma_pos_m: f64,
    pub sigma_speed_mps: f64,
    pub heading_deg: f64,
    pub heading_source: HeadingSource,
    pub yaw_rate_rad_s: f64,   // 0.0 when unknown
    pub epoch: u32,            // increments on every filter reset or re-anchor
}
```

### 6.4 Events

```rust
pub struct LineCrossingEvent {
    pub direction: CrossingDirection,
    pub timestamp_ms: i64,       // interpolated
    pub line_fraction: f64,      // 0.0 = pin_a, 1.0 = pin_b
    pub speed_mps: f64,          // bow speed over the crossing step
    pub sigma_time_s: f64,       // new
    pub quality: CrossingQuality,
}

pub enum ResetReason { OutlierStreak, LongGap, ReAnchor }

pub enum NavEvent {
    LineCrossing(LineCrossingEvent),
    Ocs        { timestamp_ms: i64, over_by_m: f64, sigma_pos_m: f64 },
    OcsCleared { timestamp_ms: i64 },
    Started    { crossing: LineCrossingEvent, late_by_ms: i64 },
    Finished   { crossing: LineCrossingEvent },
    RateChange(SampleRate),
    TrackReset { timestamp_ms: i64, reason: ResetReason },
}
```

### 6.5 Race phase

```rust
pub enum RacePhase {
    NoRace,          // no start time set
    PreStart,        // before the signal
    Ocs,             // on the course side at the signal, not yet cleared
    AwaitingStart,   // signal has gone, hull is clear, line not yet crossed
    Started,         // crossed In at or after the signal
    Finished,
}
```

`RacePhase` replaces `StartStatus`.

### 6.6 Snapshot **[changed]**

```rust
pub enum FixState { None, Fresh, Coasting, Lost }

pub struct LineTracking {
    pub distance_to_line_m: f64,       // to the segment
    pub signed_cross_track_m: f64,     // to the infinite line
    pub closing_speed_mps: f64,        // positive = approaching
    pub eta_s: Option<f64>,
    pub start_prediction: Option<StartPrediction>,
}

pub struct NavSnapshot {
    pub timestamp_ms: i64,             // the requested now_ms
    pub fix_state: FixState,
    pub fix_age_ms: i64,
    pub receiver_position: LatLon,
    pub bow_position: LatLon,
    pub sog_mps: f64,                  // display-smoothed
    pub cog_deg: f64,                  // display-smoothed
    pub heading_deg: f64,
    pub heading_source: HeadingSource,
    pub sigma_pos_m: f64,
    pub sigma_speed_mps: f64,
    pub line: Option<LineTracking>,    // None when no gate is set
    pub race_phase: RacePhase,
    pub time_to_start_s: Option<f64>,
    pub recommended_rate: SampleRate,
}
```

`StartPrediction` keeps its three fields.

---

## 7. Position domain

### 7.1 Projection **[changed]**

Local tangent-plane approximation using the WGS84 radii of curvature at the origin latitude φ₀ (a = 6 378 137 m, e² = 0.006 694 379 990 14):

```
M = a(1 − e²) / (1 − e² sin²φ₀)^1.5       meridional radius
N = a / sqrt(1 − e² sin²φ₀)               prime-vertical radius

x = wrap(lon − lon₀) · N · cos φ₀         (radians; wrap to (−π, π])
y = (lat − lat₀) · M
```

The inverse divides by the same factors. `EnuProjector::new` returns an error when |φ₀| > 85°.

Accuracy is better than 0.1 % within 5 km of the origin, which covers any start or finish area. Further out, values are still good enough for rate control.

**Origin.** Set once, at whichever comes first: the midpoint of the first gate, or the first valid fix.

**Re-anchoring.** When `set_gate` receives a gate whose midpoint is more than `reanchor_distance_m` (5 km) from the origin, the engine creates a new projector at that midpoint and translates the filter position: `p' = new.to_enu(old.to_lat_lon(p))`. Velocity and covariance are unchanged. The epoch increments and `TrackReset { reason: ReAnchor }` is emitted.

### 7.2 Sample validation **[changed]**

A fix is discarded before it reaches the filter when any of these holds:

1. Any used field is not finite.
2. |lat| > 90 or |lon| > 180.
3. `h_accuracy_m` ≤ 0 or > `max_accuracy_m`.
4. `timestamp_ms` ≤ the last accepted fix time (duplicate or out of order).

Doppler is used only when `speed_mps` and `course_deg` are both present and finite, with speed in [0, 2·`max_boat_speed_mps`]. A bad Doppler pair does not invalidate the position.

Rejections are counted in `EngineStats` (per reason) rather than raised as events.

### 7.3 Kalman filter **[changed]**

Constant-velocity model, state `[x, y, vx, vy]`. Process noise and measurement noise are the same on both axes, so the two axes share one 2×2 covariance and never couple. The filter therefore stores three scalars, `p_pp`, `p_pv`, `p_vv`, alongside the four state values, and needs no matrix inversion.

**Initialise** from the first valid fix: position = fix; velocity = Doppler if valid, else zero; `p_pp = σ_z²`; `p_pv = 0`; `p_vv = r_v` with Doppler, else `(max_boat_speed_mps / 2)²`.

**Predict** over Δt seconds with process-noise density `q` (§7.6):

```
x  += vx·Δt            y += vy·Δt
p_pp' = p_pp + 2Δt·p_pv + Δt²·p_vv + q·Δt³/3
p_pv' = p_pv + Δt·p_vv + q·Δt²/2
p_vv' = p_vv + q·Δt
```

**Position update** with measurement `z` (projected fix):

```
σ_z = max(h_accuracy_m, min_meas_sigma_m)
r   = σ_z² · max(1, fix_correlation_s / Δt_fix)      Δt_fix = time since last accepted fix
ν   = z − (x, y)
S   = p_pp + r
d²  = |ν|² / S                                       gate, §7.4
Kp  = p_pp / S        Kv = p_pv / S
(x, y)   += Kp·ν      (vx, vy) += Kv·ν
p_vv −= Kv·p_pv       p_pv ·= (1 − Kp)       p_pp ·= (1 − Kp)     (in this order)
```

The `fix_correlation_s` factor stops a 10 Hz receiver from being trusted √10 more than a 1 Hz one. Consecutive fixes from a consumer receiver share most of their error, so they are not independent measurements.

**Velocity update** when Doppler is valid and speed ≥ `min_doppler_speed_mps`:

```
z_v = speed · (sin course, cos course)
r_v = max(speed_accuracy_mps, 0.1)²      or  doppler_sigma_mps²  when not reported
ν   = z_v − (vx, vy)
S   = p_vv + r_v
skip this update if |ν|² / S > 9.21
Kp  = p_pv / S        Kv = p_vv / S
(x, y)   += Kp·ν      (vx, vy) += Kv·ν
p_pp −= Kp·p_pv       p_pv ·= (1 − Kv)       p_vv ·= (1 − Kv)
```

**Outputs:** `sigma_pos_m = sqrt(p_pp)`, `sigma_speed_mps = sqrt(p_vv)`.

After every update, clamp `p_pp` and `p_vv` to a small positive floor (1e-6) to guard against rounding.

### 7.4 Outlier gates and reset **[changed]**

Applied in order to each validated fix, after the predict step:

1. **Kinematic gate.** Reject if the distance from the last accepted filter position exceeds `max_boat_speed_mps · Δt_fix + 2·σ_z`.
2. **Innovation gate.** Reject if `d² > 9.21` (χ², 2 degrees of freedom, 99 %).

A rejected fix leaves the predicted state in place.

**Reset.** The filter re-initialises from the current fix (§7.3 Initialise) when either:

- at least 3 consecutive fixes were rejected *and* at least `reset_after_s` (3 s) have passed since the last accepted fix, or
- the gap since the last accepted fix exceeds `max_gap_s` (30 s).

Each reset increments the epoch and emits `TrackReset`.

### 7.5 Heading **[changed]**

Bow projection needs a heading. Sources, in priority order:

| Priority | Source | Condition | `HeadingSource` |
|---|---|---|---|
| 1 | Sensor heading from the latest `GpsSample` or `ImuSample` | no older than `heading_max_age_s` (2 s) | `Sensor` |
| 2 | Course over ground from the filter velocity | SOG ≥ `min_cog_speed_mps` (1.0 m/s) | `Course` |
| 3 | The last heading from 1 or 2 | one exists | `Held` |
| 4 | None; bow = receiver position | — | `None` |

Course over ground differs from heading by leeway and current. At 10° of difference and a 6 m offset the bow error is about 1 m, which is why a sensor heading is preferred and the source is reported.

### 7.6 IMU **[changed]**

`push_imu` stores the latest yaw rate and heading with their timestamps. It does not run the filter.

Yaw rate raises the process noise during manoeuvres, when the constant-velocity assumption is weakest:

```
q = process_noise_q · min(1 + (|yaw_rate| / yaw_ref_rad_s)², max_q_boost)
```

with yaw rate treated as zero when older than 1 s. `imu_active` in v7 is replaced by `heading_source` and a non-zero `yaw_rate_rad_s`.

Acceleration fusion is deferred. Doing it properly needs accelerometer bias states and field data to tune against; without them it adds error.

---

## 8. Tracking domain

### 8.1 Boat points

```
h     = unit vector of heading
bow   = receiver + bow_offset_m · h
stern = receiver − (loa_m − bow_offset_m) · h
```

With `HeadingSource::None`, both equal the receiver position.

### 8.2 Gate geometry

As implemented today in `geo.rs`: line vector `L = pin_b − pin_a`, inward unit normal `n` (perpendicular to `L`, pointing to `course_side`).

```
signed_cross_track(p) = (p − pin_a) · n
line_fraction(p)      = (p − pin_a) · L / |L|²
distance_to_segment(p) = | p − (pin_a + clamp(line_fraction, 0, 1) · L) |
```

### 8.3 Closing speed and ETA

Uses the bow position and the *receiver* velocity `v` from the filter. The bow's own velocity includes a rotation term (yaw rate × lever arm, over 1 m/s in a tack) that must not be extrapolated.

```
d       = signed_cross_track(bow)
v_close = (v · n) if d ≤ 0 else −(v · n)
eta     = |d| / v_close      when v_close > min_closing_speed_mps
                             and line_fraction(bow + v·eta) ∈ [−0.05, 1.05]
        = None               otherwise
```

### 8.4 Start prediction

Produced only when a `Start` gate and a start time T₀ are set, the phase is `PreStart`, and `0 < T₀ − now ≤ prediction_horizon_s` (120 s). Beyond that horizon a straight-line extrapolation says nothing useful about a boat that is manoeuvring.

```
Δ = (T₀ − now) in seconds
distance_at_gun_m          = signed_cross_track(bow + v·Δ)     + = over the line
time_to_burn_s             = Δ − eta                           when eta is Some
predicted_crossing_time_ms = now + round(eta · 1000)           when eta is Some
```

Time to burn here assumes the boat holds its current velocity. A polar-based version (accelerating to target speed) needs wind data and is outside this library.

### 8.5 Display smoothing **[changed]**

`sog_mps` and `cog_deg` in the snapshot come from a low-pass filtered velocity vector:

```
α = 1 − exp(−Δt / display_tau_s)
v_disp += α · (v − v_disp)
```

Smoothing the vector avoids the 359°→0° problem. Setting `display_tau_s = 0` disables it. Nothing else in the snapshot is smoothed; the Kalman filter is the only filter on ETA, closing speed and predictions.

---

## 9. Racing domain

### 9.1 Crossing detector **[changed]**

The detector runs once per accepted fix, on the bow point. It holds:

- `prev`: the previous bow sample (time, position, signed distance `d`, σ, epoch, gate version),
- `side`: the latched side, `PreStart` or `Course`,
- `pending`: at most one candidate crossing.

Raw side of a sample: `Course` when `d ≥ 0`, else `PreStart`. With `ε = crossing_deadband_m` (0.5 m):

1. **Discontinuity.** If the epoch or gate version differs from `prev`, drop `pending`, set `side` to the raw side of the new sample, store it as `prev`, and stop. No event.
2. **Candidate.** If the raw side of the new sample differs from the raw side of `prev`:
   - if `pending` exists, the boat came back before leaving the deadband: drop `pending`;
   - otherwise interpolate and create `pending`:
     ```
     α        = |d₀| / (|d₀| + |d₁|)
     t_cross  = t₀ + round(α · (t₁ − t₀))
     p_cross  = p₀ + α · (p₁ − p₀)
     s        = line_fraction(p_cross)
     v_perp   = |d₁ − d₀| / Δt
     speed    = |p₁ − p₀| / Δt
     ```
3. **Confirm.** If `pending` exists and the new sample is on the new side with `|d| ≥ ε`: set `side` to the new side and, when `0 ≤ s ≤ 1`, emit `LineCrossing`. A confirmed change with `s` outside [0, 1] means the boat passed outside a pin; the side changes silently.

Steps 2 and 3 can both fire on the same sample, so a fast crossing is reported with no delay. A slow one is reported once the bow is 0.5 m clear, still with the interpolated time of the actual crossing.

When the gate changes, the gate version increments, so the first sample under the new geometry only re-seeds the latch.

### 9.2 Crossing quality **[changed]**

```
sigma_time_s = sigma_pos_m / max(v_perp, 0.05)
```

| Tier | Condition |
|---|---|
| `Excellent` | `sigma_time_s ≤ quality_excellent_s` (0.5) |
| `Good` | `sigma_time_s ≤ quality_good_s` (2.0) |
| `Poor` | otherwise |

The tier is forced to `Poor` when the step is longer than `max_crossing_step_s` (10 s), or when the heading source is `Held` or `None` while `bow_offset_m > 0`.

A slow or shallow crossing has a small `v_perp` and so a large timing uncertainty, which reproduces the intent of the old speed and angle thresholds. Both cases in today's `crossing_quality_classification` test keep their tier.

### 9.3 Race state machine **[changed]**

Let `d_bow`, `d_stern` be the signed distances of the two hull ends and `d_hull = max(d_bow, d_stern)`. The hull touches the course side when `d_hull > 0`.

```mermaid
stateDiagram-v2
    [*] --> NoRace
    NoRace --> PreStart: set_race_start(T0)
    PreStart --> Ocs: first fix at or after T0, d_hull at T0 > 0
    PreStart --> AwaitingStart: first fix at or after T0, d_hull at T0 ≤ 0
    Ocs --> AwaitingStart: d_hull ≤ −ε
    AwaitingStart --> Started: In crossing, t ≥ T0
    Started --> Finished: Out crossing on a Finish gate
    Finished --> [*]
```

Rules:

- **Evaluation at T₀.** On the first accepted fix with `t ≥ T₀`, interpolate the bow and stern positions linearly to T₀ between the previous and current samples, and compute `d_hull`. Emit `Ocs { over_by_m: d_hull, sigma_pos_m }` or move to `AwaitingStart`. This runs *before* the crossing detector's events for the same fix are consumed, so a bow that crossed 0.2 s early is OCS, not started.
- **Clearing OCS** uses the half-plane test on the whole hull, not a crossing event, so returning around a pin clears it as well. Emits `OcsCleared`.
- **Started** needs a confirmed `In` crossing between the pins on a `Start` gate with `t_cross ≥ T₀`. `late_by_ms = t_cross − T₀`.
- **Finished** needs a confirmed `Out` crossing between the pins on a `Finish` gate while `Started`. The host switches the gate to the finish line (or changes the role of the same line) when it is the finishing leg; a boat drifting back over the start line right after starting therefore does not finish.
- **Changing the start time** (`set_race_start`) at any point returns to `PreStart` or `NoRace`. This covers postponements and general recalls.
- If the track has a discontinuity (§9.1 step 1) the phase is kept.

Not covered: penalty flags (I, Z, U, black). The triangle formed by the line ends and the first mark, which those rules use, can be added later as a containment test on the same three points.

---

## 10. Engine

### 10.1 API **[changed]**

```rust
impl NavEngine {
    pub fn new(config: EngineConfig) -> Result<Self, ConfigError>;

    pub fn set_gate(&mut self, gate: Option<Gate>) -> Result<(), GateError>;
    pub fn set_race_start(&mut self, start_time_ms: Option<i64>);
    pub fn set_rate_mode(&mut self, mode: RateControlMode);
    pub fn set_boat(&mut self, boat: BoatGeometry) -> Result<(), ConfigError>;

    pub fn push_gps(&mut self, sample: GpsSample);
    pub fn push_imu(&mut self, sample: ImuSample);

    pub fn snapshot(&mut self, now_ms: i64) -> NavSnapshot;
    pub fn poll_event(&mut self) -> Option<NavEvent>;

    pub fn estimate(&self) -> Option<PositionEstimate>;
    pub fn stats(&self) -> EngineStats;
}
```

`push_gps` processing order: validate → predict → gates → update → heading → bow and stern → T₀ evaluation → crossing detector → race state machine → rate controller. Events go into a fixed-capacity queue (32). If the host does not drain it and it fills, the oldest `RateChange` is dropped first; crossing and race events are never dropped before rate events.

The host loop is: feed samples as they arrive; after each `push_gps` drain `poll_event`; call `snapshot` from a 1 Hz (or faster) UI timer.

### 10.2 Snapshot and fix state

`snapshot(now_ms)` extrapolates the last estimate by `Δ = now_ms − last_fix_time` without changing the filter:

- `Δ < 0` is treated as 0.
- Position is extrapolated for at most `max_coast_s` (10 s); velocity is held.
- `sigma_pos_m` grows with the predict equations of §7.3.

| `FixState` | Condition |
|---|---|
| `None` | no fix accepted yet |
| `Fresh` | age ≤ 2 × expected interval (expected = 5 s Low, 1 s Medium and High) |
| `Coasting` | older than that, up to `max_coast_s` |
| `Lost` | older than `max_coast_s`; `eta_s` and `start_prediction` are `None` |

`snapshot` takes `&mut self` only to advance the display smoother and the rate controller's timers.

### 10.3 Rate controller **[changed]**

In `RateControlMode::Manual(r)` the recommendation is `r`. In `Auto`:

**High** when any of:
- distance to the line ≤ `high_rate_distance_m` (150 m),
- ETA ≤ `high_rate_eta_s` (45 s),
- race phase is `Ocs` or `AwaitingStart`,
- race phase is `PreStart` and the start is within `prestart_high_rate_s` (300 s),
- a crossing was emitted in the last 10 s,
- fix state is `Lost` (to recover quickly).

**Medium** when not High and either no gate is set or distance ≤ `medium_rate_distance_m` (500 m).

**Low** otherwise.

Upgrades apply immediately. A downgrade applies only after the lower rate has been indicated continuously for `rate_downgrade_hold_s` (10 s), with the distance thresholds multiplied by 1.2 (180 m, 600 m) while waiting. A change emits `RateChange`.

The recommendation is advisory. The engine works at whatever rate the samples actually arrive, since not every platform lets an app set a fix interval.

### 10.4 Configuration

| Field | Default | Meaning |
|---|---|---|
| `boat.bow_offset_m` | 0.0 | receiver to bow |
| `boat.loa_m` | 10.0 | length overall |
| `max_accuracy_m` | 25.0 | discard worse fixes |
| `max_boat_speed_mps` | 12.0 | kinematic gate |
| `min_meas_sigma_m` | 1.0 | floor on σ_z |
| `fix_correlation_s` | 1.0 | R inflation for fast receivers |
| `process_noise_q` | 0.25 m²/s³ | velocity random walk of 0.5 m/s per √s |
| `yaw_ref_rad_s` | 0.087 (5°/s) | yaw rate at which q doubles |
| `max_q_boost` | 10.0 | cap on the manoeuvre boost |
| `doppler_sigma_mps` | 0.3 | when speed accuracy is not reported |
| `min_doppler_speed_mps` | 0.3 | below this, course is unreliable |
| `reset_after_s` | 3.0 | §7.4 |
| `max_gap_s` | 30.0 | §7.4 |
| `heading_max_age_s` | 2.0 | §7.5 |
| `min_cog_speed_mps` | 1.0 | §7.5 |
| `min_closing_speed_mps` | 0.30 | ETA cut-off |
| `prediction_horizon_s` | 120.0 | §8.4 |
| `display_tau_s` | 2.0 | §8.5 |
| `crossing_deadband_m` | 0.5 | §9.1 |
| `max_crossing_step_s` | 10.0 | §9.2 |
| `quality_excellent_s` / `quality_good_s` | 0.5 / 2.0 | §9.2 |
| `high_rate_distance_m` / `high_rate_eta_s` | 150 / 45 | §10.3 |
| `medium_rate_distance_m` | 500 | §10.3 |
| `prestart_high_rate_s` | 300 | §10.3 |
| `rate_downgrade_hold_s` | 10 | §10.3 |
| `max_coast_s` | 10 | §10.2 |
| `reanchor_distance_m` | 5000 | §7.1 |

`NavEngine::new` rejects non-finite values, non-positive lengths, speeds and times, and `bow_offset_m > loa_m`.

The filter defaults (`process_noise_q`, `fix_correlation_s`, `doppler_sigma_mps`) and quality thresholds are starting values chosen by reasoning, not measurement. They need tuning against recorded sessions (§13, R2).

### 10.5 Error handling

| Situation | Behaviour |
|---|---|
| Invalid or out-of-order sample | Dropped, counted in `EngineStats` |
| Invalid gate or config | `Err`, engine state unchanged |
| No fix for a while | `FixState` degrades (§10.2); filter resets on the next fix after `max_gap_s` |
| Event queue full | §10.1 |
| Any arithmetic edge (zero length, zero Δt) | Guarded; the engine never panics |

---

## 11. Changes to public API from the current code

| Current | v8 |
|---|---|
| `GpsHardware` trait | removed; `NavEvent::RateChange` |
| `ReferencePoint` | `BoatGeometry` |
| `GateTriangle` | `Gate` (adds `role`, renames `inside_mark` to `course_side`) |
| `StartStatus` | `RacePhase` |
| `GateGeometry::from_*` returning `Option` | `Result<_, GateError>` |
| `GateGeometry::project_bow` | `tracking::boat::bow` / `stern` |
| `GateGeometry::check_segment_crossing` | `racing::crossing::CrossingDetector` |
| `SegmentCrossing` | internal to the detector |
| `EngineConfig::ui_ema_alpha` | `display_tau_s` |
| `PositionEstimate::imu_active`, `NavSnapshot::imu_active` | `heading_source`, `yaw_rate_rad_s` |
| `NavSnapshot` line fields | `NavSnapshot::line: Option<LineTracking>` |
| `eta_seconds` | `eta_s` |

The crate is at 0.1.0 with no known consumers, so these are made directly, without deprecation shims.

---

## 12. Test strategy

**Unit tests**, next to the code:

- Projection: round trip; scale against known WGS84 distances at 0°, 45°, 60°; antimeridian wrap; polar origin rejected.
- Kalman: converges on a noiseless constant-velocity track; covariance stays positive; steady-state σ matches the closed form; identical result for x/y-swapped input.
- Validation: each rejection rule, including `NaN` in every field.
- Gate geometry: degenerate gates rejected; signed distance sign for both pin orders; distance beyond each pin.
- ETA and prediction: the two existing tests, plus on-line-outside-pins and after-gun cases.
- Crossing detector: fast crossing emits once; hovering inside the deadband emits nothing; In then Out; passing outside a pin; exact zero; epoch change; gate change.
- Race state machine: every transition in §9.3, plus crossing 0.2 s before and after T₀, OCS cleared around a pin, and start time changed mid-sequence.
- Rate controller: each High condition; downgrade hold; manual override.

**Scenario tests** in `tests/`, using a small track simulator (waypoints and speeds → true track → fixes with seeded noise, rate, dropouts and jumps; the generator is a hand-written LCG, so no dependency):

| Scenario | Pass criterion |
|---|---|
| Straight start at 1, 5, 10 Hz, 2 m noise, 200 seeds | one `Started`; timestamp error σ < 0.3 s (NFR-8) |
| Start 1 s early | `Ocs` with `over_by_m` within 2 σ of truth |
| OCS, dip back, restart | `Ocs`, `OcsCleared`, `Started` in order |
| Luffing on the line for 60 s | no `LineCrossing` while truth stays > 1 m behind |
| 50 m position jump for 2 s | no reset, no crossing |
| 20 s dropout during approach | `Coasting` then `Lost`; clean recovery |
| Tack 5 m from the line with 6 m bow offset | no false crossing with a sensor heading |
| Finish on a separate line 8 km away | re-anchor, one `Finished` |

**Replay tests.** `examples/replay.rs` reads a CSV of recorded samples and prints snapshots and events. Recorded sessions with a known outcome become golden-file regression tests. The log format is one row per sample with the fields of §6.1.

**Property tests** (optional, `proptest` as a dev-dependency): no panic and no `NaN` output for arbitrary finite input; snapshot never mutates the filter estimate.

CI: `cargo fmt --check`, `cargo clippy -- -D warnings`, `cargo test`.

---

## 13. Implementation plan and risks

| Phase | Work | Done when |
|---|---|---|
| 1b | Clean-up of existing code per §2.3 and §11; `math.rs`, `error.rs`, `config.rs`; projection per §7.1 | existing tests pass, new geometry and projection tests pass |
| 2 | Position domain: validation, Kalman, heading | unit tests of §12 pass |
| 3 | Tracking domain: boat points, ETA, prediction; move `geo.rs` to `tracking/gate.rs` | unit tests pass |
| 4 | Racing domain: crossing detector, race state machine | unit tests pass |
| 5 | Engine: API, snapshot, rate controller, event queue; simulator and scenario tests | scenario table passes |
| 6 | Replay example, log format, first field recordings, tuning | defaults confirmed or revised |
| 7 | Host adapters (iOS, Android, external GNSS) — outside this crate | — |

Risks and open questions:

| # | Item | Why it matters | Handling |
|---|---|---|---|
| R1 | Time base | A 1 s offset between the start-signal clock and fix timestamps moves the OCS call by a boat length. Phone system clocks and GNSS time are not guaranteed to agree, and platforms differ in which one a fix timestamp carries | Decide per platform in the adapter and document it; consider letting the user sync the start time to the committee signal |
| R2 | Filter tuning | Defaults are reasoned, not measured | Phase 6 recordings; keep all tunables in `EngineConfig` |
| R3 | Reported accuracy | Platform accuracy figures are not calibrated, and correlated error is only roughly modelled, so `sigma_pos_m` describes short-term precision better than absolute accuracy | Present it in the UI as an indication; validate against a reference receiver |
| R4 | Pin positions | Line accuracy is limited by how the pins were captured; an error there shifts every result | Out of scope for the engine; the UI should show when the pins were set |
| R5 | COG as heading | Without a compass the bow position is degraded in current, leeway and at low speed | Reported through `heading_source`; crossings downgraded to `Poor` when held |
| Q1 | Should `Gate` allow both roles at once for a shared start/finish line? | Saves a host call on windward-leeward courses | Open; current design needs an explicit role switch |
| Q2 | `serde` behind an optional feature for logging and FFI? | Convenience against the zero-dependency rule | Open; an optional feature keeps the default build dependency-free |

Possible later work: fixed-lag smoothing over the last few seconds to refine crossing times after the fact; accelerometer fusion with bias states; penalty-flag triangle rules; a lateral receiver offset.

---

## 14. Glossary

| Term | Meaning |
|---|---|
| COG / SOG | Course and speed over ground |
| Closing speed | Component of velocity toward the line (v7 called it VMG to line) |
| Course side | The side of the start line where the first mark lies |
| ENU | East-North-Up local frame |
| Gun | The start signal, T₀ |
| LOA | Length overall |
| OCS | On course side at the start signal |
| Pin | One end of the line |
| Time to burn | Seconds the boat must lose to arrive at the line exactly at the gun |
