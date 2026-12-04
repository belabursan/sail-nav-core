# sail-nav-core — Software Design Document

| | |
|---|---|
| Design version | 8.5 (successor to the v7 architecture PDF) |
| Date | 2026-12-04 |
| Code baseline | commit `0b1cfef` (Phase 1: types, projection, gate geometry) |
| Supersedes | `copilot_Sail_Nav_Core_Architecture_v6.pdf`, `google_Sail_Nav_Core_Architecture_v7.pdf` |
| Status | Proposed. Sections marked **[changed]** differ from v7 and need the owner's sign-off. |

This document is written so that a Rust developer can implement the remaining phases without making architectural decisions. Section 2 records what the design review found and what was changed as a result; the rest is the design itself.

---

## 1. Purpose and scope

`sail-nav-core` is a pure-Rust library with one job: to report accurately when a boat crosses a start or finish line, and how it stands relative to that line.

The host configures a line and its triangle, then feeds GNSS fixes (and accelerometer and gyro samples when the device has them). The library returns:

- an event each time the bow crosses the line into the triangle (`In`) or out of it (`Out`), with a sub-sample timestamp. Crossings may follow one another any number of times;
- an event each time the bow enters or leaves the triangle, through any of its three edges. This is separate from the line event and gives the host what it needs to steer the sampling rate: a boat arriving from the course side enters the triangle well before it reaches the line;
- the distance to the line, the speed toward the line, and the ETA, all measured from the bow;
- the filtered position and velocity behind those numbers, with their uncertainty;

Out of scope, by decision of the owner: the logic that chooses the GNSS sampling rate, and all race logic. The host decides which rate applies (for example from its own low, medium and high zones) and sets it on the library; the library passes it to the receiver and works at that rate (§10.3). Start time, countdown, OCS, start and finish decisions, time to burn and similar predictions belong to a higher-level program that will consume this library's events. Also out of scope: UI, wind and polars, routing, NMEA/Signal K parsing, and platform code (CoreLocation, Android location, Bluetooth).

---

## 2. Design review

### 2.1 What is kept from v7

The core ideas are sound and stay as they are:

- three domains with one-way dependencies (the third, Racing, is reduced to Crossing),
- an anchored local East-North frame for all maths,
- a constant-velocity Kalman filter with velocity as the primary state,
- bow-based line geometry,
- closing-speed (VMG-to-line) ETA that returns `None` when sailing parallel,
- retroactive, interpolated crossing timestamps,
- zero runtime dependencies.

### 2.2 Design changes

| # | Area | v7 design | Problem | v8 design |
|---|---|---|---|---|
| D1 | Engine boundary | Engine owns a `GpsHardware` trait object, decides the rate and calls `set_sample_rate` | Decision logic inside the core; no stated clock source | The `GpsHardware` callback is kept, but only as a pass-through for the rate the host sets. Everything else is plain data: samples in, snapshots and events out (§10) |
| D2 | Time | A "1.0 Hz tick" with no stated clock source | A library cannot own a timer; at the Low rate there is no sample for 5 s | Host calls `snapshot(now_ms)`; the engine extrapolates and reports fix age (§10.2) |
| D3 | UI smoothing | EMA (α = 0.25) on SOG, VMG and ETA | An EMA on a countdown lags by (1−α)/α samples: the ETA reads about 3 s late at 1 Hz. An EMA on degrees also breaks at the 359°→0° wrap | No smoothing on ETA or closing speed. Optional display smoothing on the velocity vector only, set as a time constant (§8.4) |
| D4 | Crossing detection | Stateless sign-change test on every step | A boat lingering on the line produces a burst of In/Out events from noise; the exact-zero case can lose an event | Side latch with a small deadband; the timestamp is still interpolated at the true zero crossing (§9.1) |
| D5 | Crossing quality | Three fixed thresholds on σ, speed and angle | Arbitrary and not configurable | One physical number, timing uncertainty σ_t = σ_pos / v_⊥, exposed on the event; the tier is derived from it (§9.2) |
| D6 | Race logic | `StartStatus` (`PreStart`, `ClearStart`, `Ocs`) and `StartPrediction` inside the library | Race logic belongs to a higher-level program (owner decision). The v7 state set was also incomplete | Removed from the library. It reports `In` and `Out` crossings and line metrics; anything about the start time is built on top (§9.3) |
| D7 | Rate control | The engine chooses the sampling rate ("risk score with hysteresis") | The owner steers the rate from the application | No rate logic in the library. The host calls `set_sample_rate`; the library forwards it to the receiver through `GpsHardware` and processes fixes at that rate even if they arrive faster (§10.3) |
| D8 | Bow offset | Presets: Cockpit = 6.0 m, Mast = 3.5 m | Boat-specific numbers baked into the library; 6 m is beyond the bow of a dinghy | One config value, `bow_offset_m`, set by the host (§6.2) |
| D9 | Heading | AHRS heading, else COG | COG is noise at low speed, and a 6 m lever arm amplifies it into metres of bow error | Explicit source priority with a speed threshold and hold; the source is reported (§7.5) |
| D10 | Kalman details | Q unspecified; reset after 3 rejections; R = σ² | Not implementable as written; at 10 Hz three rejections is 0.3 s, so a brief glitch resets the filter onto the glitch; high-rate receivers get unearned trust | Full equations, time-based reset, R inflated for correlated fixes (§7.3–7.4) |
| D11 | Filter structure | Generic 4×4 Kalman | More code and maths than needed | Isotropic filter: both axes share one 3×3 covariance, no matrix inversion (§7.3) |
| D12 | IMU acceleration | World-frame acceleration drives the prediction step | Kept, because the library also targets devices with a good accelerometer. As specified it had no defence against sensor bias (1° of tilt error ≈ 0.17 m/s²) and no rule for fixes that arrive later than the IMU samples around them | Acceleration is fused with an estimated bias per axis, integrated between fixes from a sample buffer, and falls back to the plain model when samples are missing (§7.3, §7.6) |
| D13 | Input validation | Accuracy range check | `NaN` passes every `<`/`>` check and would poison the filter permanently | Explicit finiteness and range validation at ingest (§7.2) |
| D14 | Discontinuities | Not addressed | A filter reset or gate edit between two steps creates a fake crossing | Track epoch and gate version; no crossing is evaluated across either (§9.1) |
| D15 | Projection | Sphere with equatorial radius; origin fixed forever | East scale is 0.2 % off at 56° N (north scale 0.7 % off at the equator); no longitude wrap; a far-away finish line cannot be handled | WGS84 radii of curvature at the origin, wrapped Δlon, defined re-anchoring (§7.1) |
| D16 | Snapshot shape | Line fields always present | Meaningless when no gate is set | Line fields grouped in `Option<LineTracking>` (§6.5) |
| D17 | Triangle | The triangle only selects the inside of the line; nothing reports entering or leaving it | A boat approaching the line from the course side is not noticed until it is within the distance threshold, which is late for raising the sampling rate before a finish | Separate `Triangle` enter/exit event and an `in_triangle` flag, for the host's rate logic (§9.4, §10.3) |

### 2.3 Findings in the existing code

These are small and local. None has been changed yet. On the baseline commit, with cargo 1.100.1, the five existing tests pass and `cargo clippy --all-targets` is clean; `cargo fmt --check` fails on the indentation at `src/projection.rs:22`. The four findings marked *(reproduced)* were confirmed with throwaway tests that are not part of the repository.

| Location | Finding | Action |
|---|---|---|
| `src/main.rs` | "Hello, world" binary in a library crate | Remove; add `examples/replay.rs` later |
| `Cargo.toml:5` | Description promises Kalman filtering that does not exist yet | Fine once Phase 2 lands |
| `src/geo.rs:180-186` | `d0 == 0` matches neither branch, so In at exactly zero followed by a retreat loses the Out event *(reproduced)* | Replaced by the side latch (D4) |
| `src/geo.rs:198` | Doc says "strictly between" the pins, code is inclusive | Keep inclusive, fix the doc |
| `src/geo.rs:119-121` | ETA returns `Some(0.0)` whenever the bow is on the infinite line, even far outside the pins or moving away *(reproduced)* | Remove the special case |
| `src/geo.rs:148-149` | `predict_start` still produces values after the gun | `predict_start` and `StartPrediction` leave the library (D6) |
| `src/geo.rs:93` | `project_bow` is an associated function of `GateGeometry` but has nothing to do with gates | Move to `tracking` |
| `src/geo.rs:227-233` | Quality thresholds hard-coded | Replaced by D5 |
| `src/geo.rs:21-23` | `pin_a`, `pin_b`, `inside_mark` are `pub` while values derived from them are private; mutating a pin desynchronises the geometry | Make private, add getters |
| `src/geo.rs:42,50` | Degenerate-gate thresholds are 1 mm and 1 µm; failure is an untyped `None`. A 2 mm line is accepted *(reproduced)* | 1 m minimums, `Result<_, GateError>` |
| `src/projection.rs:3` | Single spherical radius | D15 |
| `src/projection.rs:86` | Δlon not wrapped; a point 200 m east across the antimeridian projects to x = −40 000 km *(reproduced)* | D15 |
| `src/projection.rs:17-25` | `add`/`sub` with a lint suppression | Implement `Add`, `Sub`, `Neg`, `Mul<f64>` |
| `src/types.rs:30` | `GpsHardware` trait | Keep as is |
| `src/types.rs:92` | Negative accuracy as an "invalid" sentinel | Validate at ingest (D13) |
| `src/types.rs:49-69` | `ReferencePoint` presets | Replace (D8) |
| `src/types.rs:226` | `ui_ema_alpha` depends on the tick rate | Replace with `display_tau_s` (D3) |
| Tests | Five unit tests; nothing covers crossing direction, bow projection or degenerate gates | §12 |

---

## 3. Requirements

### 3.1 Functional

| ID | Requirement |
|---|---|
| FR-1 | Accept GNSS fixes at any rate from 0.2 Hz to 20 Hz and IMU samples up to 100 Hz. The IMU is optional. |
| FR-2 | Reject invalid, implausible and outlier fixes without corrupting state. |
| FR-3 | Produce a filtered position, velocity and 1-σ uncertainty for each accepted fix. |
| FR-4 | Compute the bow position from the receiver position, heading and bow offset. |
| FR-5 | For the configured line: shortest distance to the line segment, signed cross-track distance, closing speed and ETA. |
| FR-6 | Emit one event per line crossing, `In` or `Out`, with interpolated timestamp, position along the line, speed and timing uncertainty. Repeated crossings each produce an event. |
| FR-6b | Emit an event when the bow enters or leaves the triangle, naming the edge it passed through. |
| FR-7 | Accept the sampling rate (Low, Medium, High) from the host at any time, forward it to the receiver through a callback, and process fixes no faster than that rate. |
| FR-8 | Provide a snapshot for any requested time, extrapolating from the last fix and reporting its age. |
| FR-9 | Allow the line to change at any moment without resetting the filter. |

### 3.2 Non-functional

| ID | Requirement |
|---|---|
| NFR-1 | No runtime dependencies. `std` only. Dev-dependencies are allowed for tests. |
| NFR-2 | No I/O, no clock reads, no threads, no global state inside the library. The only call out of the library is `GpsHardware::set_sample_rate`. |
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
    H[Host: GNSS / IMU adapters,<br/>sampling-rate logic,<br/>race logic, UI, timer] -->|GpsSample, ImuSample| E
    H -->|set_gate, set_sample_rate, snapshot now| E
    subgraph E[NavEngine]
        direction LR
        P[Position<br/>validate, project,<br/>Kalman, heading] -->|PositionEstimate| T[Tracking<br/>bow, distance,<br/>closing speed, ETA]
        T -->|bow track| R[Crossing<br/>line and triangle<br/>latches, interpolation]
        R --> Q[Event queue]
    end
    E -->|NavSnapshot| H
    E -->|NavEvent| H
    E -->|GpsHardware::set_sample_rate| G[GNSS receiver adapter]
```

Dependency rule: `math`/`projection` ← `position` ← `tracking` ← `crossing` ← `engine`. Nothing depends upward. Position knows nothing about the line; Tracking and Crossing contain no filtering; nothing in the library knows about race time or decides the sampling rate; it only applies the rate it is given.

### 4.2 Module layout

```
src/
  lib.rs            re-exports
  types.rs          public data types (§6)
  config.rs         EngineConfig and its validation
  error.rs          ConfigError, GateError
  math.rs           Vec2 with operator traits
  projection.rs     EnuProjector
  position/
    mod.rs          PositionFilter: the Position domain facade
    validate.rs     sample validation and kinematic gate
    kalman.rs       isotropic filter with acceleration and bias
    imu.rs          acceleration ring buffer and integration
    heading.rs      heading source selection
  tracking/
    mod.rs          bow projection, LineTracking
    gate.rs         GateGeometry (today's geo.rs, minus bow, quality and start-prediction code)
  crossing.rs       side latch, line and triangle detectors, quality
  engine/
    mod.rs          NavEngine
    events.rs       fixed-capacity event queue
examples/replay.rs  replays a recorded log through the engine
tests/              scenario tests and a track simulator
```

---

## 5. Conventions

- **Units.** SI throughout, shown by field suffix: `_m`, `_mps`, `_s`, `_ms`, `_deg`, `_rad_s`. The UI converts to knots.
- **Local frame.** `x` = East, `y` = North, metres, relative to the projector origin.
- **Bearings.** Degrees true, clockwise from North, in [0, 360).
- **Signed cross-track distance.** Positive on the triangle side of the line ("inside"), negative on the other side ("outside").
- **Time.** `i64` milliseconds since the Unix epoch. All timestamps passed to the engine (fix times, IMU times, `now_ms`) must share one time base. Aligning them is the host adapter's job (§13, risk R1).
- **Uncertainty.** `sigma_pos_m` is the 1-σ error per axis, which is also the 1-σ error along any direction, including the line normal.

---

## 6. Data model

Types not listed here (`LatLon`, `GateTriangle`, `SampleRate`, `GpsHardware`, `CrossingDirection`, `CrossingQuality`) stay as they are in `types.rs`. New public enums and config structs are `#[non_exhaustive]`.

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
    pub accel_enu_mps2: Option<(f64, f64)>, // gravity-compensated, (East, North)
}
```

The adapter rotates acceleration into the East-North frame and removes gravity; the engine does no attitude estimation. The adapter also maps platform sentinels (for example a negative speed or course on iOS) to `None`, and converts magnetic heading to true.

### 6.2 Line and bow offset **[changed]**

The line is the existing `GateTriangle { pin_a, pin_b, inside_mark }`, unchanged. The crossing line is the segment from `pin_a` to `pin_b`. `inside_mark` is the third corner of the triangle and decides which side of the line is "inside".

Two things are monitored and reported separately:

- **The line.** `In` means the bow crossed the segment from the outside to the triangle side; `Out` means the reverse (§9.1).
- **The triangle.** `Entered` and `Exited` report the bow passing through any of the three edges (§9.4).

Crossing the line `In` between the pins therefore produces both a line event and a triangle `Entered` event.

Validation (`GateError`): all coordinates finite and in range; line length ≥ 1 m; `inside_mark` at least 1 m from the infinite line.

The receiver-to-bow distance is one configuration value, `EngineConfig::bow_offset_m` (≥ 0, metres along the centreline). It replaces `ReferencePoint`.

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
    pub accel_active: bool,    // acceleration was used in the last predict step
    pub epoch: u32,            // increments on every filter reset or re-anchor
}
```

### 6.4 Events

```rust
pub struct LineCrossingEvent {
    pub direction: CrossingDirection,  // In or Out
    pub timestamp_ms: i64,       // interpolated
    pub line_fraction: f64,      // 0.0 = pin_a, 1.0 = pin_b
    pub speed_mps: f64,          // bow speed over the crossing step
    pub sigma_time_s: f64,       // new
    pub quality: CrossingQuality,
}

pub enum ResetReason { OutlierStreak, LongGap, ReAnchor }

pub enum TriangleTransition { Entered, Exited }

pub enum TriangleEdge {
    Line,     // pin_a – pin_b
    SideA,    // pin_a – inside_mark
    SideB,    // pin_b – inside_mark
}

pub struct TriangleEvent {
    pub transition: TriangleTransition,
    pub timestamp_ms: i64,       // interpolated
    pub edge: TriangleEdge,      // the edge the bow passed through
}

pub enum NavEvent {
    LineCrossing(LineCrossingEvent),
    Triangle(TriangleEvent),
    TrackReset { timestamp_ms: i64, reason: ResetReason },
}
```

### 6.5 Line metrics and snapshot **[changed]**

```rust
pub struct LineTracking {
    pub distance_to_line_m: f64,       // shortest distance to the segment
    pub signed_cross_track_m: f64,     // to the infinite line; > 0 inside
    pub closing_speed_mps: f64,        // speed toward the line; positive = approaching
    pub eta_s: Option<f64>,
    pub in_triangle: bool,             // latched state of §9.4
}

pub enum FixState { None, Fresh, Coasting, Lost }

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
    pub accel_active: bool,
    pub line: Option<LineTracking>,    // None when no line is set
    pub sample_rate: SampleRate,       // as last set by the host
}
```

`LineTracking` is available two ways: in `NavSnapshot` for any requested time, and from `NavEngine::line_tracking()` for the time of the last accepted fix.

`StartStatus` and `StartPrediction` are removed from the library (D6).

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

Accuracy is better than 0.1 % within 5 km of the origin, which covers any start or finish area. Further out, values are still good enough for deciding the sampling rate.

**Origin.** Set once, at whichever comes first: the midpoint of the first gate, or the first valid fix.

**Re-anchoring.** When `set_gate` receives a gate whose midpoint is more than `reanchor_distance_m` (5 km) from the origin, the engine creates a new projector at that midpoint and translates the filter position: `p' = new.to_enu(old.to_lat_lon(p))`. Velocity and covariance are unchanged. The epoch increments and `TrackReset { reason: ReAnchor }` is emitted.

### 7.2 Sample validation **[changed]**

A fix is discarded before it reaches the filter when any of these holds:

1. Any used field is not finite.
2. |lat| > 90 or |lon| > 180.
3. `h_accuracy_m` ≤ 0 or > `max_accuracy_m`.
4. `timestamp_ms` ≤ the last accepted fix time (duplicate or out of order).
5. It arrives sooner than the set sampling rate allows (§10.3). This is normal operation, counted separately as `throttled`.

Doppler is used only when `speed_mps` and `course_deg` are both present and finite, with speed in [0, 2·`max_boat_speed_mps`]. A bad Doppler pair does not invalidate the position.

Rejections are counted in `EngineStats` (per reason) rather than raised as events.

### 7.3 Kalman filter **[changed]**

Each axis (East, North) has the state `[p, v, b]`: position, velocity and accelerometer bias. Process and measurement noise are the same on both axes, so the axes never couple and share a single symmetric 3×3 covariance `P` (six scalars). Every measurement update is scalar, so there is no matrix inversion. Indices below: 0 = p, 1 = v, 2 = b.

The filter's time advances only when a fix is processed. Acceleration samples are buffered and integrated over the interval between two fixes (§7.6), which avoids having to rewind the filter when a fix arrives with a timestamp older than IMU samples already received.

**Initialise** from the first valid fix: position = fix; velocity = Doppler if valid, else zero; bias = 0; `P = diag(σ_z², p_v0, accel_bias_sigma0²)` with `p_v0 = r_v` when Doppler is valid, else `(max_boat_speed_mps / 2)²`.

**Predict** over Δt seconds. Inputs per axis are the integrated acceleration terms `Δv_a`, `Δp_a` from §7.6, and a flag `c` that is 1 when acceleration is active for this interval and 0 otherwise (in which case `Δv_a = Δp_a = 0`):

```
p += v·Δt + Δp_a − c·b·Δt²/2
v += Δv_a − c·b·Δt

F = | 1   Δt   −c·Δt²/2 |        Q = | q·Δt³/3   q·Δt²/2   0       |
    | 0   1    −c·Δt    |            | q·Δt²/2   q·Δt      0       |
    | 0   0     1       |            | 0         0         q_b·Δt  |

P = F·P·Fᵀ + Q
```

`q` and `q_b` are chosen in §7.6. When `c` changes from 1 to 0, set `P[0][2]` and `P[1][2]` (and their mirrors) to zero, so that the bias estimate is frozen while acceleration is not in use.

**Scalar update** on state index `j` with noise variance `r` and a two-component innovation `ν` (one component per axis):

```
S = P[j][j] + r
K = P[·][j] / S                  column j of P, a 3-vector
for each axis:  [p, v, b] += K · ν_axis
P = P − K · P[j][·]              row j of P
```

**Position update** (`j = 0`) with the projected fix `z`:

```
σ_z = max(h_accuracy_m, min_meas_sigma_m)
r   = σ_z² · max(1, fix_correlation_s / Δt_fix)      Δt_fix = time since last accepted fix
ν   = z − (p_east, p_north)
d²  = |ν|² / (P[0][0] + r)                           gate, §7.4
```

The `fix_correlation_s` factor stops a 10 Hz receiver from being trusted √10 more than a 1 Hz one. Consecutive fixes from a consumer receiver share most of their error, so they are not independent measurements.

**Velocity update** (`j = 1`) when Doppler is valid and speed ≥ `min_doppler_speed_mps`:

```
z_v = speed · (sin course, cos course)
r   = max(speed_accuracy_mps, 0.1)²      or  doppler_sigma_mps²  when not reported
ν   = z_v − (v_east, v_north)
skip this update if |ν|² / (P[1][1] + r) > 9.21
```

**Outputs:** `sigma_pos_m = sqrt(P[0][0])`, `sigma_speed_mps = sqrt(P[1][1])`.

After every update, re-symmetrise `P`, clamp its diagonal to a small positive floor (1e-9), and clamp each bias component to ±`accel_bias_max_mps2`.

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

`push_imu` validates the sample (finite values; |acceleration| ≤ `max_accel_mps2`), stores the latest yaw rate and heading with their timestamps, and appends any acceleration to a fixed ring buffer of 512 samples. It does not run the filter.

**Yaw rate** raises the process noise during manoeuvres, when the motion model is weakest. It is treated as zero when older than 1 s:

```
boost = min(1 + (|yaw_rate| / yaw_ref_rad_s)², max_q_boost)
```

**Acceleration** is used for the predict step over an interval `(t₀, t₁]` when all of these hold; otherwise that interval uses the plain constant-velocity model (`c = 0`):

- `accel_fusion` is enabled in the configuration,
- the buffer holds samples covering the interval, with no gap longer than `imu_max_gap_s` (0.25 s) between consecutive samples or to either end of the interval,
- the interval is no longer than `accel_max_interval_s` (2 s), so that a long gap is never bridged by integrating the accelerometer.

Integration treats the acceleration as constant from each sample to the next. With sample `i` applying for `δᵢ` seconds within the interval (Σδᵢ = Δt), per axis:

```
Δv_a = 0,  Δp_a = 0
for each sample i in time order:
    Δp_a += Δv_a·δᵢ + aᵢ·δᵢ²/2
    Δv_a += aᵢ·δᵢ
```

Samples older than the last processed fix are discarded from the buffer after each fix.

**Noise selection:**

| | `q` | `q_b` |
|---|---|---|
| Acceleration active | `accel_noise_q` | `accel_bias_q · boost` |
| Not active | `process_noise_q · boost` | 0 |

With acceleration active, manoeuvres are measured rather than guessed, so `q` only has to cover sensor noise and is much smaller. The bias, however, is mostly fixed to the device and therefore rotates in the East-North frame when the boat turns; the yaw boost on `q_b` lets the estimate follow.

**Bias.** The bias state absorbs slowly varying error in the supplied acceleration: mounting tilt, residual gravity from attitude error, sensor offset. It becomes observable through the position and Doppler updates within some tens of seconds. Until then its initial variance (`accel_bias_sigma0`) keeps the filter from over-trusting the accelerometer.

**Snapshot extrapolation** (§10.2) uses the buffered samples newer than the last fix in the same way, so that the state shown between fixes reflects acceleration that has already been measured.

The ETA still extrapolates at constant velocity. Acceleration improves it indirectly, through a velocity estimate that reacts sooner and lags less; projecting a momentary acceleration tens of seconds ahead would make it worse.

---

## 8. Tracking domain

### 8.1 Bow position

```
h   = unit vector of heading
bow = receiver + bow_offset_m · h
```

With `HeadingSource::None`, the bow equals the receiver position.

### 8.2 Line geometry

As implemented today in `geo.rs`: line vector `L = pin_b − pin_a`, inward unit normal `n` (perpendicular to `L`, pointing to `inside_mark`).

```
signed_cross_track(p)  = (p − pin_a) · n
line_fraction(p)       = (p − pin_a) · L / |L|²
distance_to_segment(p) = | p − (pin_a + clamp(line_fraction, 0, 1) · L) |
```

`distance_to_segment` is the perpendicular distance when the bow is abreast of the line, and the distance to the nearer pin otherwise.

For the triangle, each of the three edges gets an inward unit normal in the same way (pointing to the opposite corner), and:

```
e_line(p), e_a(p), e_b(p) = signed distance from each edge, positive toward the interior
triangle_margin(p)        = min(e_line, e_a, e_b)
```

`triangle_margin` is positive inside the triangle, zero on its boundary and negative outside. `e_line` is the same value as `signed_cross_track`.

### 8.3 Closing speed and ETA

Uses the bow position and the *receiver* velocity `v` from the filter. The bow's own velocity includes a rotation term (yaw rate × lever arm, over 1 m/s in a tack) that must not be extrapolated.

```
d       = signed_cross_track(bow)
v_close = (v · n) if d ≤ 0 else −(v · n)
eta     = |d| / v_close      when v_close > min_closing_speed_mps
                             and line_fraction(bow + v·eta) ∈ [−0.05, 1.05]
        = None               otherwise
```

`v_close` is the speed toward the line from whichever side the bow is on: positive when approaching, negative when moving away, near zero when sailing parallel. The ETA is `None` when the boat is not closing or its straight-line path misses the segment.

### 8.4 Display smoothing **[changed]**

`sog_mps` and `cog_deg` in the snapshot come from a low-pass filtered velocity vector:

```
α = 1 − exp(−Δt / display_tau_s)
v_disp += α · (v − v_disp)
```

Smoothing the vector avoids the 359°→0° problem. Setting `display_tau_s = 0` disables it. Nothing else in the snapshot is smoothed; the Kalman filter is the only filter on distance, closing speed and ETA.

---

## 9. Crossing domain

### 9.1 Crossing detector **[changed]**

The detector runs once per accepted fix, on the bow point. It holds:

- `prev`: the previous bow sample (time, position, signed distance `d`, σ, epoch, gate version),
- `side`: the latched side, `Outside` or `Inside`,
- `pending`: at most one candidate crossing.

Raw side of a sample: `Inside` when `d ≥ 0`, else `Outside`. With `ε = crossing_deadband_m` (0.5 m):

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

When the line is changed with `set_gate`, the gate version increments, so the first sample under the new geometry only re-seeds the latch.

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

### 9.3 Repeated crossings and what the host builds on them

Every confirmed crossing of the segment produces one event, and directions alternate: `In`, `Out`, `In`, … A boat sailing along the line and weaving over it produces an event for each real crossing, with no limit on how many or how close together.

What the deadband removes is only the flicker caused by position noise while the bow sits within `crossing_deadband_m` of the line: without it, a boat holding station on the line would generate several events per second that correspond to no movement. A crossing shallower than the deadband on both sides (the bow goes less than 0.5 m over and comes back) is treated as not having crossed. Setting `crossing_deadband_m = 0` turns the latch into a plain sign test and reports every sign change of the filtered track.

The library keeps no memory of crossings beyond the latch. A higher-level program can derive race decisions from the event stream and the snapshot, for example:

- started: the first `In` event whose `timestamp_ms` is at or after the start signal;
- over early: `signed_cross_track_m > 0` at the start signal, or an `In` event shortly before it with no `Out` since;
- finished: the first crossing in the finishing direction on the finish line.

### 9.4 Triangle detector **[changed]**

The triangle detector is the same latch as §9.1, applied to `triangle_margin` (§8.2) instead of the signed distance to the line. It runs on every accepted fix, shares the epoch and gate-version rule (step 1), and uses the same deadband.

- The latched state is `in_triangle`. A sample is raw-inside when `triangle_margin ≥ 0`.
- When the raw state changes between two samples, a candidate is created with `α = |m₀| / (|m₀| + |m₁|)` and `t = t₀ + round(α · (t₁ − t₀))`, where `m` is the margin. The edge reported is the one with the smallest signed distance at the outside sample of the pair, which is the edge the bow is beyond.
- The candidate is confirmed, the state latched and `Triangle` emitted once a sample on the new side has `|margin| ≥ crossing_deadband_m`. A return before that drops the candidate.
- After a discontinuity the state is re-seeded from the new sample without an event; `in_triangle` in the snapshot still shows the result.

The margin is not linear in time near a corner, so the interpolated timestamp is slightly less exact than a line-crossing timestamp. That is acceptable: the event is information for the host's rate logic, and timing decisions should use `LineCrossing`.

At the Low rate the bow is sampled every 5 s, so an entry is noticed up to 5 s after it happens, and a boat that cuts across a narrow corner between two samples is not noticed at all. Line events are not affected as long as the host raises the rate on entry and near the line (§10.3).

When both detectors fire on the same fix, `LineCrossing` is queued before `Triangle`.

---

## 10. Engine

### 10.1 API **[changed]**

```rust
impl NavEngine {
    pub fn new(config: EngineConfig) -> Result<Self, ConfigError>;

    pub fn set_gate(&mut self, gate: Option<GateTriangle>) -> Result<(), GateError>;
    pub fn set_hardware(&mut self, hardware: Option<Box<dyn GpsHardware + Send>>);
    pub fn set_sample_rate(&mut self, rate: SampleRate);

    pub fn push_gps(&mut self, sample: GpsSample);
    pub fn push_imu(&mut self, sample: ImuSample);

    pub fn poll_event(&mut self) -> Option<NavEvent>;
    pub fn snapshot(&mut self, now_ms: i64) -> NavSnapshot;

    pub fn line_tracking(&self) -> Option<LineTracking>;   // at the last accepted fix
    pub fn estimate(&self) -> Option<PositionEstimate>;
    pub fn stats(&self) -> EngineStats;
}
```

Typical use:

```rust
let mut engine = NavEngine::new(EngineConfig { bow_offset_m: 6.0, ..Default::default() })?;
engine.set_gate(Some(GateTriangle { pin_a, pin_b, inside_mark }))?;
engine.set_hardware(Some(Box::new(my_receiver_adapter)));   // implements GpsHardware

// whenever the platform delivers data
engine.push_imu(imu_sample);          // optional
engine.push_gps(gps_sample);
while let Some(event) = engine.poll_event() {
    match event {
        NavEvent::LineCrossing(c) => { /* c.direction, c.timestamp_ms, ... */ }
        NavEvent::Triangle(t)     => { /* t.transition, t.edge */ }
        _ => {}
    }
}

// the application's own zone logic decides the rate; the library applies it
engine.set_sample_rate(SampleRate::Low);    // forwarded to the receiver via GpsHardware

// from a UI timer
let snap = engine.snapshot(now_ms);
if let Some(line) = snap.line { /* line.distance_to_line_m, line.closing_speed_mps, line.eta_s */ }
```

`push_gps` processing order: validate → throttle → predict → gates → update → heading → bow → line metrics → line detector → triangle detector. Events go into a fixed-capacity queue (32). If the host does not drain it and it fills, the oldest `Triangle` or `TrackReset` is dropped first; line-crossing events are dropped only when nothing else is left to drop.

### 10.2 Snapshot and fix state

`snapshot(now_ms)` extrapolates the last estimate by `Δ = now_ms − last_fix_time` without changing the filter:

- `Δ < 0` is treated as 0.
- Position is extrapolated for at most `max_coast_s` (10 s). Buffered acceleration newer than the last fix is applied under the rules of §7.6; otherwise velocity is held.
- `sigma_pos_m` grows with the predict equations of §7.3.

| `FixState` | Condition |
|---|---|
| `None` | no fix accepted yet |
| `Fresh` | age ≤ 2 × expected interval (expected interval from the rate set by the host: 5 s Low, 1 s Medium and High) |
| `Coasting` | older than that, up to `max_coast_s` |
| `Lost` | older than `max_coast_s`; `eta_s` is `None` |

`snapshot` takes `&mut self` only to advance the display smoother.

### 10.3 Sampling rate **[changed]**

The library does not decide the sampling rate. The application does, for example from low, medium and high zones of its own, and calls `set_sample_rate`. The library then does two things with it.

**1. It forwards the rate to the receiver.** The existing trait is kept:

```rust
pub trait GpsHardware {
    fn set_sample_rate(&mut self, rate: SampleRate);
}
```

The host registers an implementation with `set_hardware` (iOS, Android, external receiver, or a test double). The library calls it:

- from inside `set_sample_rate`, when the rate differs from the current one;
- once from `set_hardware`, with the current rate, so a newly attached receiver is brought in line.

It is never called from `push_gps`, `push_imu` or `snapshot`. With no hardware registered, `set_sample_rate` only changes the library's own behaviour. The rate before the first call is `High`.

**2. It processes fixes at that rate, whatever rate they arrive at.** A receiver may ignore the request or be unable to slow down. The library therefore throttles at ingest, so its behaviour is the same on every platform:

| Rate | Interval | A fix is processed when |
|---|---|---|
| `Low` | 5000 ms | at least 4500 ms after the last processed fix |
| `Medium` | 1000 ms | at least 900 ms after the last processed fix |
| `High` | none | always |

The 10 % allowance keeps a receiver that delivers at exactly the interval, with timing jitter, from losing every other fix. Times are fix timestamps, not arrival times. A throttled fix is dropped before the filter: it produces no estimate, no line metrics and no events, and is counted in `EngineStats::throttled`.

A rate change takes effect with the next fix. Going to a faster rate never waits for the old interval to run out.

Consequences the application should know:

- Line metrics and events are produced once per processed fix, so at `Low` the library responds every 5 s. `snapshot` can still be called at any time and extrapolates in between (§10.2).
- A crossing that happens at `Low` is still detected, at the first processed fix after it, and its timestamp is interpolated across a 5 s step. The interpolation assumes a straight, steady path over that gap, so the timestamp is coarse. Where crossing times matter, the zone around the line should be `High`.
- Acceleration is not fused at `Low`, because the fix interval exceeds `accel_max_interval_s` (§7.6). Heading and yaw rate from the IMU are still used.
- `FixState` uses the same interval as its expected fix spacing (§10.2).

What the library offers the application for its zone logic, besides the boat position itself: `LineTracking::distance_to_line_m`, `eta_s`, `in_triangle`, and the `Triangle` and `LineCrossing` events.

### 10.4 Configuration

| Field | Default | Meaning |
|---|---|---|
| `bow_offset_m` | 0.0 | receiver to bow |
| `max_accuracy_m` | 25.0 | discard worse fixes |
| `max_boat_speed_mps` | 12.0 | kinematic gate |
| `min_meas_sigma_m` | 1.0 | floor on σ_z |
| `fix_correlation_s` | 1.0 | R inflation for fast receivers |
| `process_noise_q` | 0.25 m²/s³ | without acceleration: velocity random walk of 0.5 m/s per √s |
| `accel_fusion` | true | use acceleration when samples are supplied |
| `accel_noise_q` | 0.01 m²/s³ | with acceleration: residual velocity random walk of 0.1 m/s per √s |
| `accel_bias_sigma0` | 0.3 m/s² | initial bias uncertainty |
| `accel_bias_q` | 1e-4 m²/s⁵ | bias random walk of 0.01 m/s² per √s |
| `accel_bias_max_mps2` | 1.0 | clamp on the bias estimate |
| `max_accel_mps2` | 10.0 | discard larger acceleration samples |
| `imu_max_gap_s` | 0.25 | largest tolerated gap between acceleration samples |
| `accel_max_interval_s` | 2.0 | longest fix interval bridged with acceleration |
| `yaw_ref_rad_s` | 0.087 (5°/s) | yaw rate at which q doubles |
| `max_q_boost` | 10.0 | cap on the manoeuvre boost |
| `doppler_sigma_mps` | 0.3 | when speed accuracy is not reported |
| `min_doppler_speed_mps` | 0.3 | below this, course is unreliable |
| `reset_after_s` | 3.0 | §7.4 |
| `max_gap_s` | 30.0 | §7.4 |
| `heading_max_age_s` | 2.0 | §7.5 |
| `min_cog_speed_mps` | 1.0 | §7.5 |
| `min_closing_speed_mps` | 0.30 | ETA cut-off |
| `display_tau_s` | 2.0 | §8.4 |
| `crossing_deadband_m` | 0.5 | §9.1 |
| `max_crossing_step_s` | 10.0 | §9.2 |
| `quality_excellent_s` / `quality_good_s` | 0.5 / 2.0 | §9.2 |
| `max_coast_s` | 10 | §10.2 |
| `reanchor_distance_m` | 5000 | §7.1 |

`NavEngine::new` rejects non-finite values, a negative `bow_offset_m`, and non-positive thresholds, speeds and times (`display_tau_s` and `crossing_deadband_m` may be zero).

The filter defaults (`process_noise_q`, the `accel_*` values, `fix_correlation_s`, `doppler_sigma_mps`) and quality thresholds are starting values chosen by reasoning, not measurement. They need tuning against recorded sessions (§13, R2).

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
| `RateControlMode` | removed; the host chooses the rate and calls `NavEngine::set_sample_rate`, which forwards it through `GpsHardware` |
| `EngineConfig::high_rate_distance_m`, `high_rate_eta_s`, `medium_rate_distance_m` | removed with the rate logic |
| `ReferencePoint` | `EngineConfig::bow_offset_m` |
| `StartStatus`, `StartPrediction`, `GateGeometry::predict_start` | removed; race logic moves to the higher-level program |
| `GateGeometry::from_*` returning `Option` | `Result<_, GateError>` |
| `GateGeometry::project_bow` | `tracking::bow` |
| `GateGeometry::check_segment_crossing` | `crossing::CrossingDetector` |
| `SegmentCrossing` | internal to the detector |
| `EngineConfig::ui_ema_alpha` | `display_tau_s` |
| `PositionEstimate::imu_active`, `NavSnapshot::imu_active` | `accel_active`, plus `heading_source` and `yaw_rate_rad_s` |
| `NavSnapshot` line fields | `NavSnapshot::line: Option<LineTracking>` |
| `vmg_to_line_mps`, `eta_seconds` | `closing_speed_mps`, `eta_s` |

`GateTriangle`, `LatLon`, `SampleRate`, `GpsHardware`, `CrossingDirection` and `CrossingQuality` are unchanged. The crate is at 0.1.0 with no known consumers, so the changes are made directly, without deprecation shims.

---

## 12. Test strategy

**Unit tests**, next to the code:

- Projection: round trip; scale against known WGS84 distances at 0°, 45°, 60°; antimeridian wrap; polar origin rejected.
- Kalman: converges on a noiseless constant-velocity track; covariance stays symmetric and positive; steady-state σ matches the closed form; identical result for x/y-swapped input.
- Acceleration: a constant-acceleration track is followed with less velocity lag than without; a constant 0.2 m/s² bias is estimated to within 0.05 m/s² in 60 s; a sample gap or a long fix interval falls back to the plain model; a fix timestamped before already-buffered IMU samples gives the same result as in-order delivery.
- Validation: each rejection rule, including `NaN` in every field.
- Line geometry: degenerate lines rejected; signed distance sign for both pin orders; distance beyond each pin.
- Closing speed and ETA: the existing parallel-sailing test, plus on-the-line-outside-the-pins, moving away, and approaching from inside.
- Crossing detector: fast crossing emits once; hovering inside the deadband emits nothing; In then Out then In; passing outside a pin; exact zero; epoch change; line change; deadband of zero.
- Triangle detector: enter and exit through each of the three edges with the right `edge`; hovering on an edge inside the deadband emits nothing; line `In` between the pins gives `LineCrossing` then `Triangle`; re-seed after a line change.
- Sampling rate: the hardware callback is called once per change and once on registration, never otherwise; 10 Hz input at `Low` gives one processed fix per 5 s and at `Medium` one per second; 1 Hz input with ±50 ms jitter at `Medium` loses no fix; a change to a faster rate applies to the next fix; `FixState` thresholds follow the rate.

**Scenario tests** in `tests/`, using a small track simulator (waypoints and speeds → true track → fixes with seeded noise, rate, dropouts and jumps; the generator is a hand-written LCG, so no dependency):

| Scenario | Pass criterion |
|---|---|
| Straight crossing at 1, 5, 10 Hz, 2 m noise, 200 seeds | exactly one `In`; timestamp error σ < 0.3 s (NFR-8) |
| In, back out, in again, 10 s apart | `In`, `Out`, `In` in order, each timestamp within NFR-8 |
| Weaving along the line, true track crossing 6 times by ±3 m | 6 events, alternating |
| Holding station 1 m outside the line for 60 s, 2 m noise | no events while the true bow stays outside; documented residual rate otherwise |
| Passing 5 m outside a pin | no line event |
| 5 Hz input throughout; approach from the far mark with the rate set to `Low`, 1.5 km triangle; the test sets `High` on `Triangle Entered`; finish across the line | processed fixes 5 s apart until the entry; `Triangle Entered` (side edge) within 5 s of the true entry; hardware double received `Low` then `High`; one `Out` within NFR-8 |
| 50 m position jump for 2 s | no reset, no crossing |
| 20 s dropout during approach | `Coasting` then `Lost`; clean recovery |
| Tack 5 m from the line with 6 m bow offset | no false crossing with a sensor heading |
| Line moved to a position 8 km away | re-anchor, then one crossing |
| Acceleration from rest to 4 m/s over 8 s toward the line, with and without 50 Hz acceleration | ETA error during the acceleration is smaller with acceleration fused |
| Same crossing, accelerometer with 0.3 m/s² bias that rotates through a tack | crossing timestamp error stays within NFR-8 |

**Replay tests.** `examples/replay.rs` reads a CSV of recorded samples and prints snapshots and events. Recorded sessions with a known outcome become golden-file regression tests. The log format is one row per sample with the fields of §6.1.

**Property tests** (optional, `proptest` as a dev-dependency): no panic and no `NaN` output for arbitrary finite input; `In` and `Out` events always alternate within one epoch and gate version, and so do `Entered` and `Exited`.

CI: `cargo fmt --check`, `cargo clippy -- -D warnings`, `cargo test`.

---

## 13. Implementation plan and risks

| Phase | Work | Done when |
|---|---|---|
| 1b | Clean-up of existing code per §2.3 and §11; `math.rs`, `error.rs`, `config.rs`; projection per §7.1 | existing tests pass (minus the removed start prediction), new geometry and projection tests pass |
| 2 | Position domain: validation, Kalman with acceleration and bias, IMU buffer, heading | unit tests of §12 pass |
| 3 | Tracking domain: bow, line metrics; move `geo.rs` to `tracking/gate.rs` | unit tests pass |
| 4 | Line and triangle detectors | unit tests pass |
| 5 | Engine: API, snapshot, event queue; simulator and scenario tests | scenario table passes |
| 6 | Replay example, log format, first field recordings, tuning | defaults confirmed or revised |
| 7 | Host adapters and the higher-level race program — outside this crate | — |

Risks and open questions:

| # | Item | Why it matters | Handling |
|---|---|---|---|
| R1 | Time base | Fix and IMU timestamps must share a clock for acceleration to be integrated over the right interval. Separately, the higher-level program will compare crossing timestamps with a start signal; a 1 s offset between those clocks is a boat length | Adapter aligns IMU and fix clocks and documents which clock crossing timestamps are in |
| R2 | Filter tuning | Defaults are reasoned, not measured | Phase 6 recordings; keep all tunables in `EngineConfig` |
| R3 | Reported accuracy | Platform accuracy figures are not calibrated, and correlated error is only roughly modelled, so `sigma_pos_m` describes short-term precision better than absolute accuracy | Treat it as an indication; validate against a reference receiver |
| R4 | Pin positions | Crossing accuracy is limited by how the pins were captured; an error there shifts every result | Outside the engine; the host should record when and how the pins were set |
| R5 | COG as heading | Without a compass the bow position is degraded in current, leeway and at low speed | Reported through `heading_source`; crossings downgraded to `Poor` when held |
| R6 | Acceleration quality | The engine trusts the adapter's gravity removal and frame rotation. On a heeling, pitching boat a poor attitude solution produces errors larger and faster than the bias state can follow | `accel_fusion` can be switched off per device; the bias clamp and the fallback rules limit the damage; compare runs with and without acceleration on recorded sessions |
| R7 | Noise on the line | With metre-level GNSS noise, a boat holding station within about a metre of the line can still produce crossings that did not happen. The deadband reduces this but cannot remove it | Each event carries `sigma_time_s` and `quality` so the consumer can judge; measure the residual rate in the station-holding scenario |
| Q2 | `serde` behind an optional feature for logging and FFI? | Convenience against the zero-dependency rule | Open; an optional feature keeps the default build dependency-free |

Possible later work: fixed-lag smoothing over the last few seconds to refine crossing times after the fact; a lateral receiver offset; several lines monitored at once.

---

## 14. Glossary

| Term | Meaning |
|---|---|
| COG / SOG | Course and speed over ground |
| Closing speed | Component of velocity toward the line (v7 called it VMG to line) |
| ENU | East-North-Up local frame |
| In / Out | Crossing the line into the triangle / out of it |
| Entered / Exited | The bow passing into or out of the triangle through any edge |
| Inside | The side of the line on which `inside_mark` lies |
| Pin | One end of the line |
| Triangle | `pin_a`, `pin_b` and `inside_mark` |
