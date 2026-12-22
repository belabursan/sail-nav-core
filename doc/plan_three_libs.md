# Plan: three libraries from sail-nav-core

Source of truth: the graphs in `doc/vision/`. Code baseline: branch `next_step`, which still holds the original single crate.
Work branch: `three-libs`.

## 1. Goal

Three Rust libraries that can be used separately:

| Consumer needs | Uses |
|---|---|
| A clean, filtered position | `geo-lib` |
| Also line crossings and distance/ETA to a line | `tracking-lib` (brings `geo-lib` with it) |
| Also start-clock logic (OCS, time to burn) | `racing-lib` (brings both) |

Each outer library wraps the inner one, as in `overview.png`. A consumer talks
only to the outermost library it needs, and can still register for the inner
libraries' callbacks through it.

## 2. Layout

```
sail-nav-core/
  Cargo.toml        workspace root
  geo-lib/          GeoLib + HW interface + dummy HW
  tracking-lib/     TrackingLib
  racing-lib/       RacingLib
  sim-app/          binary: dummy HW + a consumer that prints every callback (not built yet)
  doc/
```

Dependencies: `sim-app` → `racing-lib` → `tracking-lib` → `geo-lib`. No external crates.

## 3. Decisions taken

| Topic | Decision |
|---|---|
| Split | Tracking holds all geometry. Racing holds only what needs the race clock. |
| Execution | Synchronous, no threads. The HW callback drives the whole chain in one call. |
| Frequency | Auto by default, manual override with `set_frequency`. |
| GeoLib output | Filtered lat/lon, speed, course, heading, plus 1-sigma uncertainties. |
| Port | Straight port of today's behaviour first, v8.5 improvements afterwards. |
| Names | `geo-lib`, `tracking-lib`, `racing-lib`. |
| Manual testing | One `sim-app` binary; automated tests inside each library. |
| Pace | Stop after every step for review. No commits unless asked. |

## 4. What each library contains

### geo-lib

- From today's code: `projection.rs`, `kalman.rs`, `LatLon`, `GpsSample`, `ImuSample`, `SampleRate` (renamed `Frequency`).
- New: `HwInterface` trait (`register_callback`, `set_frequency`), `GeoAndImuData`, `GeoLibSettings`, `GeoLibData`, the `GeoLib` facade, and `DummyHw` + `BoatSim` for simulated live data.
- Interface: `new(settings)`, `register_callback`, `start(hw)`, `stop()`, `update(settings)`, `set_frequency(freq)`.
- Knows nothing about lines or races. Its local meter frame is anchored at the first valid fix and is not exposed in `GeoLibData`.

### tracking-lib

- From today's code: `geo.rs` without `predict_start`; crossing detection (bow crossing, receiver confirmation, retroactive timestamp) from `racing.rs`; line metrics, EMA and auto-rate from `tracking.rs`.
- Settings: `GeoLibSettings`, start triangle, finish triangle, `bow_offset_m`, active gate, `output_interval_ms`, crossing timeout, ETA and rate thresholds, EMA alpha.
- Callback: `TrackingEvent`, either a line crossing (In/Out) or line metrics (distance, signed cross-track, speed toward the line, ETA, bow position).
- Interface as in the graph, plus `register_geo_data_cb` pass-through.
- Its own local frame is anchored at the start-line midpoint, as today.

### racing-lib

- From today's code: `StartStatus` (PreStart / ClearStart / Ocs), `StartPrediction`, snapshot assembly.
- Settings: `TrackingLibSettings` (which carries `output_interval_ms`), `race_start_time_ms`.
- Callback: `RacingEvent`: a start/finish line crossing, a start status change, or the periodic snapshot (line metrics plus start status, time to burn, distance at gun, time to start).
- The start status is decided at the first metrics at or after the start signal; when they arrive up to 5 s late, the bow position is projected back to the signal.
- No geometry code: distance at gun and time to burn are arithmetic on the tracking metrics.
- Holds the frequency at High around the start gun when frequency is in auto mode.

### sim-app

A small binary that builds a `BoatSim` scenario, feeds it through `DummyHw`,
and prints every callback. It grows with the libraries: v1 GeoLib only,
v2 with tracking, v3 the full chain with a start sequence.

## 5. Behaviour that changes in the port

- **Snapshots follow fixes.** Today a timer emits a snapshot every `output_interval_ms`. Without threads a snapshot is emitted when data arrives, at most once per interval. `GeoLib::extrapolate(now_ms)` is available for a consumer that wants a value between fixes.
- **Bow offset** is one value in meters instead of the `ReferencePoint` presets.
- **Cancelled bow dip.** In the old code a bow dip that reversed was cancelled, but the same step was then reported as an `Out` crossing one fix later. `tracking-lib` reports nothing for a cancelled dip.
- **Tests have no sleeps.** They run synchronously against `DummyHw`.

## 6. Steps

Every step ends with `cargo test --workspace` green.

### Phase A: geo-lib (done)

| # | Step |
|---|---|
| A1 | Workspace entry in the root `Cargo.toml`; `geo-lib` crate skeleton |
| A2 | `LatLon`, `Vec2`, `EnuProjector` with their tests |
| A3 | Input types, `Frequency`, `HwInterface`, `GeoLibSettings`, `GeoLibData` |
| A4 | Kalman filter port with spike-rejection and IMU tests |
| A5 | `GeoLib` facade |
| A6 | `DummyHw` and `BoatSim`; tests that drive GeoLib with simulated live data |

### Phase B: tracking-lib (done)

| # | Step |
|---|---|
| B1 | Gate types and `GateGeometry` with its tests |
| B2 | Crossing detector |
| B3 | Line metrics, EMA, auto/manual frequency |
| B4 | `TrackingLib` facade; scenario tests ported: outside the pins, false bow dip, pin update and start→finish, adaptive rate |

### Phase C: racing-lib (done)

| # | Step |
|---|---|
| C1 | Start status and start prediction as pure functions with tests |
| C2 | `RacingLib` facade; OCS dip-start scenario test |

### Phase D: sim-app and clean-up

| # | Step |
|---|---|
| D1 | `sim-app` with the full chain and a start sequence (open) |
| D2 | Remove the old `src/`, `tests/` and root package (done) |

### Phase E: v8.5 improvements

Items from `doc/software_design_document.md` (branch `design-v8`) that fit this
design, each as its own step after the port. IDs refer to section 2.2 of that
document.

| ID | Change | Library | Fits? |
|---|---|---|---|
| D13 | Validate every input field for NaN and range | geo-lib | Yes |
| D15 | WGS84 radii, longitude wrap, re-anchoring | geo-lib | Yes |
| D10 | Kalman: specified Q, time-based reset, R inflated for fast receivers | geo-lib | Yes |
| D11 | Isotropic filter, no matrix inversion | geo-lib | Yes |
| D12 | Accelerometer bias state and sample buffer | geo-lib | Yes |
| D9 | Heading source priority (sensor, course, held), reported in the data | geo-lib | Yes |
| D7 (part) | Process fixes no faster than the set frequency | geo-lib | Yes |
| D2 | Output for a requested time with fix age and fix state | geo-lib, racing-lib | Yes, as a pull method next to the callbacks |
| — | `TrackReset` notification and track epoch | geo-lib | Yes |
| D4 | Side latch with deadband instead of bow-then-receiver confirmation | tracking-lib | Yes; replaces the confirmation logic, needs your sign-off |
| D5 | Crossing quality from timing uncertainty `sigma_time_s` | tracking-lib | Yes |
| D14 | No crossing evaluated across a filter reset or gate change | tracking-lib | Yes |
| D17 | Triangle enter/exit event through any edge | tracking-lib | Yes; this is the "Triangle in/out event" in `data_flow.png` |
| D16 | Line metrics optional when no gate is set | tracking-lib | Yes |
| D3 | No smoothing on ETA; display smoothing on the velocity vector only | tracking-lib | Yes |
| D8 | `bow_offset_m` | tracking-lib | Already in the port |
| D6 | Race logic out of the core library | racing-lib | Already satisfied: it is its own library |
| §2.3 | Small code findings (exact-zero crossing, ETA on the infinite line, gate minimums, private pins) | tracking-lib | Yes |
| D1, D7 | No rate decision in the library | — | No: you chose auto with manual override |
| §10.1 | Polled event queue instead of callbacks | — | No: the vision uses callbacks |
| NFR-4 | No heap allocation after start | — | Partly: callbacks are boxed; the data path can still be allocation-free |

Suggested order: D13, D15, D9, D10–D12 (geo-lib), then D14, D4, D5, D17 (tracking-lib).
