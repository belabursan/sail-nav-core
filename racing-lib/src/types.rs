use tracking_lib::{GateTriangle, LineCrossingEvent, LineMetrics, TrackingLibSettings};

/// Start legality, tracked when `race_start_time_ms` is set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StartStatus {
    /// Countdown is still running (`now < race_start_time_ms`).
    PreStart,
    /// Started cleanly on or after `race_start_time_ms` (or dipped back out after being OCS).
    ClearStart,
    /// On Course Side: bow was inside the start triangle at `race_start_time_ms` and has not cleared.
    Ocs,
}

/// Tactical start-line prediction, available while the start gate is active
/// and `race_start_time_ms` is set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartPrediction {
    /// Predicted signed distance (m) to the line at `race_start_time_ms` (+ = over early / OCS, - = clear).
    pub distance_at_gun_m: f64,
    /// Time to burn (s): positive means boat will arrive early and must slow down; negative means late.
    pub time_to_burn_s: Option<f64>,
    /// Predicted GNSS timestamp (ms) when the bow will reach the line at current VMG.
    pub predicted_crossing_time_ms: Option<i64>,
}

/// Periodic race snapshot: the line metrics plus what the race clock adds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RacingLibData {
    /// Distance, VMG, ETA and positions from the inner TrackingLib.
    pub line: LineMetrics,
    /// `None` when no start time is set.
    pub start_status: Option<StartStatus>,
    /// `None` when no start time is set or the finish gate is active.
    pub start_prediction: Option<StartPrediction>,
    /// Seconds until the start signal; negative after it. `None` when no start time is set.
    pub time_to_start_s: Option<f64>,
}

/// What `RacingLib` delivers to its callbacks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RacingEvent {
    /// The bow crossed the active start or finish line. Delivered as soon as it is confirmed.
    LineCrossed(LineCrossingEvent),
    /// The start status changed, for example to `Ocs` at the start signal.
    StartStatusChanged(StartStatus),
    /// Race snapshot, at most once per `tracking.output_interval_ms`.
    Snapshot(RacingLibData),
}

/// Settings for `RacingLib`. `RacingLibSettings::new` fills in the defaults.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RacingLibSettings {
    /// Settings passed on to the inner TrackingLib (and through it to GeoLib).
    pub tracking: TrackingLibSettings,
    /// Scheduled start signal (Unix epoch ms, GNSS time base). `None` = no race clock.
    pub race_start_time_ms: Option<i64>,
}

impl RacingLibSettings {
    pub fn new(start_gate: GateTriangle, finish_gate: GateTriangle) -> Self {
        Self {
            tracking: TrackingLibSettings::new(start_gate, finish_gate),
            race_start_time_ms: None,
        }
    }
}
