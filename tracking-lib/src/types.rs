use geo_lib::{Frequency, GeoLibSettings, LatLon};

/// Defines a start or finish line segment [pin_a, pin_b] and a third mark forming a course triangle.
///
/// In real life the start and the finish triangle can be the same.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GateTriangle {
    pub pin_a: LatLon,
    pub pin_b: LatLon,
    /// First mark (start) or last mark (finish): decides which side of the line is "inside".
    pub inside_mark: LatLon,
}

/// Selects which triangle is currently used for metrics and crossing detection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveGate {
    Start,
    Finish,
}

/// Direction of a valid line crossing relative to the active course triangle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrossingDirection {
    /// Boat bow crossed from outside the triangle into the triangle across [pin_a, pin_b].
    In,
    /// Boat bow crossed from inside the triangle to outside across [pin_a, pin_b].
    Out,
}

/// Confidence tier of a detected line crossing based on GPS uncertainty, speed, and crossing angle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrossingQuality {
    Excellent,
    Good,
    Poor,
}

/// Emitted once a bow crossing of the active line is confirmed by the receiver following it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LineCrossingEvent {
    pub gate: ActiveGate,
    pub direction: CrossingDirection,
    /// Retroactively interpolated GNSS timestamp (ms) when the bow crossed the line.
    pub timestamp_ms: i64,
    /// Normalized position along the line: 0.0 = pin_a, 1.0 = pin_b.
    pub line_fraction: f64,
    /// Estimated bow speed (m/s) at the moment of crossing.
    pub speed_mps: f64,
    /// Confidence classification for this crossing event.
    pub quality: CrossingQuality,
}

/// Periodic snapshot of the boat relative to the active line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LineMetrics {
    pub timestamp_ms: i64,
    pub active_gate: ActiveGate,
    pub bow_position: LatLon,
    pub receiver_position: LatLon,
    /// Smoothed Speed Over Ground (m/s).
    pub sog_mps: f64,
    pub cog_deg: f64,
    pub heading_deg: f64,
    /// Smoothed Velocity Made Good toward the active line (m/s): positive = closing, negative = opening.
    pub vmg_to_line_mps: f64,
    /// Shortest distance (m) from the bow to [pin_a, pin_b]: perpendicular when abreast, or to the nearest pin.
    pub distance_to_line_m: f64,
    /// Signed perpendicular distance (m): < 0 outside triangle, > 0 inside triangle.
    pub signed_cross_track_m: f64,
    /// Smoothed VMG-based ETA (seconds) when closing on the active line segment.
    pub eta_seconds: Option<f64>,
    /// Unsmoothed velocity component toward the triangle side of the line (m/s).
    /// `signed_cross_track_m + inward_speed_mps * t` predicts the signed distance `t` seconds ahead.
    pub inward_speed_mps: f64,
    /// Unsmoothed ETA (seconds), for predictions that must not lag.
    pub raw_eta_seconds: Option<f64>,
    /// Propagated 1-sigma position uncertainty (m).
    pub sigma_pos_m: f64,
    /// Propagated 1-sigma speed uncertainty (m/s).
    pub sigma_speed_mps: f64,
    /// The GNSS frequency currently requested from the hardware.
    pub frequency: Frequency,
    pub imu_active: bool,
}

/// What `TrackingLib` delivers to its callbacks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrackingEvent {
    /// The bow crossed the active line. Delivered as soon as it is confirmed.
    Crossing(LineCrossingEvent),
    /// Line metrics, at most once per `output_interval_ms`.
    Metrics(LineMetrics),
}

/// Who chooses the GNSS sampling frequency.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrequencyMode {
    /// The library chooses from distance and ETA to the active line.
    Auto,
    /// The consumer chose this frequency; the library does not change it.
    Manual(Frequency),
}

/// Settings for `TrackingLib`. `TrackingLibSettings::new` fills in the defaults.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackingLibSettings {
    /// Settings passed on to the inner GeoLib.
    pub geo: GeoLibSettings,
    /// Start triangle (pin_a, pin_b, first mark).
    pub start_gate: GateTriangle,
    /// Finish triangle (may be identical to `start_gate`).
    pub finish_gate: GateTriangle,
    pub active_gate: ActiveGate,
    /// Distance in meters from the receiver forward to the bow.
    pub bow_offset_m: f64,
    /// Line metrics are delivered at most this often (GNSS time). 0 = on every update.
    pub output_interval_ms: u64,
    /// Maximum time (ms) to wait for the receiver to cross after the bow crosses before confirming.
    pub crossing_confirm_timeout_ms: i64,
    /// Minimum closing speed (m/s) required to compute a finite ETA.
    pub min_closing_speed_mps: f64,
    /// Auto frequency: High within this distance (m) of the line.
    pub high_rate_distance_m: f64,
    /// Auto frequency: High when the ETA (s) is at most this.
    pub high_rate_eta_s: f64,
    /// Auto frequency: Medium within this distance (m) of the line, Low beyond.
    pub medium_rate_distance_m: f64,
    /// EMA smoothing factor (0.0..=1.0) applied to SOG, VMG, and ETA in the metrics.
    pub ui_ema_alpha: f64,
}

impl TrackingLibSettings {
    pub fn new(start_gate: GateTriangle, finish_gate: GateTriangle) -> Self {
        Self {
            geo: GeoLibSettings::default(),
            start_gate,
            finish_gate,
            active_gate: ActiveGate::Start,
            bow_offset_m: 0.0,
            output_interval_ms: 1_000,
            crossing_confirm_timeout_ms: 4_000,
            min_closing_speed_mps: 0.30,
            high_rate_distance_m: 150.0,
            high_rate_eta_s: 45.0,
            medium_rate_distance_m: 500.0,
            ui_ema_alpha: 0.25,
        }
    }

    /// Checks everything except the gate shapes, which need a projection.
    pub(crate) fn check_values(&self) -> Result<(), &'static str> {
        if !self.geo.is_valid() {
            return Err("Invalid GeoLibSettings: values must be finite and positive");
        }
        let gates = [self.start_gate, self.finish_gate];
        if gates
            .iter()
            .any(|g| !g.pin_a.is_valid() || !g.pin_b.is_valid() || !g.inside_mark.is_valid())
        {
            return Err("Gate coordinates must be finite and within range");
        }
        if !self.bow_offset_m.is_finite() || self.bow_offset_m < 0.0 {
            return Err("bow_offset_m must be finite and not negative");
        }
        let positive = [
            self.min_closing_speed_mps,
            self.high_rate_distance_m,
            self.high_rate_eta_s,
            self.medium_rate_distance_m,
        ];
        if positive.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err("Speed, distance and ETA thresholds must be finite and positive");
        }
        if self.crossing_confirm_timeout_ms < 0 {
            return Err("crossing_confirm_timeout_ms must not be negative");
        }
        if !self.ui_ema_alpha.is_finite() {
            return Err("ui_ema_alpha must be finite");
        }
        Ok(())
    }
}
