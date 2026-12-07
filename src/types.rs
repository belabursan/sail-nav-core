/// Hardware GPS sampling rate tiers commanded by the engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleRate {
    /// 5000 ms interval (offshore / long race leg)
    Low,
    /// 1000 ms interval (approaching start/finish zone)
    Medium,
    /// Full hardware rate (1 Hz internal phone GPS or 5-10 Hz external GNSS)
    High,
}

impl SampleRate {
    pub fn target_interval_ms(self) -> Option<u64> {
        match self {
            SampleRate::Low => Some(5_000),
            SampleRate::Medium => Some(1_000),
            SampleRate::High => None,
        }
    }
}

/// Controls whether the engine automatically adjusts sampling rate or obeys a manual override.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RateControlMode {
    Auto,
    Manual(SampleRate),
}

/// Hardware abstraction implemented by iOS CoreLocation, Android FusedLocation, or NMEA Bluetooth.
pub trait GpsHardware: Send + 'static {
    fn set_sample_rate(&mut self, rate: SampleRate);
}

/// WGS84 geographic coordinates in decimal degrees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

impl LatLon {
    pub const fn new(lat: f64, lon: f64) -> Self {
        Self { lat, lon }
    }
}

/// Receiver mounting location relative to the boat's bow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ReferencePoint {
    /// Receiver is mounted directly at the bow (0.0 m offset).
    GpsAntenna,
    /// Typical cockpit / companionway phone mounting (default 6.0 m aft of bow).
    Cockpit,
    /// Mast bracket mounting (default 3.5 m aft of bow).
    Mast,
    /// Custom distance in meters forward from receiver to bow.
    Custom(f64),
}

impl ReferencePoint {
    pub fn bow_offset_m(self) -> f64 {
        match self {
            ReferencePoint::GpsAntenna => 0.0,
            ReferencePoint::Cockpit => 6.0,
            ReferencePoint::Mast => 3.5,
            ReferencePoint::Custom(meters) => meters.max(0.0),
        }
    }
}

/// Defines a start or finish line segment [pin_a, pin_b] and a third mark forming a course triangle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GateTriangle {
    pub pin_a: LatLon,
    pub pin_b: LatLon,
    pub inside_mark: LatLon,
}

/// Selects which distinct triangle is currently active for telemetry and crossing detection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveGate {
    Start,
    Finish,
}

/// Opaque handle returned when subscribing to telemetry or crossing callbacks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SubscriptionId(pub u64);

/// Startup configuration passed to `RaceNavRuntime::start`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineSettings {
    /// Telemetry callback delivery interval in milliseconds (default: 1000 ms = 1.0 Hz).
    pub output_interval_ms: u64,
    /// Receiver mounting reference defining forward distance to bow.
    pub reference_point: ReferencePoint,
    /// Distinct start triangle (pin_a, pin_b, first mark).
    pub start_gate: GateTriangle,
    /// Distinct finish triangle (may use identical coordinates to `start_gate` if desired).
    pub finish_gate: GateTriangle,
    /// Initial active gate at startup.
    pub initial_gate: ActiveGate,
    /// Optional scheduled race start timestamp (Unix epoch ms) for OCS & time-to-burn tracking.
    pub race_start_time_ms: Option<i64>,
    /// Maximum time (ms) to wait for the receiver to cross after the bow crosses before confirming.
    pub crossing_confirm_timeout_ms: i64,
    /// Discard GPS fixes worse than this horizontal accuracy radius (meters).
    pub max_accuracy_m: f64,
    /// Maximum physically plausible boat burst speed (m/s) used for outlier spike rejection.
    pub max_boat_speed_mps: f64,
    /// Minimum closing speed (m/s) required to compute a finite ETA.
    pub min_closing_speed_mps: f64,
    /// Distance threshold (m) contributing to High sample rate risk score.
    pub high_rate_distance_m: f64,
    /// ETA threshold (s) contributing to High sample rate risk score.
    pub high_rate_eta_s: f64,
    /// Distance threshold (m) contributing to Medium sample rate risk score.
    pub medium_rate_distance_m: f64,
    /// EMA smoothing factor (0.0..=1.0) applied to UI SOG, VMG, and ETA.
    pub ui_ema_alpha: f64,
}

impl EngineSettings {
    pub fn new(start_gate: GateTriangle, finish_gate: GateTriangle) -> Self {
        Self {
            output_interval_ms: 1_000,
            reference_point: ReferencePoint::Cockpit,
            start_gate,
            finish_gate,
            initial_gate: ActiveGate::Start,
            race_start_time_ms: None,
            crossing_confirm_timeout_ms: 4_000,
            max_accuracy_m: 25.0,
            max_boat_speed_mps: 12.0, // ~23.3 knots
            min_closing_speed_mps: 0.30,
            high_rate_distance_m: 150.0,
            high_rate_eta_s: 45.0,
            medium_rate_distance_m: 500.0,
            ui_ema_alpha: 0.25,
        }
    }
}

/// Single GNSS fix fed into Domain 1 (Position).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsSample {
    /// Strict GNSS fix timestamp in Unix epoch milliseconds.
    pub timestamp_ms: i64,
    pub position: LatLon,
    /// Doppler Speed Over Ground in m/s (if provided by GNSS receiver).
    pub speed_mps: Option<f64>,
    /// Course Over Ground in true degrees [0.0, 360.0).
    pub course_deg: Option<f64>,
    /// Compass / AHRS true heading in degrees [0.0, 360.0) for bow projection.
    pub true_heading_deg: Option<f64>,
    /// Horizontal accuracy radius (68% confidence) in meters. Negative values are invalid.
    pub h_accuracy_m: f64,
}

/// Optional high-rate IMU sample for acceleration prediction and maneuver detection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub timestamp_ms: i64,
    /// Gravity-compensated horizontal acceleration in world ENU frame (East, North) in m/s².
    pub accel_enu_mps2: Option<(f64, f64)>,
    /// Vertical yaw rate in rad/s (positive = clockwise / starboard turn).
    pub yaw_rate_rad_s: Option<f64>,
    /// AHRS true heading in degrees [0.0, 360.0).
    pub true_heading_deg: Option<f64>,
}

/// Output of Domain 1 (Position): velocity-centric filtered state with propagated uncertainty.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PositionEstimate {
    pub timestamp_ms: i64,
    /// Filtered receiver East coordinate (m) in anchored ENU frame.
    pub x_m: f64,
    /// Filtered receiver North coordinate (m) in anchored ENU frame.
    pub y_m: f64,
    /// Primary velocity component East (m/s).
    pub vx_mps: f64,
    /// Primary velocity component North (m/s).
    pub vy_mps: f64,
    /// 1-sigma position uncertainty radius (m) derived from Kalman covariance P.
    pub sigma_pos_m: f64,
    /// 1-sigma speed uncertainty (m/s) derived from Kalman covariance P.
    pub sigma_speed_mps: f64,
    /// Best available true heading (deg) for bow projection (AHRS/Compass or COG fallback).
    pub heading_deg: f64,
    pub imu_active: bool,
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

/// Emitted by Domain 3 (Racing) once a bow crossing is receiver-confirmed.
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

/// Start legality state tracked by Domain 3 (Racing) when `race_start_time_ms` is configured.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StartStatus {
    /// Countdown is still running (`now < race_start_time_ms`).
    PreStart,
    /// Started cleanly on or after `race_start_time_ms` (or dipped back out and re-crossed cleanly).
    ClearStart,
    /// On Course Side: bow was inside the start triangle at `race_start_time_ms` and has not cleared.
    Ocs,
}

/// Tactical start-line prediction emitted by Domain 2 (Tracking) when `race_start_time_ms` is set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartPrediction {
    /// Predicted signed distance (m) to the line at `race_start_time_ms` (+ = over early / OCS, - = clear).
    pub distance_at_gun_m: f64,
    /// Time to burn (s): positive means boat will arrive early and must slow down; negative means late.
    pub time_to_burn_s: Option<f64>,
    /// Predicted GNSS timestamp (ms) when the bow will reach the line at current VMG.
    pub predicted_crossing_time_ms: Option<i64>,
}

/// Periodic tactical telemetry snapshot delivered to registered UI callbacks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavSnapshot {
    pub timestamp_ms: i64,
    pub active_gate: ActiveGate,
    pub bow_position: LatLon,
    pub receiver_position: LatLon,
    pub sog_mps: f64,
    pub cog_deg: f64,
    pub heading_deg: f64,
    /// Velocity Made Good toward the active line (m/s): positive = closing, negative = opening.
    pub vmg_to_line_mps: f64,
    /// Shortest distance (m) to [pin_a, pin_b]: 90° perpendicular when abreast, or nearest buoy outside.
    pub distance_to_line_m: f64,
    /// Signed perpendicular distance (m): < 0 outside triangle, > 0 inside triangle.
    pub signed_cross_track_m: f64,
    /// Smoothed VMG-based ETA (seconds) when closing on the active line segment.
    pub eta_seconds: Option<f64>,
    /// Propagated 1-sigma position uncertainty (m).
    pub sigma_pos_m: f64,
    /// Propagated 1-sigma speed uncertainty (m/s).
    pub sigma_speed_mps: f64,
    pub start_status: Option<StartStatus>,
    pub start_prediction: Option<StartPrediction>,
    pub active_sample_rate: SampleRate,
    pub imu_active: bool,
}
