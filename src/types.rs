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
            SampleRate::High => None, // Unthrottled / fastest available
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
pub trait GpsHardware {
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

/// Defines a start or finish line segment [pin_a, pin_b] and a third mark forming a course triangle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GateTriangle {
    pub pin_a: LatLon,
    pub pin_b: LatLon,
    pub inside_mark: LatLon,
}

/// Single GNSS fix fed into the engine.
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

/// Optional high-rate IMU sample for acceleration prediction and turn detection.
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

/// Direction of a valid line crossing relative to the course triangle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrossingDirection {
    /// Boat bow crossed from outside the triangle into the triangle across [pin_a, pin_b].
    In,
    /// Boat bow crossed from inside the triangle to outside across [pin_a, pin_b].
    Out,
}

/// Emitted whenever the boat bow crosses strictly between pin_a and pin_b.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LineCrossingEvent {
    pub direction: CrossingDirection,
    /// Retroactively interpolated GNSS timestamp (ms) when the bow crossed the line.
    pub timestamp_ms: i64,
    /// Normalized position along the line: 0.0 = pin_a, 1.0 = pin_b.
    pub line_fraction: f64,
    /// Estimated bow speed (m/s) at the moment of crossing.
    pub speed_mps: f64,
}

/// Deterministic 1.0 Hz tactical telemetry snapshot emitted to the UI layer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavSnapshot {
    pub timestamp_ms: i64,
    pub bow_position: LatLon,
    pub receiver_position: LatLon,
    pub sog_mps: f64,
    pub cog_deg: f64,
    pub heading_deg: f64,
    /// Shortest distance (m) to [pin_a, pin_b]: 90° perpendicular when abreast, or distance to nearest buoy outside.
    pub distance_to_line_m: f64,
    /// Signed perpendicular distance (m): < 0 outside triangle, > 0 inside triangle.
    pub signed_cross_track_m: f64,
    /// Smoothed estimated time to arrival (seconds) when closing on the line segment.
    pub eta_seconds: Option<f64>,
    pub active_sample_rate: SampleRate,
    pub imu_active: bool,
}

/// Tunable parameters for filtering, bow offset, and adaptive rate switching.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineConfig {
    /// Distance (meters) from GPS receiver forward to the boat's bow.
    pub bow_offset_m: f64,
    /// Discard GPS fixes worse than this horizontal accuracy radius (meters).
    pub max_accuracy_m: f64,
    /// Maximum physically plausible boat burst speed (m/s) used for outlier spike rejection.
    pub max_boat_speed_mps: f64,
    /// Distance threshold (m) to switch to High sample rate.
    pub high_rate_distance_m: f64,
    /// ETA threshold (s) to switch to High sample rate.
    pub high_rate_eta_s: f64,
    /// Distance threshold (m) to switch from Low to Medium sample rate.
    pub medium_rate_distance_m: f64,
    /// EMA smoothing factor (0.0..=1.0) applied to 1.0 Hz UI SOG and ETA.
    pub ui_ema_alpha: f64,
}

impl Default for EngineConfig {
    fn default() -> Self {
        Self {
            bow_offset_m: 0.0,
            max_accuracy_m: 25.0,
            max_boat_speed_mps: 12.0, // ~23.3 knots
            high_rate_distance_m: 150.0,
            high_rate_eta_s: 45.0,
            medium_rate_distance_m: 500.0,
            ui_ema_alpha: 0.25,
        }
    }
}
