/// GNSS sampling frequency requested from the hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Frequency {
    /// 5000 ms interval (offshore / long race leg)
    Low,
    /// 1000 ms interval (approaching start/finish zone)
    Medium,
    /// Full hardware rate (1 Hz internal phone GPS or 5-10 Hz external GNSS)
    High,
}

impl Frequency {
    /// Interval between fixes in milliseconds, or `None` for the full hardware rate.
    pub fn target_interval_ms(self) -> Option<u64> {
        match self {
            Frequency::Low => Some(5_000),
            Frequency::Medium => Some(1_000),
            Frequency::High => None,
        }
    }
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

    /// True when both coordinates are finite and within the WGS84 range.
    pub fn is_valid(self) -> bool {
        self.lat.is_finite()
            && self.lon.is_finite()
            && self.lat.abs() <= 90.0
            && self.lon.abs() <= 180.0
    }
}

/// Single GNSS fix delivered by the hardware interface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpsSample {
    /// Strict GNSS fix timestamp in Unix epoch milliseconds.
    pub timestamp_ms: i64,
    pub position: LatLon,
    /// Doppler Speed Over Ground in m/s (if provided by GNSS receiver).
    pub speed_mps: Option<f64>,
    /// Course Over Ground in true degrees [0.0, 360.0).
    pub course_deg: Option<f64>,
    /// Compass / AHRS true heading in degrees [0.0, 360.0).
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

/// One item of data delivered by a hardware interface to its registered callback.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GeoAndImuData {
    Gps(GpsSample),
    Imu(ImuSample),
}

impl GeoAndImuData {
    pub fn timestamp_ms(&self) -> i64 {
        match self {
            GeoAndImuData::Gps(s) => s.timestamp_ms,
            GeoAndImuData::Imu(s) => s.timestamp_ms,
        }
    }
}

/// Settings for the position filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoLibSettings {
    /// Discard GPS fixes worse than this horizontal accuracy radius (meters).
    pub max_accuracy_m: f64,
    /// Maximum physically plausible boat burst speed (m/s) used for outlier spike rejection.
    pub max_boat_speed_mps: f64,
}

impl Default for GeoLibSettings {
    fn default() -> Self {
        Self {
            max_accuracy_m: 25.0,
            max_boat_speed_mps: 12.0, // ~23.3 knots
        }
    }
}

impl GeoLibSettings {
    /// True when every value is finite and positive.
    pub fn is_valid(&self) -> bool {
        self.max_accuracy_m.is_finite()
            && self.max_accuracy_m > 0.0
            && self.max_boat_speed_mps.is_finite()
            && self.max_boat_speed_mps > 0.0
    }
}

/// Filtered position handed to the callbacks registered on `GeoLib`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoLibData {
    /// Time this estimate is valid for (Unix epoch milliseconds, GNSS time base).
    pub timestamp_ms: i64,
    /// Filtered receiver position.
    pub position: LatLon,
    /// Filtered Speed Over Ground in m/s.
    pub speed_mps: f64,
    /// Filtered Course Over Ground in true degrees [0.0, 360.0).
    /// Equals `heading_deg` when the boat is not moving.
    pub course_deg: f64,
    /// Best available true heading in degrees: compass / AHRS when supplied, else the course.
    pub heading_deg: f64,
    /// 1-sigma position uncertainty (m).
    pub sigma_pos_m: f64,
    /// 1-sigma speed uncertainty (m/s).
    pub sigma_speed_mps: f64,
    /// True when IMU samples were received within the last 1.5 s.
    pub imu_active: bool,
}
