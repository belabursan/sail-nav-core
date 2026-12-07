// ---

// #### `src/kalman.rs` (Domain 1: Position, Outlier Gating, Uncertainty Propagation & Optional IMU)
// ```rust
use crate::projection::{EnuProjector, Vec2};
use crate::types::{EngineSettings, GpsSample, ImuSample, PositionEstimate};

/// 4-state [x, y, vx, vy] Constant-Velocity / Acceleration-Aided 2D Kalman Filter.
pub struct PositionFilter {
    projector: EnuProjector,
    max_accuracy_m: f64,
    max_boat_speed_mps: f64,

    initialized: bool,
    last_timestamp_ms: i64,
    last_gps_timestamp_ms: i64,

    /// State vector [x, y, vx, vy]
    x: [f64; 4],
    /// 4x4 state covariance matrix P
    p: [[f64; 4]; 4],

    /// Consecutive GPS outlier rejections (resets filter if >= 3)
    consecutive_rejections: u8,

    /// Latest heading & IMU state
    last_heading_deg: Option<f64>,
    last_imu_timestamp_ms: Option<i64>,
    last_yaw_rate_rad_s: Option<f64>,
}

impl PositionFilter {
    pub fn new(projector: EnuProjector, settings: &EngineSettings) -> Self {
        Self {
            projector,
            max_accuracy_m: settings.max_accuracy_m,
            max_boat_speed_mps: settings.max_boat_speed_mps,
            initialized: false,
            last_timestamp_ms: 0,
            last_gps_timestamp_ms: 0,
            x: [0.0; 4],
            p: [[0.0; 4]; 4],
            consecutive_rejections: 0,
            last_heading_deg: None,
            last_imu_timestamp_ms: None,
            last_yaw_rate_rad_s: None,
        }
    }

    pub fn projector(&self) -> &EnuProjector {
        &self.projector
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    /// Integrates optional high-rate IMU acceleration and yaw-rate updates between GPS fixes.
    pub fn update_imu(&mut self, imu: ImuSample) -> Option<PositionEstimate> {
        if let Some(hdg) = imu.true_heading_deg {
            if hdg.is_finite() {
                self.last_heading_deg = Some(hdg.rem_euclid(360.0));
            }
        }
        if let Some(yaw) = imu.yaw_rate_rad_s {
            if yaw.is_finite() {
                self.last_yaw_rate_rad_s = Some(yaw);
            }
        }
        self.last_imu_timestamp_ms = Some(imu.timestamp_ms);

        if !self.initialized || imu.timestamp_ms <= self.last_timestamp_ms {
            return None;
        }

        // Prevent runaway accelerometer drift if GPS has been silent > 3.0 seconds
        let since_gps_ms = imu.timestamp_ms - self.last_gps_timestamp_ms;
        if since_gps_ms > 3_000 {
            return None;
        }

        let dt = (imu.timestamp_ms - self.last_timestamp_ms) as f64 / 1000.0;
        if dt <= 0.0 || dt > 1.0 {
            return None;
        }

        let accel = imu.accel_enu_mps2.unwrap_or((0.0, 0.0));
        self.predict(dt, Some(accel));
        self.last_timestamp_ms = imu.timestamp_ms;

        Some(self.current_estimate(imu.timestamp_ms))
    }

    /// Processes a new GNSS fix with Stage-1 spike rejection and Stage-2 accuracy-weighted Kalman update.
    pub fn update_gps(&mut self, sample: GpsSample) -> Option<PositionEstimate> {
        // Reject invalid or excessively coarse accuracy fixes
        if !sample.h_accuracy_m.is_finite()
            || sample.h_accuracy_m <= 0.0
            || sample.h_accuracy_m > self.max_accuracy_m
        {
            return None;
        }

        if let Some(hdg) = sample.true_heading_deg {
            if hdg.is_finite() {
                self.last_heading_deg = Some(hdg.rem_euclid(360.0));
            }
        }

        let z_pos = self.projector.to_enu(sample.position);
        let z_vel = Self::extract_velocity_measurement(sample);

        if !self.initialized {
            self.reset_to_measurement(sample.timestamp_ms, z_pos, z_vel, sample.h_accuracy_m);
            return Some(self.current_estimate(sample.timestamp_ms));
        }

        // Ignore out-of-order GNSS fixes
        if sample.timestamp_ms <= self.last_gps_timestamp_ms {
            return None;
        }

        let dt_pred = (sample.timestamp_ms - self.last_timestamp_ms).max(0) as f64 / 1000.0;
        let dt_gps = (sample.timestamp_ms - self.last_gps_timestamp_ms) as f64 / 1000.0;

        // Predict forward from last filter timestamp to new GNSS fix timestamp
        let mut x_pred = self.x;
        let mut p_pred = self.p;
        if dt_pred > 0.0 {
            let (xp, pp) = self.compute_prediction(dt_pred, None);
            x_pred = xp;
            p_pred = pp;
        }

        // Stage 1A: Physical Boat Speed Gate
        let innov_x = z_pos.x - x_pred[0];
        let innov_y = z_pos.y - x_pred[1];
        let jump_dist = (innov_x * innov_x + innov_y * innov_y).sqrt();
        let max_allowed_jump = self.max_boat_speed_mps * dt_gps + 2.0 * sample.h_accuracy_m;

        // Stage 1B: Statistical Mahalanobis (NIS) Chi-Square Gate (99% threshold for 2 DOF = 9.21)
        let sigma_pos = sample.h_accuracy_m.max(1.0);
        let r_pos = sigma_pos * sigma_pos;
        let s00 = p_pred[0][0] + r_pos;
        let s01 = p_pred[0][1];
        let s10 = p_pred[1][0];
        let s11 = p_pred[1][1] + r_pos;
        let det_s = s00 * s11 - s01 * s10;

        let nis = if det_s > 1e-12 {
            let inv00 = s11 / det_s;
            let inv01 = -s01 / det_s;
            let inv10 = -s10 / det_s;
            let inv11 = s00 / det_s;
            innov_x * (inv00 * innov_x + inv01 * innov_y)
                + innov_y * (inv10 * innov_x + inv11 * innov_y)
        } else {
            0.0
        };

        if jump_dist > max_allowed_jump || nis > 9.21 {
            self.consecutive_rejections += 1;
            if self.consecutive_rejections >= 3 {
                // Boat legitimately moved after prolonged dropout -> re-anchor state
                self.reset_to_measurement(sample.timestamp_ms, z_pos, z_vel, sample.h_accuracy_m);
                return Some(self.current_estimate(sample.timestamp_ms));
            }
            return None;
        }

        self.consecutive_rejections = 0;
        self.x = x_pred;
        self.p = p_pred;
        self.last_timestamp_ms = sample.timestamp_ms;
        self.last_gps_timestamp_ms = sample.timestamp_ms;

        // Stage 2A: Accuracy-Weighted Position Measurement Update (H = [I_2 | 0_2])
        self.update_position_measurement(z_pos, r_pos);

        // Stage 2B: Doppler Velocity Measurement Update (when speed & course are valid)
        if let Some((vx_meas, vy_meas)) = z_vel {
            let r_vel = (0.35_f64 + 0.05 * sample.h_accuracy_m).powi(2);
            self.update_velocity_measurement(vx_meas, vy_meas, r_vel);
        }

        Some(self.current_estimate(sample.timestamp_ms))
    }

    /// Extrapolates state forward to `now_ms` without mutating filter covariance (for 1 Hz ticks).
    pub fn extrapolate(&self, now_ms: i64) -> Option<PositionEstimate> {
        if !self.initialized {
            return None;
        }
        let dt = ((now_ms - self.last_timestamp_ms).max(0) as f64 / 1000.0).min(5.0);
        let (x_ext, p_ext) = self.compute_prediction(dt, None);
        Some(self.build_estimate(now_ms, x_ext, p_ext))
    }

    fn reset_to_measurement(
        &mut self,
        timestamp_ms: i64,
        pos: Vec2,
        vel: Option<(f64, f64)>,
        h_accuracy_m: f64,
    ) {
        let (vx, vy) = vel.unwrap_or((0.0, 0.0));
        let p_pos = h_accuracy_m.max(1.0).powi(2);
        let p_vel = if vel.is_some() { 0.5 } else { 4.0 };

        self.initialized = true;
        self.last_timestamp_ms = timestamp_ms;
        self.last_gps_timestamp_ms = timestamp_ms;
        self.consecutive_rejections = 0;
        self.x = [pos.x, pos.y, vx, vy];
        self.p = [
            [p_pos, 0.0, 0.0, 0.0],
            [0.0, p_pos, 0.0, 0.0],
            [0.0, 0.0, p_vel, 0.0],
            [0.0, 0.0, 0.0, p_vel],
        ];
    }

    fn predict(&mut self, dt: f64, accel_enu: Option<(f64, f64)>) {
        let (x_next, p_next) = self.compute_prediction(dt, accel_enu);
        self.x = x_next;
        self.p = p_next;
    }

    fn compute_prediction(&self, dt: f64, accel_enu: Option<(f64, f64)>) -> ([f64; 4], [[f64; 4]; 4]) {
        let (ax, ay) = accel_enu.unwrap_or((0.0, 0.0));
        let dt2 = 0.5 * dt * dt;

        let x_pred = [
            self.x[0] + self.x[2] * dt + ax * dt2,
            self.x[1] + self.x[3] * dt + ay * dt2,
            self.x[2] + ax * dt,
            self.x[3] + ay * dt,
        ];

        // Adaptive process noise: widen Q during tacks/gybes detected via yaw rate
        let yaw_rate = self.last_yaw_rate_rad_s.unwrap_or(0.0).abs();
        let sigma_a = if yaw_rate > 0.12 {
            1.4 // Maneuvering / tacking
        } else if accel_enu.is_some() {
            0.35 // IMU-aided straight sailing
        } else {
            0.65 // GPS-only straight sailing
        };
        let q_var = sigma_a * sigma_a;

        let dt3 = dt * dt * dt / 2.0;
        let dt4 = dt * dt * dt * dt / 4.0;
        let dt2_q = dt * dt;

        // F * P * F^T + Q (for constant-velocity F)
        let f = [
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];

        let mut fp = [[0.0; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                for k in 0..4 {
                    fp[i][j] += f[i][k] * self.p[k][j];
                }
            }
        }

        let mut p_pred = [[0.0; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                for k in 0..4 {
                    p_pred[i][j] += fp[i][k] * f[j][k];
                }
            }
        }

        // Add white-noise acceleration process covariance Q
        p_pred[0][0] += dt4 * q_var;
        p_pred[0][2] += dt3 * q_var;
        p_pred[1][1] += dt4 * q_var;
        p_pred[1][3] += dt3 * q_var;
        p_pred[2][0] += dt3 * q_var;
        p_pred[2][2] += dt2_q * q_var;
        p_pred[3][1] += dt3 * q_var;
        p_pred[3][3] += dt2_q * q_var;
        (x_pred, p_pred)
    }

    fn update_position_measurement(&mut self, z_pos: Vec2, r_pos: f64) {
        let y0 = z_pos.x - self.x[0];
        let y1 = z_pos.y - self.x[1];
        let s00 = self.p[0][0] + r_pos;
        let s01 = self.p[0][1];
        let s10 = self.p[1][0];
        let s11 = self.p[1][1] + r_pos;
        let det = s00 * s11 - s01 * s10;
        if det <= 1e-12 {
            return;
        }
        let inv00 = s11 / det;
        let inv01 = -s01 / det;
        let inv10 = -s10 / det;
        let inv11 = s00 / det;
        // K = P * H^T * S^-1 (4x2)
        let mut k = [[0.0; 2]; 4];
        for i in 0..4 {
            k[i][0] = self.p[i][0] * inv00 + self.p[i][1] * inv10;
            k[i][1] = self.p[i][0] * inv01 + self.p[i][1] * inv11;
        }
        for i in 0..4 {
            self.x[i] += k[i][0] * y0 + k[i][1] * y1;
        }
        // P = (I - K * H) * P
        let old_p = self.p;
        for i in 0..4 {
            for j in 0..4 {
                self.p[i][j] = old_p[i][j] - (k[i][0] * old_p[0][j] + k[i][1] * old_p[1][j]);
            }
        }
    }

    fn update_velocity_measurement(&mut self, vx_meas: f64, vy_meas: f64, r_vel: f64) {
        let y0 = vx_meas - self.x[2];
        let y1 = vy_meas - self.x[3];
        let s00 = self.p[2][2] + r_vel;
        let s01 = self.p[2][3];
        let s10 = self.p[3][2];
        let s11 = self.p[3][3] + r_vel;
        let det = s00 * s11 - s01 * s10;
        if det <= 1e-12 {
            return;
        }
        let inv00 = s11 / det;
        let inv01 = -s01 / det;
        let inv10 = -s10 / det;
        let inv11 = s00 / det;
        // K = P * H_v^T * S^-1 (4x2)
        let mut k = [[0.0; 2]; 4];
        for i in 0..4 {
            k[i][0] = self.p[i][2] * inv00 + self.p[i][3] * inv10;
            k[i][1] = self.p[i][2] * inv01 + self.p[i][3] * inv11;
        }
        for i in 0..4 {
            self.x[i] += k[i][0] * y0 + k[i][1] * y1;
        }
        let old_p = self.p;
        for i in 0..4 {
            for j in 0..4 {
                self.p[i][j] = old_p[i][j] - (k[i][0] * old_p[2][j] + k[i][1] * old_p[3][j]);
            }
        }
    }

    fn extract_velocity_measurement(sample: GpsSample) -> Option<(f64, f64)> {
        let speed = sample.speed_mps?;
        let course = sample.course_deg?;
        if !speed.is_finite() || !course.is_finite() || speed < 0.25 {
            return None;
        }
        let dir = Vec2::from_nav_degrees(course);
        Some((dir.x * speed, dir.y * speed))
    }

    fn current_estimate(&self, timestamp_ms: i64) -> PositionEstimate {
        self.build_estimate(timestamp_ms, self.x, self.p)
    }

    fn build_estimate(&self, timestamp_ms: i64, x: [f64; 4], p: [[f64; 4]; 4]) -> PositionEstimate {
        let vel = Vec2::new(x[2], x[3]);
        let cog_deg = if vel.norm() > 0.2 {
            vel.to_nav_degrees()
        } else {
            self.last_heading_deg.unwrap_or(0.0)
        };
        // Prefer true compass/AHRS heading for bow projection when recent/available; fallback to COG
        let heading_deg = self.last_heading_deg.unwrap_or(cog_deg);
        // 1-sigma RMS position and speed uncertainties from covariance diagonal
        let sigma_pos_m = ((p[0][0].max(0.0) + p[1][1].max(0.0)) * 0.5).sqrt();
        let sigma_speed_mps = ((p[2][2].max(0.0) + p[3][3].max(0.0)) * 0.5).sqrt();
        let imu_active = self
            .last_imu_timestamp_ms
            .map(|t| (timestamp_ms - t).abs() <= 1_500)
            .unwrap_or(false);
        PositionEstimate {
            timestamp_ms,
            x_m: x[0],
            y_m: x[1],
            vx_mps: x[2],
            vy_mps: x[3],
            sigma_pos_m,
            sigma_speed_mps,
            heading_deg,
            imu_active,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::LatLon;
    #[test]
    fn rejects_multipath_spike_and_tracks_smoothly() {
        let origin = LatLon::new(55.7000, 13.1000);
        let proj = EnuProjector::new(origin);
        let settings = EngineSettings::new(
            crate::types::GateTriangle {
                pin_a: origin,
                pin_b: origin,
                inside_mark: origin,
            },
            crate::types::GateTriangle {
                pin_a: origin,
                pin_b: origin,
                inside_mark: origin,
            },
        );
        let mut filter = PositionFilter::new(proj, &settings);
        // Boat moving North at 3.0 m/s for 5 seconds
        for sec in 0..5 {
            let pos = proj.to_lat_lon(Vec2::new(0.0, sec as f64 * 3.0));
            let est = filter
                .update_gps(GpsSample {
                    timestamp_ms: sec * 1000,
                    position: pos,
                    speed_mps: Some(3.0),
                    course_deg: Some(0.0),
                    true_heading_deg: Some(0.0),
                    h_accuracy_m: 2.5,
                })
                .unwrap();
            assert!((est.vy_mps - 3.0).abs() < 0.2);
        }
        // Inject a 60m multipath GPS spike at t = 5s -> must be rejected!
        let spike_pos = proj.to_lat_lon(Vec2::new(50.0, 50.0));
        let rejected = filter.update_gps(GpsSample {
            timestamp_ms: 5_000,
            position: spike_pos,
            speed_mps: Some(3.0),
            course_deg: Some(0.0),
            true_heading_deg: Some(0.0),
            h_accuracy_m: 3.0,
        });
        assert!(rejected.is_none());
    }
}
