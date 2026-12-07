// ---

// #### `src/tracking.rs` (Domain 2: Spatial Metrics, VMG-Based ETA, EMA Smoothing & Risk-Scored Rate)
// ```rust
use crate::geo::GateGeometry;
use crate::projection::{EnuProjector, Vec2};
use crate::types::{
    ActiveGate, EngineSettings, GateTriangle, NavSnapshot, PositionEstimate, RateControlMode,
    SampleRate, StartStatus,
};

/// Domain 2: Computes boat-to-line spatial metrics, VMG-based ETA, UI EMA smoothing,
/// and risk-scored adaptive GPS sampling rates.
pub struct TrackingDomain {
    start_gate: GateGeometry,
    finish_gate: GateGeometry,
    active_gate: ActiveGate,
    rate_mode: RateControlMode,
    current_sample_rate: SampleRate,
    last_crossing_ms: Option<i64>,

    // EMA state for 1 Hz tactical UI outputs
    ema_sog: Option<f64>,
    ema_vmg: Option<f64>,
    ema_eta: Option<f64>,
}

impl TrackingDomain {
    pub fn new(
        start_triangle: GateTriangle,
        finish_triangle: GateTriangle,
        initial_gate: ActiveGate,
        projector: &EnuProjector,
    ) -> Result<Self, &'static str> {
        let start_gate = GateGeometry::from_triangle(start_triangle, projector)
            .ok_or("Invalid degenerate start gate triangle")?;
        let finish_gate = GateGeometry::from_triangle(finish_triangle, projector)
            .ok_or("Invalid degenerate finish gate triangle")?;

        Ok(Self {
            start_gate,
            finish_gate,
            active_gate: initial_gate,
            rate_mode: RateControlMode::Auto,
            current_sample_rate: SampleRate::High,
            last_crossing_ms: None,
            ema_sog: None,
            ema_vmg: None,
            ema_eta: None,
        })
    }

    pub fn active_gate(&self) -> ActiveGate {
        self.active_gate
    }

    pub fn active_geometry(&self) -> &GateGeometry {
        match self.active_gate {
            ActiveGate::Start => &self.start_gate,
            ActiveGate::Finish => &self.finish_gate,
        }
    }

    pub fn set_active_gate(&mut self, gate: ActiveGate) {
        if self.active_gate != gate {
            self.active_gate = gate;
            // Reset ETA smoothing when switching between start and finish triangles
            self.ema_eta = None;
        }
    }

    pub fn update_start_gate(
        &mut self,
        triangle: GateTriangle,
        projector: &EnuProjector,
    ) -> Result<(), &'static str> {
        self.start_gate = GateGeometry::from_triangle(triangle, projector)
            .ok_or("Invalid degenerate start gate triangle")?;
        if self.active_gate == ActiveGate::Start {
            self.ema_eta = None;
        }
        Ok(())
    }

    pub fn update_finish_gate(
        &mut self,
        triangle: GateTriangle,
        projector: &EnuProjector,
    ) -> Result<(), &'static str> {
        self.finish_gate = GateGeometry::from_triangle(triangle, projector)
            .ok_or("Invalid degenerate finish gate triangle")?;
        if self.active_gate == ActiveGate::Finish {
            self.ema_eta = None;
        }
        Ok(())
    }

    pub fn set_rate_mode(&mut self, mode: RateControlMode) {
        self.rate_mode = mode;
        if let RateControlMode::Manual(rate) = mode {
            self.current_sample_rate = rate;
        }
    }

    pub fn notify_crossing_confirmed(&mut self, crossing_timestamp_ms: i64) {
        self.last_crossing_ms = Some(crossing_timestamp_ms);
    }

    /// Evaluates risk-scored adaptive sampling rate and returns `Some(new_rate)` if changed.
    pub fn evaluate_sample_rate(
        &mut self,
        est: &PositionEstimate,
        settings: &EngineSettings,
    ) -> Option<SampleRate> {
        let desired = match self.rate_mode {
            RateControlMode::Manual(rate) => rate,
            RateControlMode::Auto => self.compute_auto_rate(est, settings),
        };

        if desired != self.current_sample_rate {
            self.current_sample_rate = desired;
            Some(desired)
        } else {
            None
        }
    }

    fn compute_auto_rate(&self, est: &PositionEstimate, settings: &EngineSettings) -> SampleRate {
        // Hold High rate for 10s immediately after a crossing confirmation
        if let Some(last_cross) = self.last_crossing_ms {
            if (est.timestamp_ms - last_cross).abs() <= 10_000 {
                return SampleRate::High;
            }
        }

        // Hold High rate within final 60s before scheduled start gun
        if self.active_gate == ActiveGate::Start {
            if let Some(start_ms) = settings.race_start_time_ms {
                let dt_gun_ms = start_ms - est.timestamp_ms;
                if (-5_000..=60_000).contains(&dt_gun_ms) {
                    return SampleRate::High;
                }
            }
        }

        let geom = self.active_geometry();
        let rx = Vec2::new(est.x_m, est.y_m);
        let bow = GateGeometry::project_bow(rx, est.heading_deg, settings.reference_point);
        let vel = Vec2::new(est.vx_mps, est.vy_mps);

        let dist = geom.distance_to_segment_m(bow);
        let eta = geom.estimate_eta_seconds(bow, vel, settings.min_closing_speed_mps);

        // Risk-scored rate selection incorporating uncertainty buffer (2 * sigma_pos_m)
        let effective_dist = (dist - 2.0 * est.sigma_pos_m).max(0.0);

        if effective_dist <= settings.high_rate_distance_m
            || eta.map(|e| e <= settings.high_rate_eta_s).unwrap_or(false)
        {
            SampleRate::High
        } else if effective_dist <= settings.medium_rate_distance_m {
            SampleRate::Medium
        } else {
            SampleRate::Low
        }
    }

    /// Builds a smoothed tactical `NavSnapshot` for UI callback delivery.
    pub fn build_snapshot(
        &mut self,
        est: &PositionEstimate,
        projector: &EnuProjector,
        start_status: Option<StartStatus>,
        settings: &EngineSettings,
    ) -> NavSnapshot {
        let geom = *self.active_geometry();
        let rx_enu = Vec2::new(est.x_m, est.y_m);
        let bow_enu = GateGeometry::project_bow(rx_enu, est.heading_deg, settings.reference_point);
        let vel = Vec2::new(est.vx_mps, est.vy_mps);

        let raw_sog = vel.norm();
        let cog_deg = if raw_sog > 0.2 {
            vel.to_nav_degrees()
        } else {
            est.heading_deg
        };

        let raw_vmg = geom.closing_speed_mps(bow_enu, vel);
        let distance_to_line_m = geom.distance_to_segment_m(bow_enu);
        let signed_cross_track_m = geom.signed_cross_track_m(bow_enu);
        let raw_eta = geom.estimate_eta_seconds(bow_enu, vel, settings.min_closing_speed_mps);

        // Stage 3: Light EMA low-pass filter for smooth human-readable UI telemetry
        let alpha = settings.ui_ema_alpha.clamp(0.05, 1.0);
        let sog_mps = Self::apply_ema(&mut self.ema_sog, raw_sog, alpha);
        let vmg_to_line_mps = Self::apply_ema(&mut self.ema_vmg, raw_vmg, alpha);
        let eta_seconds = match raw_eta {
            Some(eta) => Some(Self::apply_ema(&mut self.ema_eta, eta, alpha)),
            None => {
                self.ema_eta = None;
                None
            }
        };

        let start_prediction = if self.active_gate == ActiveGate::Start {
            settings.race_start_time_ms.map(|start_ms| {
                geom.predict_start(
                    est.timestamp_ms,
                    start_ms,
                    bow_enu,
                    vel,
                    settings.min_closing_speed_mps,
                )
            })
        } else {
            None
        };

        NavSnapshot {
            timestamp_ms: est.timestamp_ms,
            active_gate: self.active_gate,
            bow_position: projector.to_lat_lon(bow_enu),
            receiver_position: projector.to_lat_lon(rx_enu),
            sog_mps,
            cog_deg,
            heading_deg: est.heading_deg,
            vmg_to_line_mps,
            distance_to_line_m,
            signed_cross_track_m,
            eta_seconds,
            sigma_pos_m: est.sigma_pos_m,
            sigma_speed_mps: est.sigma_speed_mps,
            start_status,
            start_prediction,
            active_sample_rate: self.current_sample_rate,
            imu_active: est.imu_active,
        }
    }

    fn apply_ema(state: &mut Option<f64>, sample: f64, alpha: f64) -> f64 {
        let next = match *state {
            Some(prev) => alpha * sample + (1.0 - alpha) * prev,
            None => sample,
        };
        *state = Some(next);
        next
    }
}
