use geo_lib::{EnuProjector, Frequency, PositionEstimate, Vec2};

use crate::gate::GateGeometry;
use crate::types::{ActiveGate, FrequencyMode, GateTriangle, LineMetrics, TrackingLibSettings};

/// Computes boat-to-line metrics (distance, VMG, ETA) with EMA smoothing, and
/// chooses the GNSS sampling frequency from them.
pub struct LineTracker {
    start_gate: GateGeometry,
    finish_gate: GateGeometry,
    active_gate: ActiveGate,
    frequency_mode: FrequencyMode,
    current_frequency: Frequency,
    last_crossing_ms: Option<i64>,
    /// Hold High while the estimate time is within this window (ms, inclusive).
    high_window: Option<(i64, i64)>,

    // EMA state for the metrics output
    ema_sog: Option<f64>,
    ema_vmg: Option<f64>,
    ema_eta: Option<f64>,
}

impl LineTracker {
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
            frequency_mode: FrequencyMode::Auto,
            current_frequency: Frequency::High,
            last_crossing_ms: None,
            high_window: None,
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

    pub fn frequency_mode(&self) -> FrequencyMode {
        self.frequency_mode
    }

    pub fn current_frequency(&self) -> Frequency {
        self.current_frequency
    }

    pub fn set_frequency_mode(&mut self, mode: FrequencyMode) {
        self.frequency_mode = mode;
        if let FrequencyMode::Manual(frequency) = mode {
            self.current_frequency = frequency;
        }
    }

    /// In auto mode, holds High while the estimate time is within `[from_ms, to_ms]`.
    pub fn set_high_frequency_window(&mut self, window: Option<(i64, i64)>) {
        self.high_window = window;
    }

    pub fn notify_crossing_confirmed(&mut self, crossing_timestamp_ms: i64) {
        self.last_crossing_ms = Some(crossing_timestamp_ms);
    }

    /// Evaluates the sampling frequency and returns `Some(new)` if it changed.
    pub fn evaluate_frequency(
        &mut self,
        est: &PositionEstimate,
        settings: &TrackingLibSettings,
    ) -> Option<Frequency> {
        let desired = match self.frequency_mode {
            FrequencyMode::Manual(frequency) => frequency,
            FrequencyMode::Auto => self.compute_auto_frequency(est, settings),
        };

        if desired != self.current_frequency {
            self.current_frequency = desired;
            Some(desired)
        } else {
            None
        }
    }

    fn compute_auto_frequency(
        &self,
        est: &PositionEstimate,
        settings: &TrackingLibSettings,
    ) -> Frequency {
        // Hold High rate for 10s immediately after a crossing confirmation
        if let Some(last_cross) = self.last_crossing_ms
            && (est.timestamp_ms - last_cross).abs() <= 10_000
        {
            return Frequency::High;
        }

        // Hold High rate inside a window set from outside (e.g. around a start gun)
        if let Some((from_ms, to_ms)) = self.high_window
            && (from_ms..=to_ms).contains(&est.timestamp_ms)
        {
            return Frequency::High;
        }

        let geom = self.active_geometry();
        let rx = Vec2::new(est.x_m, est.y_m);
        let bow = GateGeometry::project_bow(rx, est.heading_deg, settings.bow_offset_m);
        let vel = Vec2::new(est.vx_mps, est.vy_mps);

        let dist = geom.distance_to_segment_m(bow);
        let eta = geom.estimate_eta_seconds(bow, vel, settings.min_closing_speed_mps);

        // Risk-scored rate selection incorporating uncertainty buffer (2 * sigma_pos_m)
        let effective_dist = (dist - 2.0 * est.sigma_pos_m).max(0.0);

        if effective_dist <= settings.high_rate_distance_m
            || eta.map(|e| e <= settings.high_rate_eta_s).unwrap_or(false)
        {
            Frequency::High
        } else if effective_dist <= settings.medium_rate_distance_m {
            Frequency::Medium
        } else {
            Frequency::Low
        }
    }

    /// Builds the smoothed `LineMetrics` for callback delivery.
    pub fn build_metrics(
        &mut self,
        est: &PositionEstimate,
        projector: &EnuProjector,
        settings: &TrackingLibSettings,
    ) -> LineMetrics {
        let geom = *self.active_geometry();
        let rx_enu = Vec2::new(est.x_m, est.y_m);
        let bow_enu = GateGeometry::project_bow(rx_enu, est.heading_deg, settings.bow_offset_m);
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

        // Light EMA low-pass filter for smooth human-readable output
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

        LineMetrics {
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
            inward_speed_mps: geom.inward_speed_mps(vel),
            raw_eta_seconds: raw_eta,
            sigma_pos_m: est.sigma_pos_m,
            sigma_speed_mps: est.sigma_speed_mps,
            frequency: self.current_frequency,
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
