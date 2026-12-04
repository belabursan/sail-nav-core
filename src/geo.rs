use crate::projection::{EnuProjector, Vec2};
use crate::types::{
    CrossingDirection, CrossingQuality, GateTriangle, ReferencePoint, StartPrediction,
};

/// Result of checking a trajectory segment [p0 -> p1] against the gate line [pin_a, pin_b].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SegmentCrossing {
    pub direction: CrossingDirection,
    /// Interpolation fraction along [p0 -> p1] in [0.0, 1.0].
    pub time_fraction: f64,
    /// Normalized position along [pin_a, pin_b] in [0.0, 1.0].
    pub line_fraction: f64,
    /// Confidence tier based on GPS accuracy, speed, and crossing angle.
    pub quality: CrossingQuality,
}

/// Precomputed 2D local-frame geometry for a start/finish gate and its course triangle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GateGeometry {
    pub pin_a: Vec2,
    pub pin_b: Vec2,
    pub inside_mark: Vec2,
    line_vec: Vec2,
    line_len_sq: f64,
    inward_normal: Vec2,
}

impl GateGeometry {
    /// Builds local 2D geometry from WGS84 gate coordinates using an anchored projector.
    pub fn from_triangle(gate: GateTriangle, projector: &EnuProjector) -> Option<Self> {
        let pin_a = projector.to_enu(gate.pin_a);
        let pin_b = projector.to_enu(gate.pin_b);
        let inside_mark = projector.to_enu(gate.inside_mark);
        Self::from_enu(pin_a, pin_b, inside_mark)
    }

    /// Builds local 2D geometry directly from ENU points.
    pub fn from_enu(pin_a: Vec2, pin_b: Vec2, inside_mark: Vec2) -> Option<Self> {
        let line_vec = pin_b.sub(pin_a);
        let line_len_sq = line_vec.norm_sq();
        if line_len_sq < 1e-6 {
            return None;
        }

        let mut normal = Vec2::new(-line_vec.y, line_vec.x).normalized()?;
        let to_mark = inside_mark.sub(pin_a);
        let side = normal.dot(to_mark);

        if side.abs() < 1e-6 {
            return None;
        }

        if side < 0.0 {
            normal = normal.scale(-1.0);
        }

        Some(Self {
            pin_a,
            pin_b,
            inside_mark,
            line_vec,
            line_len_sq,
            inward_normal: normal,
        })
    }

    pub fn line_length_m(&self) -> f64 {
        self.line_len_sq.sqrt()
    }

    pub fn inward_normal(&self) -> Vec2 {
        self.inward_normal
    }

    /// Signed perpendicular distance (m) from the infinite line:
    /// `< 0.0` = outside triangle (pre-start side), `> 0.0` = inside triangle (course side).
    pub fn signed_cross_track_m(&self, pos: Vec2) -> f64 {
        pos.sub(self.pin_a).dot(self.inward_normal)
    }

    /// Shortest Euclidean distance (m) to the bounded segment [pin_a, pin_b]:
    /// equals 90° perpendicular distance when abreast of the line, or distance to the
    /// nearest buoy (pin_a or pin_b) when outside the line ends.
    pub fn distance_to_segment_m(&self, pos: Vec2) -> f64 {
        let t = pos.sub(self.pin_a).dot(self.line_vec) / self.line_len_sq;
        let t_clamped = t.clamp(0.0, 1.0);
        let closest = self.pin_a.add(self.line_vec.scale(t_clamped));
        pos.sub(closest).norm()
    }

    /// Projects bow position forward from receiver position using `ReferencePoint` offset.
    pub fn project_bow(receiver: Vec2, heading_deg: f64, reference: ReferencePoint) -> Vec2 {
        let offset = reference.bow_offset_m();
        if offset < 1e-9 {
            receiver
        } else {
            receiver.add(Vec2::from_nav_degrees(heading_deg).scale(offset))
        }
    }

    /// Velocity Made Good (closing speed) toward the line in m/s:
    /// positive when moving toward the line from either side, negative when moving away.
    pub fn closing_speed_mps(&self, bow_pos: Vec2, vel: Vec2) -> f64 {
        let d_signed = self.signed_cross_track_m(bow_pos);
        let v_inward = vel.dot(self.inward_normal);
        if d_signed <= 0.0 {
            v_inward
        } else {
            -v_inward
        }
    }

    /// VMG-based ETA (seconds): returns `None` when closing speed <= `min_closing_speed_mps`
    /// (e.g., sailing parallel or away) or projected path misses [pin_a, pin_b].
    pub fn estimate_eta_seconds(
        &self,
        bow_pos: Vec2,
        vel: Vec2,
        min_closing_speed_mps: f64,
    ) -> Option<f64> {
        let d_signed = self.signed_cross_track_m(bow_pos);
        if d_signed.abs() < 1e-6 {
            return Some(0.0);
        }

        let v_close = self.closing_speed_mps(bow_pos, vel);
        if v_close <= min_closing_speed_mps {
            return None;
        }

        let eta = d_signed.abs() / v_close;
        let impact_pos = bow_pos.add(vel.scale(eta));
        let s = impact_pos.sub(self.pin_a).dot(self.line_vec) / self.line_len_sq;

        if (-0.05..=1.05).contains(&s) {
            Some(eta)
        } else {
            None
        }
    }

    /// Tactical pre-start prediction: distance-at-gun, time-to-burn, and predicted crossing timestamp.
    pub fn predict_start(
        &self,
        now_ms: i64,
        start_time_ms: i64,
        bow_pos: Vec2,
        vel: Vec2,
        min_closing_speed_mps: f64,
    ) -> StartPrediction {
        let dt_gun_s = (start_time_ms - now_ms) as f64 / 1000.0;
        let pos_at_gun = bow_pos.add(vel.scale(dt_gun_s.max(0.0)));
        let distance_at_gun_m = self.signed_cross_track_m(pos_at_gun);

        let eta_s = self.estimate_eta_seconds(bow_pos, vel, min_closing_speed_mps);
        let (time_to_burn_s, predicted_crossing_time_ms) = match eta_s {
            Some(eta) => (
                Some(dt_gun_s - eta),
                Some(now_ms + (eta * 1000.0).round() as i64),
            ),
            None => (None, None),
        };

        StartPrediction {
            distance_at_gun_m,
            time_to_burn_s,
            predicted_crossing_time_ms,
        }
    }

    /// Checks whether a bow step from `p0` to `p1` crosses strictly between `pin_a` and `pin_b`,
    /// scoring crossing quality from position uncertainty (`sigma_pos_m`) and crossing kinematics.
    pub fn check_segment_crossing(
        &self,
        p0: Vec2,
        p1: Vec2,
        dt_s: f64,
        sigma_pos_m: f64,
    ) -> Option<SegmentCrossing> {
        let d0 = self.signed_cross_track_m(p0);
        let d1 = self.signed_cross_track_m(p1);

        let direction = if d0 < 0.0 && d1 >= 0.0 {
            CrossingDirection::In
        } else if d0 > 0.0 && d1 <= 0.0 {
            CrossingDirection::Out
        } else {
            return None;
        };

        let denom = d0.abs() + d1.abs();
        if denom < 1e-12 {
            return None;
        }

        let alpha = (d0.abs() / denom).clamp(0.0, 1.0);
        let step = p1.sub(p0);
        let p_cross = p0.add(step.scale(alpha));

        let s = p_cross.sub(self.pin_a).dot(self.line_vec) / self.line_len_sq;
        if !(0.0..=1.0).contains(&s) {
            return None;
        }

        let quality = Self::classify_crossing_quality(step, dt_s, self.inward_normal, sigma_pos_m);

        Some(SegmentCrossing {
            direction,
            time_fraction: alpha,
            line_fraction: s,
            quality,
        })
    }

    fn classify_crossing_quality(
        step: Vec2,
        dt_s: f64,
        inward_normal: Vec2,
        sigma_pos_m: f64,
    ) -> CrossingQuality {
        let step_len = step.norm();
        if dt_s <= 1e-6 || step_len <= 1e-6 {
            return CrossingQuality::Poor;
        }

        let speed_mps = step_len / dt_s;
        let sin_angle = (step.dot(inward_normal).abs() / step_len).clamp(0.0, 1.0);
        let angle_deg = sin_angle.asin().to_degrees();

        if sigma_pos_m <= 2.5 && speed_mps >= 1.5 && angle_deg >= 35.0 {
            CrossingQuality::Excellent
        } else if sigma_pos_m <= 6.0 && speed_mps >= 0.6 && angle_deg >= 15.0 {
            CrossingQuality::Good
        } else {
            CrossingQuality::Poor
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_gate() -> GateGeometry {
        GateGeometry::from_enu(
            Vec2::new(-50.0, 0.0),
            Vec2::new(50.0, 0.0),
            Vec2::new(0.0, 200.0),
        )
        .unwrap()
    }

    #[test]
    fn vmg_eta_ignores_parallel_sailing() {
        let gate = sample_gate();
        let bow = Vec2::new(0.0, -30.0);

        // Sailing purely East (parallel to line) at 4 m/s -> closing speed = 0 -> ETA = None
        assert!(gate
            .estimate_eta_seconds(bow, Vec2::new(4.0, 0.0), 0.3)
            .is_none());

        // Sailing North at 3 m/s -> closing speed = 3 m/s -> ETA = 10.0 s
        let eta = gate
            .estimate_eta_seconds(bow, Vec2::new(0.0, 3.0), 0.3)
            .unwrap();
        assert!((eta - 10.0).abs() < 1e-9);
    }

    #[test]
    fn start_prediction_distance_at_gun_and_time_to_burn() {
        let gate = sample_gate();
        let bow = Vec2::new(0.0, -30.0);
        let vel = Vec2::new(0.0, 4.0); // ETA = 7.5 s

        // Gun is 10.0 s away -> boat will be +10.0 m over early, time_to_burn = +2.5 s
        let pred = gate.predict_start(1_000, 11_000, bow, vel, 0.3);
        assert!((pred.distance_at_gun_m - 10.0).abs() < 1e-9);
        assert!((pred.time_to_burn_s.unwrap() - 2.5).abs() < 1e-9);
        assert_eq!(pred.predicted_crossing_time_ms, Some(8_500));
    }

    #[test]
    fn crossing_quality_classification() {
        let gate = sample_gate();

        // Fast 90° crossing with 1.5 m accuracy -> Excellent
        let fast = gate
            .check_segment_crossing(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0), 1.0, 1.5)
            .unwrap();
        assert_eq!(fast.quality, CrossingQuality::Excellent);

        // Slow shallow crossing with 8.0 m accuracy -> Poor
        let slow = gate
            .check_segment_crossing(Vec2::new(0.0, -0.1), Vec2::new(5.0, 0.1), 1.0, 8.0)
            .unwrap();
        assert_eq!(slow.quality, CrossingQuality::Poor);
    }
}
