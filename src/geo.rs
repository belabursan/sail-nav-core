use crate::projection::{EnuProjector, Vec2};
use crate::types::{CrossingDirection, GateTriangle};

/// Result of checking a trajectory segment [p0 -> p1] against the gate line [pin_a, pin_b].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SegmentCrossing {
    pub direction: CrossingDirection,
    /// Interpolation fraction along [p0 -> p1] in [0.0, 1.0].
    pub time_fraction: f64,
    /// Normalized position along [pin_a, pin_b] in [0.0, 1.0].
    pub line_fraction: f64,
}

/// Precomputed 2D local-frame geometry for a start/finish gate and its course triangle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GateGeometry {
    pub pin_a: Vec2,
    pub pin_b: Vec2,
    pub inside_mark: Vec2,
    /// Vector from pin_a to pin_b.
    line_vec: Vec2,
    line_len_sq: f64,
    /// Unit normal pointing into the triangle (toward inside_mark).
    inward_normal: Vec2,
}

impl GateGeometry {
    /// Builds local 2D geometry from WGS84 gate coordinates using an anchored projector.
    /// Returns `None` if pin_a and pin_b are identical or collinear with inside_mark.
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

        // Candidate perpendicular normal
        let mut normal = Vec2::new(-line_vec.y, line_vec.x).normalized()?;
        let to_mark = inside_mark.sub(pin_a);
        let side = normal.dot(to_mark);

        if side.abs() < 1e-6 {
            // Degenerate triangle: inside_mark lies on the start line itself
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

    /// Projects bow position forward from the receiver position along `heading_deg`.
    pub fn project_bow(receiver: Vec2, heading_deg: f64, bow_offset_m: f64) -> Vec2 {
        if bow_offset_m.abs() < 1e-9 {
            receiver
        } else {
            receiver.add(Vec2::from_nav_degrees(heading_deg).scale(bow_offset_m))
        }
    }

    /// Checks whether a bow step from `p0` to `p1` crosses strictly between `pin_a` and `pin_b`.
    /// Passing outside the pins (`line_fraction < 0.0` or `> 1.0`) returns `None`.
    pub fn check_segment_crossing(&self, p0: Vec2, p1: Vec2) -> Option<SegmentCrossing> {
        let d0 = self.signed_cross_track_m(p0);
        let d1 = self.signed_cross_track_m(p1);

        // Must cross from strictly negative to >= 0 (In) or strictly positive to <= 0 (Out)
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
        let p_cross = p0.add(p1.sub(p0).scale(alpha));

        // Normalized coordinate along [pin_a, pin_b]
        let s = p_cross.sub(self.pin_a).dot(self.line_vec) / self.line_len_sq;
        if !(0.0..=1.0).contains(&s) {
            return None;
        }

        Some(SegmentCrossing {
            direction,
            time_fraction: alpha,
            line_fraction: s,
        })
    }

    /// Computes ETA (seconds) if the bow is moving toward the infinite line and its projected
    /// straight-line path intersects within the bounded segment [pin_a, pin_b].
    pub fn estimate_eta_seconds(&self, bow_pos: Vec2, vel: Vec2) -> Option<f64> {
        let d_signed = self.signed_cross_track_m(bow_pos);
        let v_inward = vel.dot(self.inward_normal);

        // Closing speed toward the line (works whether approaching from outside or inside)
        let closing_speed = if d_signed < 0.0 {
            v_inward
        } else if d_signed > 0.0 {
            -v_inward
        } else {
            return Some(0.0);
        };

        if closing_speed <= 0.15 {
            return None;
        }

        let eta = d_signed.abs() / closing_speed;
        let impact_pos = bow_pos.add(vel.scale(eta));
        let s = impact_pos.sub(self.pin_a).dot(self.line_vec) / self.line_len_sq;

        // Allow a small 5% margin near the pins so ETA doesn't flicker right at the buoy
        if (-0.05..=1.05).contains(&s) {
            Some(eta)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_gate() -> GateGeometry {
        // Line from (-50, 0) to (+50, 0); inside_mark at (0, +200) -> North is inside (+y)
        GateGeometry::from_enu(
            Vec2::new(-50.0, 0.0),
            Vec2::new(50.0, 0.0),
            Vec2::new(0.0, 200.0),
        )
        .unwrap()
    }

    #[test]
    fn clamped_distance_abreast_vs_outside_pins() {
        let gate = sample_gate();

        // Abreast of middle of line -> 90° perpendicular distance = 30m
        assert!((gate.distance_to_segment_m(Vec2::new(10.0, -30.0)) - 30.0).abs() < 1e-9);
        assert!((gate.signed_cross_track_m(Vec2::new(10.0, -30.0)) + 30.0).abs() < 1e-9);

        // Outside pin_b (50, 0) at (80, -40) -> 3-4-5 triangle -> 50m to pin_b
        assert!((gate.distance_to_segment_m(Vec2::new(80.0, -40.0)) - 50.0).abs() < 1e-9);
    }

    #[test]
    fn crossing_in_out_and_outside_pins() {
        let gate = sample_gate();

        // 1. Cross IN across center (s = 0.5) at 25% of step
        let cross_in = gate
            .check_segment_crossing(Vec2::new(0.0, -2.0), Vec2::new(0.0, 6.0))
            .expect("should detect IN crossing");
        assert_eq!(cross_in.direction, CrossingDirection::In);
        assert!((cross_in.time_fraction - 0.25).abs() < 1e-9);
        assert!((cross_in.line_fraction - 0.50).abs() < 1e-9);

        // 2. Cross OUT across pin_a quarter (x = -25 -> s = 0.25)
        let cross_out = gate
            .check_segment_crossing(Vec2::new(-25.0, 4.0), Vec2::new(-25.0, -4.0))
            .expect("should detect OUT crossing");
        assert_eq!(cross_out.direction, CrossingDirection::Out);
        assert!((cross_out.time_fraction - 0.50).abs() < 1e-9);
        assert!((cross_out.line_fraction - 0.25).abs() < 1e-9);

        // 3. Cross outside pin_b (x = +60) -> must NOT fire
        assert!(gate
            .check_segment_crossing(Vec2::new(60.0, -5.0), Vec2::new(60.0, 5.0))
            .is_none());
    }

    #[test]
    fn bow_offset_projection() {
        let rx = Vec2::new(0.0, -10.0);
        // Heading North (0°) with 6m bow offset -> bow is at (0, -4)
        let bow = GateGeometry::project_bow(rx, 0.0, 6.0);
        assert!((bow.x - 0.0).abs() < 1e-9);
        assert!((bow.y + 4.0).abs() < 1e-9);
    }
}
