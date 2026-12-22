use std::collections::VecDeque;

use geo_lib::{PositionEstimate, Vec2};

use crate::gate::GateGeometry;
use crate::types::{ActiveGate, CrossingDirection, CrossingQuality, LineCrossingEvent};

#[derive(Debug, Clone, Copy)]
struct TrackPoint {
    timestamp_ms: i64,
    rx_pos: Vec2,
    bow_pos: Vec2,
    speed_mps: f64,
    sigma_pos_m: f64,
}

#[derive(Debug, Clone, Copy)]
struct PendingBowCrossing {
    gate: ActiveGate,
    direction: CrossingDirection,
    bow_crossing_time_ms: i64,
    line_fraction: f64,
    speed_mps: f64,
    quality: CrossingQuality,
}

/// Maintains a sliding trajectory buffer, detects bow crossings of the active
/// line and waits for the receiver to follow before confirming them.
pub struct CrossingDetector {
    history: VecDeque<TrackPoint>,
    pending: Option<PendingBowCrossing>,
}

impl Default for CrossingDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl CrossingDetector {
    pub fn new() -> Self {
        Self {
            history: VecDeque::with_capacity(64),
            pending: None,
        }
    }

    /// Drops a bow crossing that is still waiting for confirmation.
    pub fn reset_pending(&mut self) {
        self.pending = None;
    }

    /// Ingests a filtered `PositionEstimate` and returns a confirmed `LineCrossingEvent`
    /// once the receiver crosses the line (or confirmation timeout elapses).
    pub fn process_estimate(
        &mut self,
        est: &PositionEstimate,
        active_gate: ActiveGate,
        geom: &GateGeometry,
        bow_offset_m: f64,
        confirm_timeout_ms: i64,
    ) -> Option<LineCrossingEvent> {
        let rx_pos = Vec2::new(est.x_m, est.y_m);
        let bow_pos = GateGeometry::project_bow(rx_pos, est.heading_deg, bow_offset_m);
        let speed_mps = Vec2::new(est.vx_mps, est.vy_mps).norm();

        let current = TrackPoint {
            timestamp_ms: est.timestamp_ms,
            rx_pos,
            bow_pos,
            speed_mps,
            sigma_pos_m: est.sigma_pos_m,
        };

        let mut confirmed_event = None;
        // Set when this step cancelled a pending crossing: the same step must not
        // then be reported as a crossing in the opposite direction.
        let mut dip_cancelled = false;

        if let Some(&prev) = self.history.back() {
            let dt_s = (current.timestamp_ms - prev.timestamp_ms) as f64 / 1000.0;

            // 1. Check if we already have a pending bow crossing awaiting receiver confirmation
            if let Some(pending) = self.pending {
                if pending.gate != active_gate {
                    self.pending = None;
                } else {
                    let rx_crossed = geom
                        .check_segment_crossing(
                            prev.rx_pos,
                            current.rx_pos,
                            dt_s,
                            current.sigma_pos_m,
                        )
                        .map(|c| c.direction == pending.direction)
                        .unwrap_or(false);

                    let rx_side = geom.signed_cross_track_m(current.rx_pos);
                    let rx_already_on_target_side = match pending.direction {
                        CrossingDirection::In => rx_side >= 0.0,
                        CrossingDirection::Out => rx_side <= 0.0,
                    };

                    // Also check if the bow dipped back across before the receiver ever crossed
                    let bow_reversed = geom
                        .check_segment_crossing(
                            prev.bow_pos,
                            current.bow_pos,
                            dt_s,
                            current.sigma_pos_m,
                        )
                        .map(|c| c.direction != pending.direction)
                        .unwrap_or(false);

                    let timed_out =
                        (current.timestamp_ms - pending.bow_crossing_time_ms) >= confirm_timeout_ms;

                    if bow_reversed {
                        // False dip without full transit -> cancel pending event
                        self.pending = None;
                        dip_cancelled = true;
                    } else if rx_crossed || rx_already_on_target_side || timed_out {
                        // Retroactively refine bow timestamp using the confirmed trajectory window
                        let refined_time_ms = self
                            .retroactive_bow_timestamp(geom, pending.direction)
                            .unwrap_or(pending.bow_crossing_time_ms);

                        confirmed_event = Some(LineCrossingEvent {
                            gate: pending.gate,
                            direction: pending.direction,
                            timestamp_ms: refined_time_ms,
                            line_fraction: pending.line_fraction,
                            speed_mps: pending.speed_mps,
                            quality: pending.quality,
                        });
                        self.pending = None;
                    }
                }
            }

            // 2. Detect new bow crossing across [pin_a, pin_b]
            if self.pending.is_none()
                && confirmed_event.is_none()
                && !dip_cancelled
                && let Some(cross) = geom.check_segment_crossing(
                    prev.bow_pos,
                    current.bow_pos,
                    dt_s,
                    current.sigma_pos_m,
                )
            {
                let dt_ms = (current.timestamp_ms - prev.timestamp_ms) as f64;
                let bow_crossing_time_ms =
                    prev.timestamp_ms + (cross.time_fraction * dt_ms).round() as i64;

                let bow_speed =
                    prev.speed_mps + cross.time_fraction * (current.speed_mps - prev.speed_mps);

                // If bow_offset == 0 (receiver is at bow), confirm immediately!
                if bow_offset_m < 1e-6 {
                    confirmed_event = Some(LineCrossingEvent {
                        gate: active_gate,
                        direction: cross.direction,
                        timestamp_ms: bow_crossing_time_ms,
                        line_fraction: cross.line_fraction,
                        speed_mps: bow_speed,
                        quality: cross.quality,
                    });
                } else {
                    self.pending = Some(PendingBowCrossing {
                        gate: active_gate,
                        direction: cross.direction,
                        bow_crossing_time_ms,
                        line_fraction: cross.line_fraction,
                        speed_mps: bow_speed,
                        quality: cross.quality,
                    });
                }
            }
        }

        // Maintain 6-second sliding history window
        self.history.push_back(current);
        while let Some(&front) = self.history.front() {
            if current.timestamp_ms - front.timestamp_ms > 6_000 {
                self.history.pop_front();
            } else {
                break;
            }
        }

        confirmed_event
    }

    /// Scans the sliding history buffer for the exact bow segment transition matching `direction`.
    fn retroactive_bow_timestamp(
        &self,
        geom: &GateGeometry,
        direction: CrossingDirection,
    ) -> Option<i64> {
        for win in self.history.iter().zip(self.history.iter().skip(1)).rev() {
            let (p0, p1) = win;
            let dt_s = (p1.timestamp_ms - p0.timestamp_ms) as f64 / 1000.0;
            if let Some(cross) =
                geom.check_segment_crossing(p0.bow_pos, p1.bow_pos, dt_s, p1.sigma_pos_m)
                && cross.direction == direction
            {
                let dt_ms = (p1.timestamp_ms - p0.timestamp_ms) as f64;
                return Some(p0.timestamp_ms + (cross.time_fraction * dt_ms).round() as i64);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gate() -> GateGeometry {
        GateGeometry::from_enu(
            Vec2::new(-50.0, 0.0),
            Vec2::new(50.0, 0.0),
            Vec2::new(0.0, 200.0),
        )
        .unwrap()
    }

    fn est(ts: i64, y: f64, vy: f64, heading: f64) -> PositionEstimate {
        PositionEstimate {
            timestamp_ms: ts,
            x_m: 0.0,
            y_m: y,
            vx_mps: 0.0,
            vy_mps: vy,
            sigma_pos_m: 1.5,
            sigma_speed_mps: 0.2,
            heading_deg: heading,
            imu_active: false,
        }
    }

    #[test]
    fn receiver_at_bow_confirms_immediately_with_interpolated_time() {
        let mut det = CrossingDetector::new();
        let g = gate();
        assert!(
            det.process_estimate(&est(0, -3.0, 4.0, 0.0), ActiveGate::Start, &g, 0.0, 4_000)
                .is_none()
        );
        let ev = det
            .process_estimate(
                &est(1_000, 1.0, 4.0, 0.0),
                ActiveGate::Start,
                &g,
                0.0,
                4_000,
            )
            .unwrap();
        assert_eq!(ev.direction, CrossingDirection::In);
        assert_eq!(ev.timestamp_ms, 750);
        assert!((ev.line_fraction - 0.5).abs() < 1e-9);
        assert_eq!(ev.quality, CrossingQuality::Excellent);
    }

    #[test]
    fn bow_crossing_waits_for_the_receiver() {
        let mut det = CrossingDetector::new();
        let g = gate();
        // 6 m bow offset, sailing North at 4 m/s: bow crosses at t = 1000 ms
        let mut events = Vec::new();
        for sec in 0..=3 {
            let y = -10.0 + sec as f64 * 4.0;
            let ev = det.process_estimate(
                &est(sec * 1_000, y, 4.0, 0.0),
                ActiveGate::Start,
                &g,
                6.0,
                4_000,
            );
            events.push(ev);
        }
        assert!(events[0].is_none() && events[1].is_none() && events[2].is_none());
        let ev = events[3].unwrap(); // receiver crossed between t = 2 s and 3 s
        assert_eq!(ev.direction, CrossingDirection::In);
        assert_eq!(ev.timestamp_ms, 1_000);
    }

    #[test]
    fn bow_dip_that_reverses_is_cancelled() {
        let mut det = CrossingDetector::new();
        let g = gate();
        let steps = [
            (1_000, -8.0, 2.0, 0.0),
            (2_000, -5.0, 2.0, 0.0),
            (3_000, -7.5, -2.5, 180.0),
        ];
        for (ts, y, vy, hdg) in steps {
            assert!(
                det.process_estimate(&est(ts, y, vy, hdg), ActiveGate::Start, &g, 6.0, 5_000)
                    .is_none()
            );
        }
        // Still nothing long after the timeout
        assert!(
            det.process_estimate(
                &est(9_000, -20.0, -2.5, 180.0),
                ActiveGate::Start,
                &g,
                6.0,
                5_000
            )
            .is_none()
        );
    }

    #[test]
    fn pending_crossing_confirms_on_timeout() {
        let mut det = CrossingDetector::new();
        let g = gate();
        // Bow pokes over and the boat then stops with the receiver still outside
        assert!(
            det.process_estimate(&est(0, -8.0, 2.0, 0.0), ActiveGate::Start, &g, 6.0, 4_000)
                .is_none()
        );
        assert!(
            det.process_estimate(
                &est(1_000, -5.0, 2.0, 0.0),
                ActiveGate::Start,
                &g,
                6.0,
                4_000
            )
            .is_none()
        );
        assert!(
            det.process_estimate(
                &est(3_000, -5.0, 0.0, 0.0),
                ActiveGate::Start,
                &g,
                6.0,
                4_000
            )
            .is_none()
        );
        let ev = det
            .process_estimate(
                &est(5_000, -5.0, 0.0, 0.0),
                ActiveGate::Start,
                &g,
                6.0,
                4_000,
            )
            .unwrap();
        assert_eq!(ev.direction, CrossingDirection::In);
    }
}
