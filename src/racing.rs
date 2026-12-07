use std::collections::VecDeque;

use crate::geo::GateGeometry;
use crate::projection::Vec2;
use crate::types::{
    ActiveGate, CrossingDirection, CrossingQuality, EngineSettings, LineCrossingEvent,
    PositionEstimate, StartStatus,
};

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

/// Domain 3: Maintains a sliding trajectory buffer, detects bow crossings, waits for
/// receiver confirmation (Option A), and tracks OCS start legality.
pub struct RacingDomain {
    history: VecDeque<TrackPoint>,
    pending: Option<PendingBowCrossing>,
    start_status: Option<StartStatus>,
    last_bow_signed_dist: Option<f64>,
}

impl RacingDomain {
    pub fn new(race_start_time_ms: Option<i64>) -> Self {
        Self {
            history: VecDeque::with_capacity(64),
            pending: None,
            start_status: race_start_time_ms.map(|_| StartStatus::PreStart),
            last_bow_signed_dist: None,
        }
    }

    pub fn start_status(&self) -> Option<StartStatus> {
        self.start_status
    }

    pub fn set_race_start_time(&mut self, race_start_time_ms: Option<i64>) {
        self.start_status = race_start_time_ms.map(|_| StartStatus::PreStart);
    }

    pub fn reset_pending(&mut self) {
        self.pending = None;
        self.last_bow_signed_dist = None;
    }

    /// Ingests a filtered `PositionEstimate` and returns a confirmed `LineCrossingEvent`
    /// once the receiver crosses the line (or confirmation timeout elapses).
    pub fn process_estimate(
        &mut self,
        est: &PositionEstimate,
        active_gate: ActiveGate,
        geom: &GateGeometry,
        settings: &EngineSettings,
    ) -> Option<LineCrossingEvent> {
        let rx_pos = Vec2::new(est.x_m, est.y_m);
        let bow_pos = GateGeometry::project_bow(rx_pos, est.heading_deg, settings.reference_point);
        let speed_mps = Vec2::new(est.vx_mps, est.vy_mps).norm();

        let current = TrackPoint {
            timestamp_ms: est.timestamp_ms,
            rx_pos,
            bow_pos,
            speed_mps,
            sigma_pos_m: est.sigma_pos_m,
        };

        let mut confirmed_event = None;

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

                    let timed_out = (current.timestamp_ms - pending.bow_crossing_time_ms)
                        >= settings.crossing_confirm_timeout_ms;

                    if bow_reversed {
                        // False dip without full transit -> cancel pending event
                        self.pending = None;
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
            if self.pending.is_none() && confirmed_event.is_none() {
                if let Some(cross) = geom.check_segment_crossing(
                    prev.bow_pos,
                    current.bow_pos,
                    dt_s,
                    current.sigma_pos_m,
                ) {
                    let dt_ms = (current.timestamp_ms - prev.timestamp_ms) as f64;
                    let bow_crossing_time_ms =
                        prev.timestamp_ms + (cross.time_fraction * dt_ms).round() as i64;

                    let bow_speed =
                        prev.speed_mps + cross.time_fraction * (current.speed_mps - prev.speed_mps);

                    // If bow_offset == 0 (receiver is at bow), confirm immediately!
                    if settings.reference_point.bow_offset_m() < 1e-6 {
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

        // 3. Update OCS / ClearStart state when on the Start gate
        if active_gate == ActiveGate::Start {
            let bow_signed = geom.signed_cross_track_m(bow_pos);
            self.update_start_legality(est.timestamp_ms, bow_signed, confirmed_event, settings);
            self.last_bow_signed_dist = Some(bow_signed);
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
            {
                if cross.direction == direction {
                    let dt_ms = (p1.timestamp_ms - p0.timestamp_ms) as f64;
                    return Some(p0.timestamp_ms + (cross.time_fraction * dt_ms).round() as i64);
                }
            }
        }
        None
    }

    fn update_start_legality(
        &mut self,
        now_ms: i64,
        bow_signed_dist: f64,
        confirmed_event: Option<LineCrossingEvent>,
        settings: &EngineSettings,
    ) {
        let Some(start_ms) = settings.race_start_time_ms else {
            self.start_status = None;
            return;
        };

        if now_ms < start_ms {
            self.start_status = Some(StartStatus::PreStart);
            return;
        }

        // At or after the gun (now_ms >= start_ms):
        match self.start_status {
            None | Some(StartStatus::PreStart) => {
                // Evaluate state right as the gun fires: if bow is already inside (> 0), boat is OCS
                if bow_signed_dist > 0.0 {
                    // Unless a valid CrossingDirection::In happened at or after start_ms
                    let started_after_gun = confirmed_event
                        .map(|e| {
                            e.gate == ActiveGate::Start
                                && e.direction == CrossingDirection::In
                                && e.timestamp_ms >= start_ms
                        })
                        .unwrap_or(false);

                    if started_after_gun {
                        self.start_status = Some(StartStatus::ClearStart);
                    } else {
                        self.start_status = Some(StartStatus::Ocs);
                    }
                } else {
                    self.start_status = Some(StartStatus::ClearStart);
                }
            }
            Some(StartStatus::Ocs) => {
                // Boat clears OCS once it dips completely outside (bow_signed_dist < 0)
                if bow_signed_dist < 0.0 {
                    self.start_status = Some(StartStatus::ClearStart);
                }
            }
            Some(StartStatus::ClearStart) => {
                // Remains ClearStart once started cleanly
            }
        }
    }
}
