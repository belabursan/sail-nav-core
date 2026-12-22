//! Start logic as pure functions of the line metrics and the race clock.
//! No geometry here: everything is arithmetic on values from TrackingLib.

use tracking_lib::{ActiveGate, CrossingDirection, LineCrossingEvent, LineMetrics};

use crate::types::{StartPrediction, StartStatus};

/// How far back (ms) the bow position may be projected to the start signal.
const MAX_BACK_PROJECTION_MS: i64 = 5_000;

/// Advances the start status with new line metrics.
///
/// - Before the start signal the status is `PreStart`.
/// - At the first metrics at or after the signal the bow's side of the line
///   at the signal decides: inside the triangle means `Ocs`, outside means
///   `ClearStart`. When the metrics arrive a little after the signal, the bow
///   position is projected back to the signal along the current velocity.
/// - `Ocs` clears to `ClearStart` once the bow is back outside.
///
/// `crossing` is the line crossing confirmed since the previous call, if any.
pub fn next_start_status(
    current: Option<StartStatus>,
    start_time_ms: i64,
    metrics: &LineMetrics,
    crossing: Option<&LineCrossingEvent>,
) -> StartStatus {
    let now_ms = metrics.timestamp_ms;
    if now_ms < start_time_ms {
        return StartStatus::PreStart;
    }

    match current {
        None | Some(StartStatus::PreStart) => {
            let since_ms = now_ms - start_time_ms;
            let signed_at_gun_m = if since_ms <= MAX_BACK_PROJECTION_MS {
                metrics.signed_cross_track_m - metrics.inward_speed_mps * since_ms as f64 / 1000.0
            } else {
                metrics.signed_cross_track_m
            };

            if signed_at_gun_m > 0.0 {
                // Inside at the signal, unless a valid In crossing happened at or after it
                let started_after_gun = crossing.is_some_and(|c| {
                    c.gate == ActiveGate::Start
                        && c.direction == CrossingDirection::In
                        && c.timestamp_ms >= start_time_ms
                });
                if started_after_gun {
                    StartStatus::ClearStart
                } else {
                    StartStatus::Ocs
                }
            } else {
                StartStatus::ClearStart
            }
        }
        Some(StartStatus::Ocs) => {
            // Boat clears OCS once the bow is completely outside again
            if metrics.signed_cross_track_m < 0.0 {
                StartStatus::ClearStart
            } else {
                StartStatus::Ocs
            }
        }
        Some(StartStatus::ClearStart) => StartStatus::ClearStart,
    }
}

/// Pre-start prediction: distance at gun, time to burn and predicted crossing time.
///
/// Uses the unsmoothed metrics, so the prediction does not lag.
pub fn predict_start(metrics: &LineMetrics, start_time_ms: i64) -> StartPrediction {
    let now_ms = metrics.timestamp_ms;
    let dt_gun_s = (start_time_ms - now_ms) as f64 / 1000.0;
    let distance_at_gun_m =
        metrics.signed_cross_track_m + metrics.inward_speed_mps * dt_gun_s.max(0.0);

    let (time_to_burn_s, predicted_crossing_time_ms) = match metrics.raw_eta_seconds {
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

#[cfg(test)]
mod tests {
    use super::*;
    use tracking_lib::{CrossingQuality, Frequency, LatLon};

    /// Metrics for a bow at signed distance `d` moving inward at `v` m/s.
    fn metrics(now_ms: i64, d: f64, v: f64) -> LineMetrics {
        let closing = if d <= 0.0 { v } else { -v };
        let eta = (closing > 0.3).then(|| d.abs() / closing);
        LineMetrics {
            timestamp_ms: now_ms,
            active_gate: ActiveGate::Start,
            bow_position: LatLon::new(0.0, 0.0),
            receiver_position: LatLon::new(0.0, 0.0),
            sog_mps: v.abs(),
            cog_deg: 0.0,
            heading_deg: 0.0,
            vmg_to_line_mps: closing,
            distance_to_line_m: d.abs(),
            signed_cross_track_m: d,
            eta_seconds: eta,
            inward_speed_mps: v,
            raw_eta_seconds: eta,
            sigma_pos_m: 1.0,
            sigma_speed_mps: 0.1,
            frequency: Frequency::High,
            imu_active: false,
        }
    }

    fn crossing_in(ts: i64) -> LineCrossingEvent {
        LineCrossingEvent {
            gate: ActiveGate::Start,
            direction: CrossingDirection::In,
            timestamp_ms: ts,
            line_fraction: 0.5,
            speed_mps: 4.0,
            quality: CrossingQuality::Good,
        }
    }

    #[test]
    fn prediction_distance_at_gun_and_time_to_burn() {
        // Bow 30 m outside, closing at 4 m/s (ETA 7.5 s), gun in 10 s:
        // 10 m over early, 2.5 s to burn.
        let pred = predict_start(&metrics(1_000, -30.0, 4.0), 11_000);
        assert!((pred.distance_at_gun_m - 10.0).abs() < 1e-9);
        assert!((pred.time_to_burn_s.unwrap() - 2.5).abs() < 1e-9);
        assert_eq!(pred.predicted_crossing_time_ms, Some(8_500));
    }

    #[test]
    fn prediction_without_eta_when_sailing_parallel() {
        let pred = predict_start(&metrics(1_000, -30.0, 0.0), 11_000);
        assert!((pred.distance_at_gun_m + 30.0).abs() < 1e-9);
        assert_eq!(pred.time_to_burn_s, None);
        assert_eq!(pred.predicted_crossing_time_ms, None);
    }

    #[test]
    fn prestart_until_the_gun() {
        let status = next_start_status(None, 10_000, &metrics(9_999, 5.0, 0.0), None);
        assert_eq!(status, StartStatus::PreStart);
    }

    #[test]
    fn inside_at_the_gun_is_ocs_and_clears_when_back_outside() {
        let ocs = next_start_status(
            Some(StartStatus::PreStart),
            10_000,
            &metrics(10_000, 7.0, 1.0),
            None,
        );
        assert_eq!(ocs, StartStatus::Ocs);
        let still = next_start_status(Some(ocs), 10_000, &metrics(11_000, 2.0, -3.0), None);
        assert_eq!(still, StartStatus::Ocs);
        let clear = next_start_status(Some(still), 10_000, &metrics(12_000, -1.5, -3.0), None);
        assert_eq!(clear, StartStatus::ClearStart);
    }

    #[test]
    fn outside_at_the_gun_is_a_clear_start() {
        let status = next_start_status(
            Some(StartStatus::PreStart),
            10_000,
            &metrics(10_000, -3.0, 4.0),
            None,
        );
        assert_eq!(status, StartStatus::ClearStart);
    }

    #[test]
    fn metrics_shortly_after_the_gun_are_projected_back_to_it() {
        // 0.8 s after the gun the bow is 2 m inside at 4 m/s: at the gun it was 1.2 m outside.
        let clear = next_start_status(
            Some(StartStatus::PreStart),
            10_000,
            &metrics(10_800, 2.0, 4.0),
            Some(&crossing_in(10_300)),
        );
        assert_eq!(clear, StartStatus::ClearStart);

        // 0.8 s after the gun the bow is 5 m inside at 4 m/s: at the gun it was 1.8 m inside.
        let ocs = next_start_status(
            Some(StartStatus::PreStart),
            10_000,
            &metrics(10_800, 5.0, 4.0),
            Some(&crossing_in(9_550)),
        );
        assert_eq!(ocs, StartStatus::Ocs);
    }

    #[test]
    fn clear_start_is_final() {
        let status = next_start_status(
            Some(StartStatus::ClearStart),
            10_000,
            &metrics(20_000, 50.0, 4.0),
            None,
        );
        assert_eq!(status, StartStatus::ClearStart);
    }
}
