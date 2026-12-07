use std::collections::HashMap;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::kalman::PositionFilter;
use crate::projection::EnuProjector;
use crate::racing::RacingDomain;
use crate::tracking::TrackingDomain;
use crate::types::{
    ActiveGate, EngineSettings, GateTriangle, GpsHardware, GpsSample, ImuSample, LatLon,
    LineCrossingEvent, NavSnapshot, RateControlMode, SampleRate, SubscriptionId,
};

type TelemetryCallback = Box<dyn Fn(NavSnapshot) + Send + 'static>;
type CrossingCallback = Box<dyn Fn(LineCrossingEvent) + Send + 'static>;

enum EngineCommand {
    Gps(GpsSample),
    Imu(ImuSample),
    SetActiveGate(ActiveGate),
    UpdateStartGate(GateTriangle),
    UpdateFinishGate(GateTriangle),
    SetRaceStartTime(Option<i64>),
    SetRateMode(RateControlMode),
    SubscribeTelemetry(SubscriptionId, TelemetryCallback),
    UnsubscribeTelemetry(SubscriptionId),
    SubscribeCrossing(SubscriptionId, CrossingCallback),
    UnsubscribeCrossing(SubscriptionId),
    Shutdown,
}

/// Thread-safe handle used by Dioxus UI components and native FFI bridges to feed data
/// and register telemetry / crossing callbacks.
#[derive(Clone)]
pub struct RaceNavHandle {
    tx: Sender<EngineCommand>,
}

impl RaceNavHandle {
    pub fn push_gps(&self, sample: GpsSample) {
        let _ = self.tx.send(EngineCommand::Gps(sample));
    }

    pub fn push_imu(&self, sample: ImuSample) {
        let _ = self.tx.send(EngineCommand::Imu(sample));
    }

    pub fn set_active_gate(&self, gate: ActiveGate) {
        let _ = self.tx.send(EngineCommand::SetActiveGate(gate));
    }

    pub fn update_start_gate(&self, gate: GateTriangle) {
        let _ = self.tx.send(EngineCommand::UpdateStartGate(gate));
    }

    pub fn update_finish_gate(&self, gate: GateTriangle) {
        let _ = self.tx.send(EngineCommand::UpdateFinishGate(gate));
    }

    pub fn set_race_start_time(&self, start_time_ms: Option<i64>) {
        let _ = self.tx.send(EngineCommand::SetRaceStartTime(start_time_ms));
    }

    pub fn set_rate_mode(&self, mode: RateControlMode) {
        let _ = self.tx.send(EngineCommand::SetRateMode(mode));
    }

    /// Registers a callback invoked at `EngineSettings::output_interval_ms` (e.g. 1.0 Hz).
    pub fn on_telemetry<F>(&self, id: SubscriptionId, callback: F)
    where
        F: Fn(NavSnapshot) + Send + 'static,
    {
        let _ = self
            .tx
            .send(EngineCommand::SubscribeTelemetry(id, Box::new(callback)));
    }

    pub fn remove_telemetry_listener(&self, id: SubscriptionId) {
        let _ = self.tx.send(EngineCommand::UnsubscribeTelemetry(id));
    }

    /// Registers a callback invoked immediately when a receiver-confirmed line crossing occurs.
    pub fn on_crossing<F>(&self, id: SubscriptionId, callback: F)
    where
        F: Fn(LineCrossingEvent) + Send + 'static,
    {
        let _ = self
            .tx
            .send(EngineCommand::SubscribeCrossing(id, Box::new(callback)));
    }

    pub fn remove_crossing_listener(&self, id: SubscriptionId) {
        let _ = self.tx.send(EngineCommand::UnsubscribeCrossing(id));
    }

    pub fn shutdown(&self) {
        let _ = self.tx.send(EngineCommand::Shutdown);
    }
}

/// Owns the background navigation engine thread. Dropping it cleanly shuts down the worker.
pub struct RaceNavRuntime {
    handle: RaceNavHandle,
    join_handle: Option<JoinHandle<()>>,
}

impl RaceNavRuntime {
    /// Spawns the background navigation engine thread with the provided `EngineSettings`
    /// and hardware rate controller.
    pub fn start<H: GpsHardware>(
        settings: EngineSettings,
        mut hardware: H,
    ) -> Result<Self, &'static str> {
        let origin = Self::compute_anchor_origin(&settings);
        let projector = EnuProjector::new(origin);

        let mut tracking = TrackingDomain::new(
            settings.start_gate,
            settings.finish_gate,
            settings.initial_gate,
            &projector,
        )?;
        let mut position_filter = PositionFilter::new(projector, &settings);
        let mut racing = RacingDomain::new(settings.race_start_time_ms);

        // Initialize hardware at High rate so initial GPS lock is fast
        hardware.set_sample_rate(SampleRate::High);

        let (tx, rx): (Sender<EngineCommand>, Receiver<EngineCommand>) = mpsc::channel();
        let output_interval = Duration::from_millis(settings.output_interval_ms.max(100));

        let join_handle = thread::Builder::new()
            .name("sail-nav-engine".into())
            .spawn(move || {
                let mut settings = settings;
                let mut telemetry_subs: HashMap<SubscriptionId, TelemetryCallback> = HashMap::new();
                let mut crossing_subs: HashMap<SubscriptionId, CrossingCallback> = HashMap::new();
                let mut latest_estimate = None;
                let mut last_gnss_time_ms: Option<i64> = None;
                let mut last_emit_instant = Instant::now();

                loop {
                    let elapsed = last_emit_instant.elapsed();
                    let wait_time = output_interval.saturating_sub(elapsed);

                    match rx.recv_timeout(wait_time) {
                        Ok(EngineCommand::Gps(sample)) => {
                            last_gnss_time_ms = Some(sample.timestamp_ms);
                            if let Some(est) = position_filter.update_gps(sample) {
                                latest_estimate = Some(est);
                                Self::handle_estimate(
                                    &est,
                                    &mut tracking,
                                    &mut racing,
                                    &mut hardware,
                                    &crossing_subs,
                                    &settings,
                                );
                            }
                        }
                        Ok(EngineCommand::Imu(imu)) => {
                            if let Some(est) = position_filter.update_imu(imu) {
                                latest_estimate = Some(est);
                                Self::handle_estimate(
                                    &est,
                                    &mut tracking,
                                    &mut racing,
                                    &mut hardware,
                                    &crossing_subs,
                                    &settings,
                                );
                            }
                        }
                        Ok(EngineCommand::SetActiveGate(gate)) => {
                            tracking.set_active_gate(gate);
                            racing.reset_pending();
                        }
                        Ok(EngineCommand::UpdateStartGate(gate)) => {
                            if tracking.update_start_gate(gate, &projector).is_ok()
                                && tracking.active_gate() == ActiveGate::Start
                            {
                                racing.reset_pending();
                            }
                        }
                        Ok(EngineCommand::UpdateFinishGate(gate)) => {
                            if tracking.update_finish_gate(gate, &projector).is_ok()
                                && tracking.active_gate() == ActiveGate::Finish
                            {
                                racing.reset_pending();
                            }
                        }
                        Ok(EngineCommand::SetRaceStartTime(start_ms)) => {
                            settings.race_start_time_ms = start_ms;
                            racing.set_race_start_time(start_ms);
                        }
                        Ok(EngineCommand::SetRateMode(mode)) => {
                            tracking.set_rate_mode(mode);
                            if let Some(est) = latest_estimate {
                                if let Some(new_rate) =
                                    tracking.evaluate_sample_rate(&est, &settings)
                                {
                                    hardware.set_sample_rate(new_rate);
                                }
                            }
                        }
                        Ok(EngineCommand::SubscribeTelemetry(id, cb)) => {
                            telemetry_subs.insert(id, cb);
                        }
                        Ok(EngineCommand::UnsubscribeTelemetry(id)) => {
                            telemetry_subs.remove(&id);
                        }
                        Ok(EngineCommand::SubscribeCrossing(id, cb)) => {
                            crossing_subs.insert(id, cb);
                        }
                        Ok(EngineCommand::UnsubscribeCrossing(id)) => {
                            crossing_subs.remove(&id);
                        }
                        Ok(EngineCommand::Shutdown) | Err(RecvTimeoutError::Disconnected) => {
                            break;
                        }
                        Err(RecvTimeoutError::Timeout) => {}
                    }
                    // Emit periodic telemetry snapshot at configured output_interval_ms
                    if last_emit_instant.elapsed() >= output_interval {
                        let step_ms = last_emit_instant.elapsed().as_millis() as i64;
                        last_emit_instant = Instant::now();
                        if let Some(base_est) = latest_estimate {
                            let target_gnss_ms = last_gnss_time_ms
                                .map(|t| t + step_ms)
                                .unwrap_or(base_est.timestamp_ms);
                            // Advance GNSS clock estimate smoothly between 5s Low-rate fixes
                            last_gnss_time_ms = Some(target_gnss_ms);
                            let est = position_filter
                                .extrapolate(target_gnss_ms)
                                .unwrap_or(base_est);
                            if !telemetry_subs.is_empty() {
                                let snapshot = tracking.build_snapshot(
                                    &est,
                                    &projector,
                                    racing.start_status(),
                                    &settings,
                                );
                                for cb in telemetry_subs.values() {
                                    cb(snapshot);
                                }
                            }
                        }
                    }
                }
            })
            .map_err(|_| "Failed to spawn sail-nav-engine background thread")?;
        Ok(Self {
            handle: RaceNavHandle { tx },
            join_handle: Some(join_handle),
        })
    }
    pub fn handle(&self) -> RaceNavHandle {
        self.handle.clone()
    }
    fn handle_estimate<H: GpsHardware>(
        est: &crate::types::PositionEstimate,
        tracking: &mut TrackingDomain,
        racing: &mut RacingDomain,
        hardware: &mut H,
        crossing_subs: &HashMap<SubscriptionId, CrossingCallback>,
        settings: &EngineSettings,
    ) {
        let active_gate = tracking.active_gate();
        let geom = *tracking.active_geometry();
        if let Some(event) = racing.process_estimate(est, active_gate, &geom, settings) {
            tracking.notify_crossing_confirmed(event.timestamp_ms);
            for cb in crossing_subs.values() {
                cb(event);
            }
        }
        if let Some(new_rate) = tracking.evaluate_sample_rate(est, settings) {
            hardware.set_sample_rate(new_rate);
        }
    }
    fn compute_anchor_origin(settings: &EngineSettings) -> LatLon {
        let s = settings.start_gate;
        LatLon::new(
            (s.pin_a.lat + s.pin_b.lat) * 0.5,
            (s.pin_a.lon + s.pin_b.lon) * 0.5,
        )
    }
}
impl Drop for RaceNavRuntime {
    fn drop(&mut self) {
        self.handle.shutdown();
        if let Some(jh) = self.join_handle.take() {
            let _ = jh.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::projection::Vec2;
    use crate::types::{CrossingDirection, ReferencePoint};
    use std::sync::{Arc, Mutex};

    struct DummyHardware {
        rates: Arc<Mutex<Vec<SampleRate>>>,
    }

    impl GpsHardware for DummyHardware {
        fn set_sample_rate(&mut self, rate: SampleRate) {
            self.rates.lock().unwrap().push(rate);
        }
    }

    #[test]
    fn threaded_runtime_confirms_retroactive_bow_crossing_and_emits_telemetry() {
        let origin = LatLon::new(55.7000, 13.1000);
        let proj = EnuProjector::new(origin);

        let start_gate = GateTriangle {
            pin_a: proj.to_lat_lon(Vec2::new(-50.0, 0.0)),
            pin_b: proj.to_lat_lon(Vec2::new(50.0, 0.0)),
            inside_mark: proj.to_lat_lon(Vec2::new(0.0, 200.0)),
        };

        let mut settings = EngineSettings::new(start_gate, start_gate);
        settings.output_interval_ms = 120; // Fast test tick
        settings.reference_point = ReferencePoint::Custom(6.0); // Bow is 6m ahead of receiver

        let rates = Arc::new(Mutex::new(Vec::new()));
        let hw = DummyHardware {
            rates: rates.clone(),
        };

        let runtime = RaceNavRuntime::start(settings, hw).unwrap();
        let handle = runtime.handle();

        let crossings = Arc::new(Mutex::new(Vec::new()));
        let crossings_clone = crossings.clone();
        handle.on_crossing(SubscriptionId(1), move |ev| {
            crossings_clone.lock().unwrap().push(ev);
        });

        let snapshots = Arc::new(Mutex::new(Vec::new()));
        let snapshots_clone = snapshots.clone();
        handle.on_telemetry(SubscriptionId(2), move |snap| {
            snapshots_clone.lock().unwrap().push(snap);
        });

        // Boat sails North at 4.0 m/s:
        // t = 0s: rx = -10m -> bow = -4m
        // t = 1s: rx = -6m  -> bow =  0m (bow crosses line at t = 1000ms, rx still at -6m -> pending!)
        // t = 2s: rx = -2m  -> bow = +4m
        // t = 3s: rx = +2m  -> bow = +8m (receiver crosses line -> confirms bow crossing at ~1000ms!)
        for sec in 0..=3 {
            let rx_y = -10.0 + (sec as f64) * 4.0;
            handle.push_gps(GpsSample {
                timestamp_ms: sec * 1_000,
                position: proj.to_lat_lon(Vec2::new(0.0, rx_y)),
                speed_mps: Some(4.0),
                course_deg: Some(0.0),
                true_heading_deg: Some(0.0),
                h_accuracy_m: 1.5,
            });
            thread::sleep(Duration::from_millis(40));
        }

        thread::sleep(Duration::from_millis(200));

        let recorded_crossings = crossings.lock().unwrap();
        assert_eq!(recorded_crossings.len(), 1);
        assert_eq!(recorded_crossings[0].direction, CrossingDirection::In);
        assert_eq!(recorded_crossings[0].gate, ActiveGate::Start);
        // Retroactive bow crossing should be ~1000ms (within 150ms tolerance)
        assert!((recorded_crossings[0].timestamp_ms - 1_000).abs() <= 150);

        let recorded_snaps = snapshots.lock().unwrap();
        assert!(!recorded_snaps.is_empty());
    }
}
