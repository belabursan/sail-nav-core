use std::sync::{Arc, Mutex, MutexGuard, Weak};

use geo_lib::{
    EnuProjector, Frequency, GeoLib, GeoLibData, HwInterface, LatLon, PositionEstimate, Vec2,
};

use crate::crossing::CrossingDetector;
use crate::line_tracker::LineTracker;
use crate::types::{ActiveGate, FrequencyMode, LineMetrics, TrackingEvent, TrackingLibSettings};

type TrackingCallback = Box<dyn FnMut(TrackingEvent) + Send + 'static>;

/// Tracks the boat relative to the active start or finish line.
///
/// Owns a `GeoLib` and is driven by it: every filtered position produces, in
/// the same call, any line crossing event and (at most once per
/// `output_interval_ms`) the line metrics.
///
/// A callback may call `set_frequency`, `set_frequency_mode`, `update` and
/// `set_active_gate`, but must not register callbacks.
pub struct TrackingLib {
    geo: Arc<GeoLib>,
    inner: Arc<Inner>,
}

struct Inner {
    state: Mutex<State>,
    callbacks: Mutex<Vec<TrackingCallback>>,
}

struct State {
    settings: TrackingLibSettings,
    /// Local frame anchored at the midpoint of the first start line.
    projector: EnuProjector,
    tracker: LineTracker,
    detector: CrossingDetector,
    latest_estimate: Option<PositionEstimate>,
    latest_metrics: Option<LineMetrics>,
    last_metrics_ms: Option<i64>,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

impl TrackingLib {
    /// Creates a stopped library. Fails on invalid settings or a degenerate gate.
    pub fn new(settings: TrackingLibSettings) -> Result<Self, &'static str> {
        settings.check_values()?;
        let s = settings.start_gate;
        let projector = EnuProjector::new(LatLon::new(
            (s.pin_a.lat + s.pin_b.lat) * 0.5,
            (s.pin_a.lon + s.pin_b.lon) * 0.5,
        ));
        let tracker = LineTracker::new(
            settings.start_gate,
            settings.finish_gate,
            settings.active_gate,
            &projector,
        )?;
        let geo = Arc::new(GeoLib::new(settings.geo)?);

        let inner = Arc::new(Inner {
            state: Mutex::new(State {
                settings,
                projector,
                tracker,
                detector: CrossingDetector::new(),
                latest_estimate: None,
                latest_metrics: None,
                last_metrics_ms: None,
            }),
            callbacks: Mutex::new(Vec::new()),
        });

        // Weak references: GeoLib stores this closure, so strong ones would form a cycle.
        let (weak_inner, weak_geo) = (Arc::downgrade(&inner), Arc::downgrade(&geo));
        geo.register_callback(move |data| {
            if let Some(inner) = weak_inner.upgrade() {
                inner.on_geo_data(&weak_geo, data);
            }
        });

        Ok(Self { geo, inner })
    }

    /// Registers a callback for line crossings and line metrics.
    pub fn register_tracking_cb<F>(&self, callback: F)
    where
        F: FnMut(TrackingEvent) + Send + 'static,
    {
        lock(&self.inner.callbacks).push(Box::new(callback));
    }

    /// Registers a callback for the filtered positions of the inner GeoLib.
    /// For one position it is called after the tracking callbacks.
    pub fn register_geo_data_cb<F>(&self, callback: F)
    where
        F: FnMut(GeoLibData) + Send + 'static,
    {
        self.geo.register_callback(callback);
    }

    /// Connects to the hardware interface and begins processing.
    /// Returns `false` when already started.
    pub fn start(&self, hw: Arc<dyn HwInterface>) -> bool {
        self.geo.start(hw)
    }

    /// Stops processing. State is kept for a later `start`.
    pub fn stop(&self) {
        self.geo.stop();
    }

    pub fn is_running(&self) -> bool {
        self.geo.is_running()
    }

    /// Applies new settings without resetting the position filter.
    /// A changed gate or active gate takes effect with the next position.
    /// Returns `false` and changes nothing when the settings are invalid.
    pub fn update(&self, settings: TrackingLibSettings) -> bool {
        if settings.check_values().is_err() {
            return false;
        }
        let mut st = lock(&self.inner.state);
        // Validate the gates before touching anything
        if LineTracker::new(
            settings.start_gate,
            settings.finish_gate,
            settings.active_gate,
            &st.projector,
        )
        .is_err()
        {
            return false;
        }
        let old = st.settings;
        let projector = st.projector;
        let mut active_line_changed = false;

        if settings.start_gate != old.start_gate {
            let _ = st
                .tracker
                .update_start_gate(settings.start_gate, &projector);
            active_line_changed |= st.tracker.active_gate() == ActiveGate::Start;
        }
        if settings.finish_gate != old.finish_gate {
            let _ = st
                .tracker
                .update_finish_gate(settings.finish_gate, &projector);
            active_line_changed |= st.tracker.active_gate() == ActiveGate::Finish;
        }
        if settings.active_gate != st.tracker.active_gate() {
            st.tracker.set_active_gate(settings.active_gate);
            active_line_changed = true;
        }
        if active_line_changed {
            st.detector.reset_pending();
        }
        st.settings = settings;
        drop(st);
        self.geo.update(settings.geo)
    }

    /// Switches between the start and the finish triangle.
    pub fn set_active_gate(&self, gate: ActiveGate) {
        let mut st = lock(&self.inner.state);
        if st.tracker.active_gate() != gate {
            st.tracker.set_active_gate(gate);
            st.detector.reset_pending();
            st.settings.active_gate = gate;
        }
    }

    pub fn active_gate(&self) -> ActiveGate {
        lock(&self.inner.state).tracker.active_gate()
    }

    /// Fixes the GNSS frequency (`FrequencyMode::Manual`) and forwards it to the hardware.
    /// Returns `false` when not started; the frequency is then sent on `start`.
    pub fn set_frequency(&self, frequency: Frequency) -> bool {
        lock(&self.inner.state)
            .tracker
            .set_frequency_mode(FrequencyMode::Manual(frequency));
        self.geo.set_frequency(frequency)
    }

    /// Chooses who decides the frequency. Switching to `Auto` re-evaluates at once
    /// when a position is known.
    pub fn set_frequency_mode(&self, mode: FrequencyMode) {
        let change = {
            let mut st = lock(&self.inner.state);
            st.tracker.set_frequency_mode(mode);
            match mode {
                FrequencyMode::Manual(frequency) => Some(frequency),
                FrequencyMode::Auto => {
                    let State {
                        tracker,
                        settings,
                        latest_estimate,
                        ..
                    } = &mut *st;
                    latest_estimate
                        .as_ref()
                        .and_then(|est| tracker.evaluate_frequency(est, settings))
                }
            }
        };
        if let Some(frequency) = change {
            self.geo.set_frequency(frequency);
        }
    }

    pub fn frequency_mode(&self) -> FrequencyMode {
        lock(&self.inner.state).tracker.frequency_mode()
    }

    /// The frequency currently requested from the hardware.
    pub fn frequency(&self) -> Frequency {
        self.geo.frequency()
    }

    /// In auto mode, holds the frequency at High while GNSS time is within
    /// `[from_ms, to_ms]`, for example around a start signal. `None` removes the window.
    pub fn set_high_frequency_window(&self, window: Option<(i64, i64)>) {
        lock(&self.inner.state)
            .tracker
            .set_high_frequency_window(window);
    }

    pub fn settings(&self) -> TrackingLibSettings {
        lock(&self.inner.state).settings
    }

    /// The most recently delivered line metrics, if any.
    pub fn latest_metrics(&self) -> Option<LineMetrics> {
        lock(&self.inner.state).latest_metrics
    }

    /// The inner GeoLib, for `latest` and `extrapolate`.
    pub fn geo(&self) -> &GeoLib {
        &self.geo
    }
}

impl Inner {
    fn on_geo_data(&self, geo: &Weak<GeoLib>, data: GeoLibData) {
        let (events, frequency) = lock(&self.state).process(data);
        // The state lock is released here, so callbacks may call back into the library.
        if let Some(frequency) = frequency
            && let Some(geo) = geo.upgrade()
        {
            geo.set_frequency(frequency);
        }
        if !events.is_empty() {
            let mut callbacks = lock(&self.callbacks);
            for event in events {
                for callback in callbacks.iter_mut() {
                    callback(event);
                }
            }
        }
    }
}

impl State {
    fn process(&mut self, data: GeoLibData) -> (Vec<TrackingEvent>, Option<Frequency>) {
        let est = self.to_local(&data);
        self.latest_estimate = Some(est);
        let mut events = Vec::new();

        let active_gate = self.tracker.active_gate();
        let geom = *self.tracker.active_geometry();
        if let Some(event) = self.detector.process_estimate(
            &est,
            active_gate,
            &geom,
            self.settings.bow_offset_m,
            self.settings.crossing_confirm_timeout_ms,
        ) {
            self.tracker.notify_crossing_confirmed(event.timestamp_ms);
            events.push(TrackingEvent::Crossing(event));
        }

        let frequency = self.tracker.evaluate_frequency(&est, &self.settings);

        let due = self.last_metrics_ms.is_none_or(|last| {
            est.timestamp_ms < last
                || est.timestamp_ms - last >= self.settings.output_interval_ms as i64
        });
        if due {
            self.last_metrics_ms = Some(est.timestamp_ms);
            let metrics = self
                .tracker
                .build_metrics(&est, &self.projector, &self.settings);
            self.latest_metrics = Some(metrics);
            events.push(TrackingEvent::Metrics(metrics));
        }

        (events, frequency)
    }

    /// Converts a filtered position into this library's local frame.
    fn to_local(&self, data: &GeoLibData) -> PositionEstimate {
        let pos = self.projector.to_enu(data.position);
        let vel = Vec2::from_nav_degrees(data.course_deg).scale(data.speed_mps);
        PositionEstimate {
            timestamp_ms: data.timestamp_ms,
            x_m: pos.x,
            y_m: pos.y,
            vx_mps: vel.x,
            vy_mps: vel.y,
            sigma_pos_m: data.sigma_pos_m,
            sigma_speed_mps: data.sigma_speed_mps,
            heading_deg: data.heading_deg,
            imu_active: data.imu_active,
        }
    }
}
