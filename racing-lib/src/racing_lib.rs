use std::sync::{Arc, Mutex, MutexGuard};

use tracking_lib::{
    ActiveGate, Frequency, FrequencyMode, GeoLibData, HwInterface, LineCrossingEvent, LineMetrics,
    TrackingEvent, TrackingLib,
};

use crate::start::{next_start_status, predict_start};
use crate::types::{RacingEvent, RacingLibData, RacingLibSettings, StartStatus};

type RacingCallback = Box<dyn FnMut(RacingEvent) + Send + 'static>;

/// In auto frequency mode, High is held from this long before the start signal...
const HIGH_BEFORE_START_MS: i64 = 60_000;
/// ...until this long after it.
const HIGH_AFTER_START_MS: i64 = 5_000;

/// Adds the race clock to line tracking: start status (OCS / clear start)
/// and pre-start predictions.
///
/// Owns a `TrackingLib` and is driven by it, in the same call in which the
/// hardware interface delivers a sample.
///
/// A callback may call `set_frequency`, `set_frequency_mode`, `update`,
/// `set_race_start_time` and `set_active_gate`, but must not register callbacks.
pub struct RacingLib {
    tracking: TrackingLib,
    inner: Arc<Inner>,
}

struct Inner {
    state: Mutex<State>,
    callbacks: Mutex<Vec<RacingCallback>>,
}

struct State {
    race_start_time_ms: Option<i64>,
    start_status: Option<StartStatus>,
    /// Crossing confirmed since the last metrics, for the start decision.
    recent_crossing: Option<LineCrossingEvent>,
    latest: Option<RacingLibData>,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

impl RacingLib {
    /// Creates a stopped library. Fails on invalid settings or a degenerate gate.
    pub fn new(settings: RacingLibSettings) -> Result<Self, &'static str> {
        let tracking = TrackingLib::new(settings.tracking)?;
        let inner = Arc::new(Inner {
            state: Mutex::new(State {
                race_start_time_ms: settings.race_start_time_ms,
                start_status: settings.race_start_time_ms.map(|_| StartStatus::PreStart),
                recent_crossing: None,
                latest: None,
            }),
            callbacks: Mutex::new(Vec::new()),
        });

        // A weak reference: TrackingLib stores this closure and RacingLib owns TrackingLib.
        let weak = Arc::downgrade(&inner);
        tracking.register_tracking_cb(move |event| {
            if let Some(inner) = weak.upgrade() {
                inner.on_tracking_event(event);
            }
        });

        let lib = Self { tracking, inner };
        lib.apply_high_frequency_window();
        Ok(lib)
    }

    /// Registers a callback for line crossings, start status changes and race snapshots.
    pub fn register_racing_cb<F>(&self, callback: F)
    where
        F: FnMut(RacingEvent) + Send + 'static,
    {
        lock(&self.inner.callbacks).push(Box::new(callback));
    }

    /// Registers a callback for the events of the inner TrackingLib.
    /// For one event it is called after the racing callbacks.
    pub fn register_tracking_cb<F>(&self, callback: F)
    where
        F: FnMut(TrackingEvent) + Send + 'static,
    {
        self.tracking.register_tracking_cb(callback);
    }

    /// Registers a callback for the filtered positions of the inner GeoLib.
    pub fn register_geo_data_cb<F>(&self, callback: F)
    where
        F: FnMut(GeoLibData) + Send + 'static,
    {
        self.tracking.register_geo_data_cb(callback);
    }

    /// Connects to the hardware interface and begins processing.
    /// Returns `false` when already started.
    pub fn start(&self, hw: Arc<dyn HwInterface>) -> bool {
        self.tracking.start(hw)
    }

    /// Stops processing. State is kept for a later `start`.
    pub fn stop(&self) {
        self.tracking.stop();
    }

    pub fn is_running(&self) -> bool {
        self.tracking.is_running()
    }

    /// Applies new settings without resetting the position filter.
    /// A changed start time restarts the start status at `PreStart`.
    /// Returns `false` and changes nothing when the settings are invalid.
    pub fn update(&self, settings: RacingLibSettings) -> bool {
        if !self.tracking.update(settings.tracking) {
            return false;
        }
        if lock(&self.inner.state).race_start_time_ms != settings.race_start_time_ms {
            self.set_race_start_time(settings.race_start_time_ms);
        } else {
            self.apply_high_frequency_window();
        }
        true
    }

    /// Sets, moves or removes (`None`) the start signal time and restarts the
    /// start status at `PreStart`.
    pub fn set_race_start_time(&self, race_start_time_ms: Option<i64>) {
        {
            let mut st = lock(&self.inner.state);
            st.race_start_time_ms = race_start_time_ms;
            st.start_status = race_start_time_ms.map(|_| StartStatus::PreStart);
            st.recent_crossing = None;
        }
        self.apply_high_frequency_window();
    }

    /// Switches between the start and the finish triangle.
    pub fn set_active_gate(&self, gate: ActiveGate) {
        self.tracking.set_active_gate(gate);
        self.apply_high_frequency_window();
    }

    pub fn active_gate(&self) -> ActiveGate {
        self.tracking.active_gate()
    }

    /// Fixes the GNSS frequency (`FrequencyMode::Manual`) and forwards it to the hardware.
    /// Returns `false` when not started; the frequency is then sent on `start`.
    pub fn set_frequency(&self, frequency: Frequency) -> bool {
        self.tracking.set_frequency(frequency)
    }

    /// Chooses who decides the frequency: the consumer (`Manual`) or the libraries (`Auto`).
    pub fn set_frequency_mode(&self, mode: FrequencyMode) {
        self.tracking.set_frequency_mode(mode);
    }

    /// The frequency currently requested from the hardware.
    pub fn frequency(&self) -> Frequency {
        self.tracking.frequency()
    }

    pub fn settings(&self) -> RacingLibSettings {
        RacingLibSettings {
            tracking: self.tracking.settings(),
            race_start_time_ms: lock(&self.inner.state).race_start_time_ms,
        }
    }

    /// `None` when no start time is set.
    pub fn start_status(&self) -> Option<StartStatus> {
        lock(&self.inner.state).start_status
    }

    /// The most recently delivered snapshot, if any.
    pub fn latest(&self) -> Option<RacingLibData> {
        lock(&self.inner.state).latest
    }

    /// The inner TrackingLib (and through it GeoLib) for read access.
    pub fn tracking(&self) -> &TrackingLib {
        &self.tracking
    }

    /// Tells TrackingLib's auto frequency to stay High around the start signal
    /// while the start gate is active.
    fn apply_high_frequency_window(&self) {
        let start_ms = lock(&self.inner.state).race_start_time_ms;
        let window = match (start_ms, self.tracking.active_gate()) {
            (Some(start_ms), ActiveGate::Start) => Some((
                start_ms - HIGH_BEFORE_START_MS,
                start_ms + HIGH_AFTER_START_MS,
            )),
            _ => None,
        };
        self.tracking.set_high_frequency_window(window);
    }
}

impl Inner {
    fn on_tracking_event(&self, event: TrackingEvent) {
        let events = lock(&self.state).process(event);
        // The state lock is released here, so callbacks may call back into the library.
        let mut callbacks = lock(&self.callbacks);
        for event in events {
            for callback in callbacks.iter_mut() {
                callback(event);
            }
        }
    }
}

impl State {
    fn process(&mut self, event: TrackingEvent) -> Vec<RacingEvent> {
        match event {
            TrackingEvent::Crossing(crossing) => {
                self.recent_crossing = Some(crossing);
                vec![RacingEvent::LineCrossed(crossing)]
            }
            TrackingEvent::Metrics(metrics) => self.process_metrics(metrics),
        }
    }

    fn process_metrics(&mut self, metrics: LineMetrics) -> Vec<RacingEvent> {
        let mut events = Vec::new();
        let crossing = self.recent_crossing.take();

        match self.race_start_time_ms {
            // Start legality is only followed on the start gate
            Some(start_ms) if metrics.active_gate == ActiveGate::Start => {
                let next =
                    next_start_status(self.start_status, start_ms, &metrics, crossing.as_ref());
                if self.start_status != Some(next) {
                    self.start_status = Some(next);
                    events.push(RacingEvent::StartStatusChanged(next));
                }
            }
            Some(_) => {}
            None => self.start_status = None,
        }

        let start_prediction = match self.race_start_time_ms {
            Some(start_ms) if metrics.active_gate == ActiveGate::Start => {
                Some(predict_start(&metrics, start_ms))
            }
            _ => None,
        };

        let snapshot = RacingLibData {
            line: metrics,
            start_status: self.start_status,
            start_prediction,
            time_to_start_s: self
                .race_start_time_ms
                .map(|start_ms| (start_ms - metrics.timestamp_ms) as f64 / 1000.0),
        };
        self.latest = Some(snapshot);
        events.push(RacingEvent::Snapshot(snapshot));
        events
    }
}
