use std::sync::{Arc, Mutex, MutexGuard, Weak};

use crate::hw::HwInterface;
use crate::kalman::{PositionEstimate, PositionFilter};
use crate::projection::{EnuProjector, Vec2};
use crate::types::{Frequency, GeoAndImuData, GeoLibData, GeoLibSettings, GpsSample, ImuSample};

type GeoDataCallback = Box<dyn FnMut(GeoLibData) + Send + 'static>;

/// Filters GNSS and IMU data from a hardware interface and delivers the
/// filtered position to registered callbacks.
///
/// The library has no thread of its own. All work happens inside the call the
/// hardware interface makes to deliver a sample, and the callbacks registered
/// here are invoked from that same call.
///
/// A callback may call `set_frequency`, `update`, `latest` and `extrapolate`,
/// but must not call `register_callback`.
pub struct GeoLib {
    inner: Arc<Inner>,
}

struct Inner {
    state: Mutex<State>,
    callbacks: Mutex<Vec<GeoDataCallback>>,
}

struct State {
    settings: GeoLibSettings,
    /// Created at the first valid fix, which becomes the origin of the local frame.
    filter: Option<PositionFilter>,
    /// Latest IMU sample received before the filter existed.
    pending_imu: Option<ImuSample>,
    latest: Option<GeoLibData>,
    frequency: Frequency,
    hw: Option<Arc<dyn HwInterface>>,
    /// Incremented on every start and stop, so a callback left registered on a
    /// previous hardware interface is ignored.
    session: u64,
    running: bool,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

impl GeoLib {
    /// Creates a stopped library. Fails when a setting is not finite and positive.
    pub fn new(settings: GeoLibSettings) -> Result<Self, &'static str> {
        if !settings.is_valid() {
            return Err("Invalid GeoLibSettings: values must be finite and positive");
        }
        Ok(Self {
            inner: Arc::new(Inner {
                state: Mutex::new(State {
                    settings,
                    filter: None,
                    pending_imu: None,
                    latest: None,
                    frequency: Frequency::High,
                    hw: None,
                    session: 0,
                    running: false,
                }),
                callbacks: Mutex::new(Vec::new()),
            }),
        })
    }

    /// Registers a callback that receives every new filtered position.
    /// Several callbacks may be registered; they are called in registration order.
    pub fn register_callback<F>(&self, callback: F)
    where
        F: FnMut(GeoLibData) + Send + 'static,
    {
        lock(&self.inner.callbacks).push(Box::new(callback));
    }

    /// Connects to the hardware interface and begins processing its data.
    /// The current frequency is sent to the hardware.
    /// Returns `false` when already started.
    pub fn start(&self, hw: Arc<dyn HwInterface>) -> bool {
        let (session, frequency) = {
            let mut st = lock(&self.inner.state);
            if st.running {
                return false;
            }
            st.running = true;
            st.session += 1;
            st.hw = Some(hw.clone());
            (st.session, st.frequency)
        };

        let weak: Weak<Inner> = Arc::downgrade(&self.inner);
        hw.register_callback(Box::new(move |data| {
            if let Some(inner) = weak.upgrade() {
                inner.on_data(session, data);
            }
        }));
        hw.set_frequency(frequency);
        true
    }

    /// Stops processing. Data still delivered by the hardware is ignored.
    /// The filter state is kept, so a later `start` continues from it.
    pub fn stop(&self) {
        let mut st = lock(&self.inner.state);
        st.running = false;
        st.session += 1;
        st.hw = None;
    }

    pub fn is_running(&self) -> bool {
        lock(&self.inner.state).running
    }

    /// Applies new settings without resetting the filter.
    /// Returns `false` and changes nothing when the settings are invalid.
    pub fn update(&self, settings: GeoLibSettings) -> bool {
        if !settings.is_valid() {
            return false;
        }
        let mut st = lock(&self.inner.state);
        st.settings = settings;
        if let Some(filter) = st.filter.as_mut() {
            filter.apply_settings(&settings);
        }
        true
    }

    /// Sets the GNSS sampling frequency and forwards it to the hardware.
    /// Returns `false` when not started; the frequency is then sent on `start`.
    pub fn set_frequency(&self, frequency: Frequency) -> bool {
        let hw = {
            let mut st = lock(&self.inner.state);
            st.frequency = frequency;
            st.hw.clone()
        };
        match hw {
            Some(hw) => {
                hw.set_frequency(frequency);
                true
            }
            None => false,
        }
    }

    pub fn frequency(&self) -> Frequency {
        lock(&self.inner.state).frequency
    }

    pub fn settings(&self) -> GeoLibSettings {
        lock(&self.inner.state).settings
    }

    /// The most recent filtered position, if any.
    pub fn latest(&self) -> Option<GeoLibData> {
        lock(&self.inner.state).latest
    }

    /// Predicts the position at `now_ms` from the last filter state, at most
    /// 5 s ahead, without changing the filter. `None` before the first fix.
    pub fn extrapolate(&self, now_ms: i64) -> Option<GeoLibData> {
        let st = lock(&self.inner.state);
        let filter = st.filter.as_ref()?;
        let est = filter.extrapolate(now_ms)?;
        Some(to_data(filter.projector(), &est))
    }
}

impl Inner {
    fn on_data(&self, session: u64, data: GeoAndImuData) {
        let output = {
            let mut st = lock(&self.state);
            if !st.running || st.session != session {
                return;
            }
            st.process(data)
        };
        // The state lock is released here, so callbacks may call back into the library.
        if let Some(data) = output {
            for callback in lock(&self.callbacks).iter_mut() {
                callback(data);
            }
        }
    }
}

impl State {
    fn process(&mut self, data: GeoAndImuData) -> Option<GeoLibData> {
        let estimate = match data {
            GeoAndImuData::Gps(sample) => self.process_gps(sample),
            GeoAndImuData::Imu(sample) => match self.filter.as_mut() {
                Some(filter) => filter.update_imu(sample),
                None => {
                    self.pending_imu = Some(sample);
                    None
                }
            },
        }?;
        let data = to_data(self.filter.as_ref()?.projector(), &estimate);
        self.latest = Some(data);
        Some(data)
    }

    fn process_gps(&mut self, sample: GpsSample) -> Option<PositionEstimate> {
        if !sample.position.is_valid() {
            return None;
        }
        if self.filter.is_none() {
            // Only a fix the filter would accept may define the origin.
            let acc = sample.h_accuracy_m;
            if !acc.is_finite() || acc <= 0.0 || acc > self.settings.max_accuracy_m {
                return None;
            }
            let mut filter =
                PositionFilter::new(EnuProjector::new(sample.position), &self.settings);
            if let Some(imu) = self.pending_imu.take() {
                filter.update_imu(imu);
            }
            self.filter = Some(filter);
        }
        self.filter.as_mut()?.update_gps(sample)
    }
}

fn to_data(projector: &EnuProjector, est: &PositionEstimate) -> GeoLibData {
    let vel = Vec2::new(est.vx_mps, est.vy_mps);
    let speed_mps = vel.norm();
    let course_deg = if speed_mps > 1e-6 {
        vel.to_nav_degrees()
    } else {
        est.heading_deg
    };
    GeoLibData {
        timestamp_ms: est.timestamp_ms,
        position: projector.to_lat_lon(Vec2::new(est.x_m, est.y_m)),
        speed_mps,
        course_deg,
        heading_deg: est.heading_deg,
        sigma_pos_m: est.sigma_pos_m,
        sigma_speed_mps: est.sigma_speed_mps,
        imu_active: est.imu_active,
    }
}
