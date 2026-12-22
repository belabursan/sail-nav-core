use crate::types::{Frequency, GeoAndImuData};

/// Callback through which a hardware interface delivers GNSS and IMU data.
pub type DataCallback = Box<dyn FnMut(GeoAndImuData) + Send + 'static>;

/// Hardware abstraction implemented by a platform adapter (iOS CoreLocation,
/// Android FusedLocation, NMEA Bluetooth) or by `DummyHw` for tests.
///
/// Methods take `&self` so that the adapter can be shared between the library
/// and the code that owns the platform objects; implementations keep their
/// state behind a `Mutex` or similar.
///
/// `set_frequency` may be called from inside the data callback, so an
/// implementation must not hold a lock across the callback that
/// `set_frequency` also needs.
pub trait HwInterface: Send + Sync {
    /// Registers the callback that receives every GNSS fix and IMU sample.
    /// A later call replaces the earlier callback.
    fn register_callback(&self, callback: DataCallback);

    /// Requests a GNSS sampling frequency. The hardware may not be able to honour it.
    fn set_frequency(&self, frequency: Frequency);
}
