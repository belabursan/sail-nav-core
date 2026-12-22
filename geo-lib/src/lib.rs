//! GeoLib: turns raw GNSS fixes (and optional IMU samples) from a hardware
//! interface into a filtered position, delivered through callbacks.
//!
//! ```
//! use std::sync::Arc;
//! use geo_lib::{BoatSim, DummyHw, GeoLib, GeoLibSettings, LatLon};
//!
//! let geo = GeoLib::new(GeoLibSettings::default()).unwrap();
//! geo.register_callback(|data| println!("{:?}", data.position));
//!
//! let hw = Arc::new(DummyHw::new());
//! geo.start(hw.clone());
//!
//! let mut sim = BoatSim::new(LatLon::new(55.7, 13.1), 0, 0.0, 3.0);
//! sim.add_leg(10.0, 0.0, 3.0);
//! hw.play(&mut sim);
//! ```

pub mod dummy_hw;
pub mod geo_lib;
pub mod hw;
pub mod kalman;
pub mod projection;
pub mod types;

pub use dummy_hw::{BoatSim, DummyHw, TruthPoint};
pub use geo_lib::GeoLib;
pub use hw::{DataCallback, HwInterface};
pub use kalman::{PositionEstimate, PositionFilter};
pub use projection::{EnuProjector, Vec2};
pub use types::{
    Frequency, GeoAndImuData, GeoLibData, GeoLibSettings, GpsSample, ImuSample, LatLon,
};
