//! RacingLib: race start logic on top of `TrackingLib`.
//!
//! It adds the race clock to line tracking: whether the boat started cleanly
//! or was over the line at the start signal (OCS), and the pre-start
//! predictions time to burn and distance at gun.
//!
//! ```
//! use std::sync::Arc;
//! use racing_lib::geo_lib::{BoatSim, DummyHw, EnuProjector, LatLon, Vec2};
//! use racing_lib::{GateTriangle, RacingEvent, RacingLib, RacingLibSettings};
//!
//! let proj = EnuProjector::new(LatLon::new(55.7, 13.1));
//! let gate = GateTriangle {
//!     pin_a: proj.to_lat_lon(Vec2::new(-50.0, 0.0)),
//!     pin_b: proj.to_lat_lon(Vec2::new(50.0, 0.0)),
//!     inside_mark: proj.to_lat_lon(Vec2::new(0.0, 300.0)),
//! };
//! let mut settings = RacingLibSettings::new(gate, gate);
//! settings.race_start_time_ms = Some(10_000);
//!
//! let racing = RacingLib::new(settings).unwrap();
//! racing.register_racing_cb(|event| match event {
//!     RacingEvent::LineCrossed(c) => println!("crossed {:?}", c.direction),
//!     RacingEvent::StartStatusChanged(s) => println!("status {s:?}"),
//!     RacingEvent::Snapshot(_) => {}
//! });
//!
//! let hw = Arc::new(DummyHw::new());
//! racing.start(hw.clone());
//!
//! let mut sim = BoatSim::new(proj.origin(), 0, 0.0, 4.0).with_start_offset(0.0, -45.0);
//! sim.add_leg(20.0, 0.0, 4.0);
//! hw.play(&mut sim);
//! ```

pub mod racing_lib;
pub mod start;
pub mod types;

pub use racing_lib::RacingLib;
pub use start::{next_start_status, predict_start};
pub use types::{RacingEvent, RacingLibData, RacingLibSettings, StartPrediction, StartStatus};

// The inner libraries, so a consumer of racing-lib needs only this crate.
pub use tracking_lib;
pub use tracking_lib::geo_lib;
pub use tracking_lib::{
    ActiveGate, CrossingDirection, CrossingQuality, Frequency, FrequencyMode, GateTriangle,
    GeoLibData, GeoLibSettings, HwInterface, LatLon, LineCrossingEvent, LineMetrics, TrackingEvent,
    TrackingLibSettings,
};
