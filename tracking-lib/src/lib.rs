//! TrackingLib: follows a boat relative to a start or finish line.
//!
//! It wraps `GeoLib`, so it is started on the same kind of hardware interface,
//! and adds two outputs through its callback: an event for every crossing of
//! the active line, and periodic line metrics (distance, closing speed, ETA).
//!
//! ```
//! use std::sync::Arc;
//! use geo_lib::{BoatSim, DummyHw, EnuProjector, LatLon, Vec2};
//! use tracking_lib::{GateTriangle, TrackingEvent, TrackingLib, TrackingLibSettings};
//!
//! let proj = EnuProjector::new(LatLon::new(55.7, 13.1));
//! let gate = GateTriangle {
//!     pin_a: proj.to_lat_lon(Vec2::new(-50.0, 0.0)),
//!     pin_b: proj.to_lat_lon(Vec2::new(50.0, 0.0)),
//!     inside_mark: proj.to_lat_lon(Vec2::new(0.0, 300.0)),
//! };
//! let tracking = TrackingLib::new(TrackingLibSettings::new(gate, gate)).unwrap();
//! tracking.register_tracking_cb(|event| {
//!     if let TrackingEvent::Crossing(c) = event {
//!         println!("crossed {:?} at {} ms", c.direction, c.timestamp_ms);
//!     }
//! });
//!
//! let hw = Arc::new(DummyHw::new());
//! tracking.start(hw.clone());
//!
//! let mut sim = BoatSim::new(proj.origin(), 0, 0.0, 4.0).with_start_offset(0.0, -40.0);
//! sim.add_leg(20.0, 0.0, 4.0);
//! hw.play(&mut sim);
//! ```

pub mod crossing;
pub mod gate;
pub mod line_tracker;
pub mod tracking_lib;
pub mod types;

pub use crossing::CrossingDetector;
pub use gate::{GateGeometry, SegmentCrossing};
pub use line_tracker::LineTracker;
pub use tracking_lib::TrackingLib;
pub use types::{
    ActiveGate, CrossingDirection, CrossingQuality, FrequencyMode, GateTriangle, LineCrossingEvent,
    LineMetrics, TrackingEvent, TrackingLibSettings,
};

// The inner library, so a consumer of tracking-lib needs only this crate.
pub use geo_lib;
pub use geo_lib::{Frequency, GeoLibData, GeoLibSettings, HwInterface, LatLon};
