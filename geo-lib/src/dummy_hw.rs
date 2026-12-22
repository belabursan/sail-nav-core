//! A hardware interface without hardware, and a boat simulator to feed it.
//!
//! `DummyHw` implements `HwInterface`. Data reaches the registered callback in
//! one of three ways:
//!
//! - `push_gps` / `push_imu`: one hand-made sample,
//! - `play`: a whole `BoatSim` scenario, as fast as possible (for tests),
//! - `play_realtime`: the same, paced by the wall clock (for a demo app).
//!
//! The simulator reads the requested frequency before every step, so a
//! `set_frequency` call made while playing changes the fix interval from the
//! next fix on, as with real hardware.

use std::collections::VecDeque;
use std::sync::Mutex;
use std::thread;
use std::time::Duration;

use crate::hw::{DataCallback, HwInterface};
use crate::projection::{EnuProjector, Vec2};
use crate::types::{Frequency, GeoAndImuData, GpsSample, ImuSample, LatLon};

/// Hardware interface stand-in for tests and demos.
pub struct DummyHw {
    callback: Mutex<Option<DataCallback>>,
    frequency: Mutex<Frequency>,
    frequency_log: Mutex<Vec<Frequency>>,
}

impl Default for DummyHw {
    fn default() -> Self {
        Self::new()
    }
}

impl DummyHw {
    pub fn new() -> Self {
        Self {
            callback: Mutex::new(None),
            frequency: Mutex::new(Frequency::High),
            frequency_log: Mutex::new(Vec::new()),
        }
    }

    /// Delivers one item to the registered callback. Does nothing without a callback.
    pub fn push(&self, data: GeoAndImuData) {
        let mut guard = self.callback.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(callback) = guard.as_mut() {
            callback(data);
        }
    }

    pub fn push_gps(&self, sample: GpsSample) {
        self.push(GeoAndImuData::Gps(sample));
    }

    pub fn push_imu(&self, sample: ImuSample) {
        self.push(GeoAndImuData::Imu(sample));
    }

    /// Runs the simulation to its end, delivering every sample immediately.
    /// Returns the number of samples delivered.
    pub fn play(&self, sim: &mut BoatSim) -> usize {
        let mut count = 0;
        while let Some(batch) = sim.advance(self.frequency()) {
            for data in batch {
                self.push(data);
                count += 1;
            }
        }
        count
    }

    /// Runs the simulation paced by the wall clock. `time_scale` 1.0 is real
    /// time, 10.0 is ten times faster. Blocks until the simulation ends.
    pub fn play_realtime(&self, sim: &mut BoatSim, time_scale: f64) -> usize {
        let scale = if time_scale.is_finite() && time_scale > 0.0 {
            time_scale
        } else {
            1.0
        };
        let mut count = 0;
        let mut last_ms = sim.time_ms();
        while let Some(batch) = sim.advance(self.frequency()) {
            for data in batch {
                let wait_ms = (data.timestamp_ms() - last_ms).max(0) as f64 / scale;
                if wait_ms >= 1.0 {
                    thread::sleep(Duration::from_micros((wait_ms * 1000.0) as u64));
                }
                last_ms = data.timestamp_ms();
                self.push(data);
                count += 1;
            }
        }
        count
    }

    /// The frequency most recently requested through `set_frequency`.
    pub fn frequency(&self) -> Frequency {
        *self.frequency.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Every frequency requested so far, in order.
    pub fn frequency_log(&self) -> Vec<Frequency> {
        self.frequency_log
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    pub fn has_callback(&self) -> bool {
        self.callback
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .is_some()
    }
}

impl HwInterface for DummyHw {
    fn register_callback(&self, callback: DataCallback) {
        *self.callback.lock().unwrap_or_else(|e| e.into_inner()) = Some(callback);
    }

    fn set_frequency(&self, frequency: Frequency) {
        *self.frequency.lock().unwrap_or_else(|e| e.into_inner()) = frequency;
        self.frequency_log
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(frequency);
    }
}

/// True boat state at the time of one emitted GNSS fix.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TruthPoint {
    pub timestamp_ms: i64,
    pub position: LatLon,
    pub speed_mps: f64,
    pub course_deg: f64,
}

#[derive(Debug, Clone, Copy)]
struct Leg {
    remaining_ms: i64,
    course_deg: f64,
    speed_mps: f64,
}

#[derive(Debug, Clone, Copy)]
struct Glitch {
    at_ms: i64,
    east_m: f64,
    north_m: f64,
}

/// Simulation step in milliseconds.
const STEP_MS: i64 = 20;

/// Simulates a boat sailing a list of legs and produces the GNSS fixes and
/// IMU samples a receiver on board would deliver.
///
/// Each leg has a target course and speed. The boat turns and accelerates
/// toward them at limited rates, so a course change looks like a tack rather
/// than a jump. Fixes can carry seeded noise and scripted position jumps.
/// The same seed always gives the same data.
pub struct BoatSim {
    projector: EnuProjector,
    time_ms: i64,
    pos: Vec2,
    course_deg: f64,
    speed_mps: f64,
    legs: VecDeque<Leg>,
    turn_rate_deg_s: f64,
    accel_mps2: f64,
    high_rate_interval_ms: i64,
    imu_interval_ms: Option<i64>,
    noise_m: f64,
    h_accuracy_m: f64,
    rng: Lcg,
    glitches: Vec<Glitch>,
    last_gps_ms: Option<i64>,
    last_imu_ms: i64,
    truth: Vec<TruthPoint>,
}

impl BoatSim {
    /// A boat at `origin` at `start_time_ms`, already moving on `course_deg` at `speed_mps`.
    ///
    /// Defaults: fixes every 1000 ms at `Frequency::High`, no IMU, no noise,
    /// reported accuracy 2.0 m, turn rate 20 deg/s, acceleration 0.5 m/s².
    pub fn new(origin: LatLon, start_time_ms: i64, course_deg: f64, speed_mps: f64) -> Self {
        Self {
            projector: EnuProjector::new(origin),
            time_ms: start_time_ms,
            pos: Vec2::new(0.0, 0.0),
            course_deg: course_deg.rem_euclid(360.0),
            speed_mps: speed_mps.max(0.0),
            legs: VecDeque::new(),
            turn_rate_deg_s: 20.0,
            accel_mps2: 0.5,
            high_rate_interval_ms: 1_000,
            imu_interval_ms: None,
            noise_m: 0.0,
            h_accuracy_m: 2.0,
            rng: Lcg::new(1),
            glitches: Vec::new(),
            last_gps_ms: None,
            last_imu_ms: start_time_ms,
            truth: Vec::new(),
        }
    }

    /// Starts the boat this many meters east and north of the origin.
    pub fn with_start_offset(mut self, east_m: f64, north_m: f64) -> Self {
        self.pos = Vec2::new(east_m, north_m);
        self
    }

    /// Fix interval used at `Frequency::High` (for example 200 for a 5 Hz receiver).
    pub fn with_high_rate_interval_ms(mut self, interval_ms: i64) -> Self {
        self.high_rate_interval_ms = interval_ms.max(STEP_MS);
        self
    }

    /// Also emits IMU samples at this interval (for example 100 for 10 Hz).
    pub fn with_imu(mut self, interval_ms: i64) -> Self {
        self.imu_interval_ms = Some(interval_ms.max(STEP_MS));
        self
    }

    /// Adds Gaussian position noise with this standard deviation per axis,
    /// and reports it as the fix accuracy.
    pub fn with_noise(mut self, sigma_m: f64, seed: u64) -> Self {
        self.noise_m = sigma_m.max(0.0);
        self.h_accuracy_m = sigma_m.max(1.0);
        self.rng = Lcg::new(seed);
        self
    }

    /// Accuracy radius reported in every fix.
    pub fn with_reported_accuracy(mut self, h_accuracy_m: f64) -> Self {
        self.h_accuracy_m = h_accuracy_m;
        self
    }

    /// How fast the boat turns (deg/s) and changes speed (m/s²) toward a leg's targets.
    pub fn with_agility(mut self, turn_rate_deg_s: f64, accel_mps2: f64) -> Self {
        self.turn_rate_deg_s = turn_rate_deg_s.abs();
        self.accel_mps2 = accel_mps2.abs();
        self
    }

    /// Appends a leg: sail for `duration_s` toward the given course and speed.
    pub fn add_leg(&mut self, duration_s: f64, course_deg: f64, speed_mps: f64) -> &mut Self {
        self.legs.push_back(Leg {
            remaining_ms: (duration_s * 1000.0).round() as i64,
            course_deg: course_deg.rem_euclid(360.0),
            speed_mps: speed_mps.max(0.0),
        });
        self
    }

    /// Displaces the first fix at or after `at_ms` by the given offset,
    /// imitating a multipath spike. The true track is not affected.
    pub fn add_glitch(&mut self, at_ms: i64, east_m: f64, north_m: f64) -> &mut Self {
        self.glitches.push(Glitch {
            at_ms,
            east_m,
            north_m,
        });
        self
    }

    pub fn time_ms(&self) -> i64 {
        self.time_ms
    }

    /// The true position right now.
    pub fn true_position(&self) -> LatLon {
        self.projector.to_lat_lon(self.pos)
    }

    /// The true state at every fix emitted so far.
    pub fn truth(&self) -> &[TruthPoint] {
        &self.truth
    }

    /// The true state at the fix with this timestamp.
    pub fn truth_at(&self, timestamp_ms: i64) -> Option<TruthPoint> {
        self.truth
            .iter()
            .find(|t| t.timestamp_ms == timestamp_ms)
            .copied()
    }

    /// Projector of the simulator's local frame (origin as given to `new`).
    pub fn projector(&self) -> &EnuProjector {
        &self.projector
    }

    /// Advances the simulation by one step and returns the samples that became
    /// due, IMU before GNSS. Returns `None` when all legs are sailed.
    ///
    /// The first call returns the fix at the start time without moving the boat.
    pub fn advance(&mut self, frequency: Frequency) -> Option<Vec<GeoAndImuData>> {
        let mut out = Vec::new();

        if self.last_gps_ms.is_none() {
            out.push(self.make_fix());
            return Some(out);
        }

        while self.legs.front().is_some_and(|leg| leg.remaining_ms <= 0) {
            self.legs.pop_front();
        }
        let leg = self.legs.front_mut()?;
        leg.remaining_ms -= STEP_MS;
        let (target_course, target_speed) = (leg.course_deg, leg.speed_mps);

        let dt = STEP_MS as f64 / 1000.0;
        let v0 = Vec2::from_nav_degrees(self.course_deg).scale(self.speed_mps);

        // Turn the shortest way toward the target course, at the limited rate.
        let diff = (target_course - self.course_deg + 180.0).rem_euclid(360.0) - 180.0;
        let max_turn = self.turn_rate_deg_s * dt;
        let turn = diff.clamp(-max_turn, max_turn);
        self.course_deg = (self.course_deg + turn).rem_euclid(360.0);

        let max_dv = self.accel_mps2 * dt;
        self.speed_mps += (target_speed - self.speed_mps).clamp(-max_dv, max_dv);

        let v1 = Vec2::from_nav_degrees(self.course_deg).scale(self.speed_mps);
        self.pos = self.pos.add(v0.add(v1).scale(0.5 * dt));
        self.time_ms += STEP_MS;

        if let Some(interval) = self.imu_interval_ms
            && self.time_ms - self.last_imu_ms >= interval
        {
            self.last_imu_ms = self.time_ms;
            let accel = v1.sub(v0).scale(1.0 / dt);
            out.push(GeoAndImuData::Imu(ImuSample {
                timestamp_ms: self.time_ms,
                accel_enu_mps2: Some((accel.x, accel.y)),
                yaw_rate_rad_s: Some(turn.to_radians() / dt),
                true_heading_deg: Some(self.course_deg),
            }));
        }

        let gps_interval = frequency
            .target_interval_ms()
            .map(|ms| ms as i64)
            .unwrap_or(self.high_rate_interval_ms);
        if self
            .last_gps_ms
            .is_none_or(|last| self.time_ms - last >= gps_interval)
        {
            out.push(self.make_fix());
        }

        Some(out)
    }

    fn make_fix(&mut self) -> GeoAndImuData {
        self.last_gps_ms = Some(self.time_ms);
        self.truth.push(TruthPoint {
            timestamp_ms: self.time_ms,
            position: self.projector.to_lat_lon(self.pos),
            speed_mps: self.speed_mps,
            course_deg: self.course_deg,
        });

        let mut measured = self.pos;
        if self.noise_m > 0.0 {
            measured = measured.add(Vec2::new(
                self.rng.gaussian() * self.noise_m,
                self.rng.gaussian() * self.noise_m,
            ));
        }
        if let Some(index) = self.glitches.iter().position(|g| g.at_ms <= self.time_ms) {
            let glitch = self.glitches.remove(index);
            measured = measured.add(Vec2::new(glitch.east_m, glitch.north_m));
        }

        GeoAndImuData::Gps(GpsSample {
            timestamp_ms: self.time_ms,
            position: self.projector.to_lat_lon(measured),
            speed_mps: Some(self.speed_mps),
            course_deg: Some(self.course_deg),
            true_heading_deg: Some(self.course_deg),
            h_accuracy_m: self.h_accuracy_m,
        })
    }
}

/// Small deterministic random generator, so the crate needs no dependency.
struct Lcg(u64);

impl Lcg {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15).wrapping_add(1))
    }

    /// Uniform in [0, 1).
    fn uniform(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Approximately standard normal (sum of twelve uniforms).
    fn gaussian(&mut self) -> f64 {
        (0..12).map(|_| self.uniform()).sum::<f64>() - 6.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gps_times(sim: &mut BoatSim, frequency: Frequency) -> Vec<i64> {
        let mut times = Vec::new();
        while let Some(batch) = sim.advance(frequency) {
            for data in batch {
                if let GeoAndImuData::Gps(s) = data {
                    times.push(s.timestamp_ms);
                }
            }
        }
        times
    }

    #[test]
    fn straight_leg_covers_the_expected_distance() {
        let mut sim = BoatSim::new(LatLon::new(55.7, 13.1), 0, 0.0, 4.0);
        sim.add_leg(10.0, 0.0, 4.0);
        let times = gps_times(&mut sim, Frequency::High);
        assert_eq!(times.len(), 11); // t = 0, 1, ..., 10 s
        let end = sim.projector().to_enu(sim.true_position());
        assert!(end.x.abs() < 1e-6);
        assert!((end.y - 40.0).abs() < 1e-6);
    }

    #[test]
    fn fix_interval_follows_frequency() {
        let origin = LatLon::new(55.7, 13.1);
        let mut low = BoatSim::new(origin, 0, 0.0, 4.0);
        low.add_leg(20.0, 0.0, 4.0);
        assert_eq!(
            gps_times(&mut low, Frequency::Low),
            [0, 5_000, 10_000, 15_000, 20_000]
        );

        let mut fast = BoatSim::new(origin, 0, 0.0, 4.0).with_high_rate_interval_ms(200);
        fast.add_leg(1.0, 0.0, 4.0);
        assert_eq!(gps_times(&mut fast, Frequency::High).len(), 6);
    }

    #[test]
    fn same_seed_gives_same_noise() {
        let run = |seed| {
            let mut sim = BoatSim::new(LatLon::new(55.7, 13.1), 0, 90.0, 3.0).with_noise(2.0, seed);
            sim.add_leg(5.0, 90.0, 3.0);
            let mut fixes = Vec::new();
            while let Some(batch) = sim.advance(Frequency::High) {
                fixes.extend(batch);
            }
            fixes
        };
        assert_eq!(run(7), run(7));
        assert_ne!(run(7), run(8));
    }

    #[test]
    fn turn_is_gradual_and_reports_yaw_rate() {
        let mut sim = BoatSim::new(LatLon::new(55.7, 13.1), 0, 0.0, 3.0).with_imu(100);
        sim.add_leg(10.0, 90.0, 3.0); // 90 deg at 20 deg/s takes 4.5 s
        let mut max_yaw: f64 = 0.0;
        while let Some(batch) = sim.advance(Frequency::High) {
            for data in batch {
                if let GeoAndImuData::Imu(s) = data {
                    max_yaw = max_yaw.max(s.yaw_rate_rad_s.unwrap());
                }
            }
        }
        assert!((max_yaw - 20f64.to_radians()).abs() < 1e-9);
        let last = sim.truth().last().unwrap();
        assert!((last.course_deg - 90.0).abs() < 1e-9);
    }
}
