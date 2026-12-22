//! RacingLib driven end to end by the dummy hardware interface.

use std::sync::{Arc, Mutex};

use racing_lib::geo_lib::{BoatSim, DummyHw, EnuProjector, GpsSample, Vec2};
use racing_lib::{
    ActiveGate, CrossingDirection, Frequency, GateTriangle, LatLon, LineCrossingEvent, RacingEvent,
    RacingLib, RacingLibData, RacingLibSettings, StartStatus, TrackingEvent,
};

const ORIGIN: LatLon = LatLon::new(55.6050, 12.9800);

fn proj() -> EnuProjector {
    EnuProjector::new(ORIGIN)
}

/// 100 m line along the East-West axis through the origin, mark 300 m North.
fn gate() -> GateTriangle {
    GateTriangle {
        pin_a: proj().to_lat_lon(Vec2::new(-50.0, 0.0)),
        pin_b: proj().to_lat_lon(Vec2::new(50.0, 0.0)),
        inside_mark: proj().to_lat_lon(Vec2::new(0.0, 300.0)),
    }
}

fn settings(race_start_time_ms: Option<i64>, bow_offset_m: f64) -> RacingLibSettings {
    let mut settings = RacingLibSettings::new(gate(), gate());
    settings.race_start_time_ms = race_start_time_ms;
    settings.tracking.bow_offset_m = bow_offset_m;
    settings.tracking.output_interval_ms = 0; // snapshot on every update
    settings
}

struct Rig {
    racing: RacingLib,
    hw: Arc<DummyHw>,
    crossings: Arc<Mutex<Vec<LineCrossingEvent>>>,
    statuses: Arc<Mutex<Vec<StartStatus>>>,
    snapshots: Arc<Mutex<Vec<RacingLibData>>>,
}

impl Rig {
    fn new(settings: RacingLibSettings) -> Self {
        let racing = RacingLib::new(settings).unwrap();
        let crossings = Arc::new(Mutex::new(Vec::new()));
        let statuses = Arc::new(Mutex::new(Vec::new()));
        let snapshots = Arc::new(Mutex::new(Vec::new()));
        let (c, s, n) = (crossings.clone(), statuses.clone(), snapshots.clone());
        racing.register_racing_cb(move |event| match event {
            RacingEvent::LineCrossed(ev) => c.lock().unwrap().push(ev),
            RacingEvent::StartStatusChanged(status) => s.lock().unwrap().push(status),
            RacingEvent::Snapshot(data) => n.lock().unwrap().push(data),
        });
        let hw = Arc::new(DummyHw::new());
        assert!(racing.start(hw.clone()));
        Self {
            racing,
            hw,
            crossings,
            statuses,
            snapshots,
        }
    }

    /// One fix at y meters North of the line, on the line's middle.
    fn fix(&self, ts: i64, y: f64, speed: f64, course: f64) {
        self.hw.push_gps(GpsSample {
            timestamp_ms: ts,
            position: proj().to_lat_lon(Vec2::new(0.0, y)),
            speed_mps: Some(speed),
            course_deg: Some(course),
            true_heading_deg: Some(course),
            h_accuracy_m: 1.5,
        });
    }

    fn last(&self) -> RacingLibData {
        *self.snapshots.lock().unwrap().last().unwrap()
    }
}

#[test]
fn ocs_and_dip_start_recovery() {
    // Gun fires at t = 10_000 ms, bow is 4 m ahead of the receiver
    let gun_ms = 10_000;
    let rig = Rig::new(settings(Some(gun_ms), 4.0));

    // The boat approaches early, crosses IN before the gun, turns to dip OUT, then starts cleanly.
    let track: &[(i64, f64, f64, f64)] = &[
        (5_000, -14.0, 4.0, 0.0),   // bow = -10.0
        (6_000, -10.0, 4.0, 0.0),   // bow = -6.0
        (7_000, -6.0, 4.0, 0.0),    // bow = -2.0
        (8_000, -2.0, 4.0, 0.0),    // bow = +2.0 (bow crosses IN early at ~7500 ms)
        (9_000, 1.5, 3.0, 0.0),     // bow = +5.5 (rx crosses IN -> confirms early IN)
        (10_000, 3.0, 1.0, 0.0),    // GUN: bow = +7.0 (inside line -> OCS!)
        (11_000, 2.5, 1.0, 180.0),  // turning back South (bow = -1.5)
        (12_000, 0.5, 2.5, 180.0),  // rx = +0.5, bow = -3.5
        (13_000, -2.5, 3.0, 180.0), // rx crosses OUT -> confirms dip OUT
        (14_000, -5.0, 2.0, 180.0), // rx = -5.0, bow = -9.0
        (15_000, -6.0, 1.0, 0.0),   // turning North again (bow = -2.0)
        (16_000, -3.5, 3.0, 0.0),   // bow = +0.5 (bow crosses IN cleanly)
        (17_000, 0.5, 4.0, 0.0),    // rx crosses IN -> confirms clean start
    ];

    for &(ts, y, speed, course) in track {
        rig.fix(ts, y, speed, course);
        if ts < gun_ms {
            assert_eq!(rig.last().start_status, Some(StartStatus::PreStart));
        }
        if ts == gun_ms {
            assert_eq!(
                rig.last().start_status,
                Some(StartStatus::Ocs),
                "Boat should be flagged OCS when inside line at gun"
            );
        }
    }

    let events = rig.crossings.lock().unwrap();
    assert_eq!(
        events.len(),
        3,
        "Expected 3 confirmed crossings: early In, dip Out, clean In"
    );
    assert_eq!(events[0].direction, CrossingDirection::In);
    assert!(events[0].timestamp_ms < gun_ms);
    assert_eq!(events[1].direction, CrossingDirection::Out);
    assert!(events[1].timestamp_ms > gun_ms);
    assert_eq!(events[2].direction, CrossingDirection::In);
    assert!(events[2].timestamp_ms > events[1].timestamp_ms);

    assert_eq!(rig.last().start_status, Some(StartStatus::ClearStart));
    assert_eq!(rig.racing.start_status(), Some(StartStatus::ClearStart));
    // The initial PreStart is the state at creation, so it is not reported as a change.
    assert_eq!(
        *rig.statuses.lock().unwrap(),
        [StartStatus::Ocs, StartStatus::ClearStart]
    );
}

#[test]
fn clean_start_goes_straight_to_clear() {
    let rig = Rig::new(settings(Some(10_000), 0.0));
    // 4 m/s North, crossing the line at t = 11 s, one second after the gun
    for sec in 5..=14 {
        rig.fix(sec * 1_000, -44.0 + sec as f64 * 4.0, 4.0, 0.0);
    }
    assert_eq!(*rig.statuses.lock().unwrap(), [StartStatus::ClearStart]);
    let crossings = rig.crossings.lock().unwrap();
    assert_eq!(crossings.len(), 1);
    assert!((crossings[0].timestamp_ms - 11_000).abs() <= 150);
}

#[test]
fn snapshot_carries_prediction_and_countdown() {
    let mut s = settings(Some(20_000), 0.0);
    s.tracking.ui_ema_alpha = 1.0;
    let rig = Rig::new(s);
    // Steady 4 m/s toward the line; at t = 10 s the boat is 30 m short of it.
    for sec in 5..=10 {
        rig.fix(sec * 1_000, -70.0 + sec as f64 * 4.0, 4.0, 0.0);
    }
    let snap = rig.last();
    assert_eq!(snap.time_to_start_s, Some(10.0));
    assert_eq!(snap.start_status, Some(StartStatus::PreStart));
    let pred = snap.start_prediction.unwrap();
    // 10 s at 4 m/s from 30 m short: 10 m over at the gun; ETA 7.5 s -> 2.5 s to burn
    assert!((pred.distance_at_gun_m - 10.0).abs() < 0.5, "{pred:?}");
    assert!((pred.time_to_burn_s.unwrap() - 2.5).abs() < 0.2, "{pred:?}");
    assert!((pred.predicted_crossing_time_ms.unwrap() - 17_500).abs() < 200);
    assert!((snap.line.distance_to_line_m - 30.0).abs() < 0.3);
}

#[test]
fn without_start_time_there_is_no_race_clock_output() {
    let rig = Rig::new(settings(None, 0.0));
    rig.fix(0, -20.0, 4.0, 0.0);
    rig.fix(1_000, -16.0, 4.0, 0.0);
    let snap = rig.last();
    assert_eq!(snap.start_status, None);
    assert_eq!(snap.start_prediction, None);
    assert_eq!(snap.time_to_start_s, None);
    assert!(rig.statuses.lock().unwrap().is_empty());

    // Setting a start time later switches it on
    rig.racing.set_race_start_time(Some(60_000));
    rig.fix(2_000, -12.0, 4.0, 0.0);
    let snap = rig.last();
    assert_eq!(snap.start_status, Some(StartStatus::PreStart));
    assert!(snap.start_prediction.is_some());
    assert_eq!(rig.racing.settings().race_start_time_ms, Some(60_000));
}

#[test]
fn moving_the_start_time_restarts_the_status() {
    let rig = Rig::new(settings(Some(1_000), 0.0));
    rig.fix(0, 5.0, 0.0, 0.0);
    rig.fix(1_000, 5.0, 0.0, 0.0); // inside at the gun
    assert_eq!(rig.racing.start_status(), Some(StartStatus::Ocs));

    // General recall: new start in a minute
    let mut s = rig.racing.settings();
    s.race_start_time_ms = Some(61_000);
    assert!(rig.racing.update(s));
    assert_eq!(rig.racing.start_status(), Some(StartStatus::PreStart));
    rig.fix(2_000, 5.0, 0.0, 0.0);
    assert_eq!(rig.last().start_status, Some(StartStatus::PreStart));
}

#[test]
fn finish_gate_has_no_start_prediction_and_keeps_the_status() {
    let rig = Rig::new(settings(Some(1_000), 0.0));
    rig.fix(0, -20.0, 4.0, 0.0);
    rig.fix(1_000, -16.0, 4.0, 0.0);
    assert_eq!(rig.racing.start_status(), Some(StartStatus::ClearStart));

    rig.racing.set_active_gate(ActiveGate::Finish);
    rig.fix(2_000, -12.0, 4.0, 0.0);
    let snap = rig.last();
    assert_eq!(snap.line.active_gate, ActiveGate::Finish);
    assert_eq!(snap.start_prediction, None);
    assert_eq!(snap.start_status, Some(StartStatus::ClearStart));
}

#[test]
fn auto_frequency_is_held_high_around_the_start_signal() {
    let gun_ms = 200_000;
    let rig = Rig::new(settings(Some(gun_ms), 0.0));
    let fix_far = |ts: i64| {
        // 700 m from the line, sailing parallel to it
        rig.hw.push_gps(GpsSample {
            timestamp_ms: ts,
            position: proj().to_lat_lon(Vec2::new(0.0, -700.0)),
            speed_mps: Some(0.0),
            course_deg: Some(90.0),
            true_heading_deg: Some(90.0),
            h_accuracy_m: 1.5,
        })
    };
    fix_far(100_000);
    assert_eq!(
        rig.racing.frequency(),
        Frequency::Low,
        "far away, long before the gun"
    );
    fix_far(gun_ms - 60_000);
    assert_eq!(rig.racing.frequency(), Frequency::High, "final minute");
    fix_far(gun_ms + 5_000);
    assert_eq!(rig.racing.frequency(), Frequency::High);
    fix_far(gun_ms + 10_000);
    assert_eq!(rig.racing.frequency(), Frequency::Low, "window is over");

    // A manual frequency is never overridden by the window
    assert!(rig.racing.set_frequency(Frequency::Medium));
    rig.racing.set_race_start_time(Some(gun_ms + 30_000));
    fix_far(gun_ms + 15_000);
    assert_eq!(rig.racing.frequency(), Frequency::Medium);
}

#[test]
fn inner_callbacks_pass_through_and_stop_silences_everything() {
    let rig = Rig::new(settings(None, 0.0));
    let counts = Arc::new(Mutex::new((0, 0)));
    let (t, g) = (counts.clone(), counts.clone());
    rig.racing.register_tracking_cb(move |event| {
        if matches!(event, TrackingEvent::Metrics(_)) {
            t.lock().unwrap().0 += 1;
        }
    });
    rig.racing
        .register_geo_data_cb(move |_| g.lock().unwrap().1 += 1);

    rig.fix(0, -20.0, 4.0, 0.0);
    rig.fix(1_000, -16.0, 4.0, 0.0);
    assert_eq!(*counts.lock().unwrap(), (2, 2));
    assert_eq!(rig.snapshots.lock().unwrap().len(), 2);

    rig.racing.stop();
    assert!(!rig.racing.is_running());
    rig.fix(2_000, -12.0, 4.0, 0.0);
    assert_eq!(*counts.lock().unwrap(), (2, 2));
    assert_eq!(rig.snapshots.lock().unwrap().len(), 2);
}

#[test]
fn invalid_settings_are_refused() {
    let mut bad = settings(None, 0.0);
    bad.tracking.bow_offset_m = f64::NAN;
    assert!(RacingLib::new(bad).is_err());

    let rig = Rig::new(settings(Some(5_000), 0.0));
    let mut bad = rig.racing.settings();
    bad.tracking.geo.max_accuracy_m = -1.0;
    bad.race_start_time_ms = Some(99_000);
    assert!(!rig.racing.update(bad));
    assert_eq!(
        rig.racing.settings().race_start_time_ms,
        Some(5_000),
        "nothing changed"
    );
}

#[test]
fn simulated_start_sequence_with_noise() {
    // The boat waits 60 m below the line, then accelerates to cross just after the gun.
    let gun_ms = 60_000;
    let mut s = settings(Some(gun_ms), 5.0);
    s.tracking.output_interval_ms = 1_000;
    let rig = Rig::new(s);

    let mut sim = BoatSim::new(ORIGIN, 0, 90.0, 1.0)
        .with_start_offset(-30.0, -60.0)
        .with_noise(1.5, 3)
        .with_high_rate_interval_ms(200)
        .with_imu(100);
    sim.add_leg(45.0, 90.0, 1.0); // reaching slowly along the line
    sim.add_leg(40.0, 0.0, 4.5); // bear away for the line and accelerate
    rig.hw.play(&mut sim);

    // Receiver starts 60 m short; the bow is 5 m ahead. Find the true bow crossing
    // time from the simulator's truth: first fix with receiver y >= -5.
    let true_cross_ms = sim
        .truth()
        .iter()
        .find(|t| proj().to_enu(t.position).y >= -5.0)
        .unwrap()
        .timestamp_ms;
    assert!(true_cross_ms > gun_ms, "scenario must be a clean start");

    let crossings = rig.crossings.lock().unwrap();
    assert_eq!(crossings.len(), 1, "{crossings:?}");
    assert_eq!(crossings[0].direction, CrossingDirection::In);
    let error_ms = crossings[0].timestamp_ms - true_cross_ms;
    assert!(error_ms.abs() < 1_500, "crossing time off by {error_ms} ms");

    assert_eq!(*rig.statuses.lock().unwrap(), [StartStatus::ClearStart]);

    // Snapshots come once per second and count down to the gun
    let snapshots = rig.snapshots.lock().unwrap();
    assert_eq!(snapshots.len(), 86, "85 s of sailing, one per second");
    let before_gun = snapshots
        .iter()
        .find(|s| s.line.timestamp_ms >= 48_000)
        .unwrap();
    let expected_tts = (gun_ms - before_gun.line.timestamp_ms) as f64 / 1000.0;
    assert_eq!(before_gun.time_to_start_s, Some(expected_tts));
    assert_eq!(before_gun.start_status, Some(StartStatus::PreStart));
    let at_gun = before_gun.start_prediction.unwrap().distance_at_gun_m;
    assert!(
        at_gun < 0.0,
        "predicted {at_gun:.1} m at the gun: not over early"
    );
    assert!(
        snapshots
            .iter()
            .all(|s| s.line.frequency == Frequency::High)
    );
}
