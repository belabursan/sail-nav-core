//! GeoLib driven end to end by the dummy hardware interface and the boat simulator.

use std::sync::{Arc, Mutex};

use geo_lib::{
    BoatSim, DummyHw, EnuProjector, Frequency, GeoLib, GeoLibData, GeoLibSettings, GpsSample,
    LatLon, Vec2,
};

const ORIGIN: LatLon = LatLon::new(55.6050, 12.9800);

/// A started GeoLib on a dummy HW, with every callback result collected.
fn setup() -> (GeoLib, Arc<DummyHw>, Arc<Mutex<Vec<GeoLibData>>>) {
    let geo = GeoLib::new(GeoLibSettings::default()).unwrap();
    let received = Arc::new(Mutex::new(Vec::new()));
    let sink = received.clone();
    geo.register_callback(move |data| sink.lock().unwrap().push(data));
    let hw = Arc::new(DummyHw::new());
    assert!(geo.start(hw.clone()));
    (geo, hw, received)
}

fn distance_m(a: LatLon, b: LatLon) -> f64 {
    EnuProjector::new(a).to_enu(b).norm()
}

fn fix(ts: i64, north_m: f64, accuracy_m: f64) -> GpsSample {
    GpsSample {
        timestamp_ms: ts,
        position: EnuProjector::new(ORIGIN).to_lat_lon(Vec2::new(0.0, north_m)),
        speed_mps: Some(3.0),
        course_deg: Some(0.0),
        true_heading_deg: Some(0.0),
        h_accuracy_m: accuracy_m,
    }
}

#[test]
fn clean_straight_track_is_followed_closely() {
    let (_geo, hw, received) = setup();
    let mut sim = BoatSim::new(ORIGIN, 1_000_000, 45.0, 4.0);
    sim.add_leg(30.0, 45.0, 4.0);
    hw.play(&mut sim);

    let received = received.lock().unwrap();
    assert_eq!(received.len(), 31, "one output per fix");
    for data in received.iter() {
        let truth = sim.truth_at(data.timestamp_ms).unwrap();
        assert!(distance_m(data.position, truth.position) < 0.1);
        assert!((data.speed_mps - 4.0).abs() < 0.05);
        assert!((data.course_deg - 45.0).abs() < 0.5);
        assert!((data.heading_deg - 45.0).abs() < 1e-9);
    }
    // Uncertainty shrinks as fixes accumulate
    assert!(received.last().unwrap().sigma_pos_m < received[0].sigma_pos_m);
}

#[test]
fn noisy_track_is_smoothed() {
    let (_geo, hw, received) = setup();
    let noise_m = 3.0;
    let mut sim = BoatSim::new(ORIGIN, 0, 90.0, 5.0).with_noise(noise_m, 42);
    sim.add_leg(120.0, 90.0, 5.0);
    hw.play(&mut sim);

    let received = received.lock().unwrap();
    assert!(received.len() > 100);
    let errors: Vec<f64> = received
        .iter()
        .skip(10) // let the filter settle
        .map(|d| distance_m(d.position, sim.truth_at(d.timestamp_ms).unwrap().position))
        .collect();
    let rms = (errors.iter().map(|e| e * e).sum::<f64>() / errors.len() as f64).sqrt();
    // Raw fixes have an RMS radial error of noise_m * sqrt(2) = 4.2 m
    let raw_rms = noise_m * 2f64.sqrt();
    assert!(
        rms < 0.6 * raw_rms,
        "filtered RMS error {rms:.2} m should be well below raw {raw_rms:.2} m"
    );
}

#[test]
fn position_jump_is_rejected() {
    let (_geo, hw, received) = setup();
    let mut sim = BoatSim::new(ORIGIN, 0, 0.0, 3.0);
    sim.add_leg(20.0, 0.0, 3.0);
    sim.add_glitch(10_000, 60.0, 60.0);
    hw.play(&mut sim);

    let received = received.lock().unwrap();
    assert!(
        received.iter().all(|d| d.timestamp_ms != 10_000),
        "the displaced fix must produce no output"
    );
    assert_eq!(received.len(), 20);
    for data in received.iter() {
        let truth = sim.truth_at(data.timestamp_ms).unwrap();
        assert!(distance_m(data.position, truth.position) < 0.5);
    }
}

#[test]
fn tack_with_imu_is_tracked() {
    let (_geo, hw, received) = setup();
    let mut sim = BoatSim::new(ORIGIN, 0, 315.0, 3.5).with_imu(100);
    sim.add_leg(15.0, 315.0, 3.5);
    sim.add_leg(20.0, 45.0, 3.5); // tack through 90 degrees
    hw.play(&mut sim);

    let received = received.lock().unwrap();
    assert!(received.iter().skip(5).all(|d| d.imu_active));
    // IMU samples give outputs between the 1 Hz fixes
    assert!(received.len() > 200);
    for data in received.iter() {
        if let Some(truth) = sim.truth_at(data.timestamp_ms) {
            assert!(
                distance_m(data.position, truth.position) < 2.0,
                "error {:.2} m at t = {} ms",
                distance_m(data.position, truth.position),
                data.timestamp_ms
            );
        }
    }
    let last = received.last().unwrap();
    assert!((last.course_deg - 45.0).abs() < 2.0);
    assert!((last.heading_deg - 45.0).abs() < 1e-6);
}

#[test]
fn frequency_is_forwarded_and_takes_effect_while_playing() {
    let geo = Arc::new(GeoLib::new(GeoLibSettings::default()).unwrap());
    let hw = Arc::new(DummyHw::new());
    let times = Arc::new(Mutex::new(Vec::new()));

    // The consumer lowers the frequency from inside its callback after 10 s.
    let (sink, geo_in_cb) = (times.clone(), geo.clone());
    geo.register_callback(move |data| {
        sink.lock().unwrap().push(data.timestamp_ms);
        if data.timestamp_ms == 10_000 {
            geo_in_cb.set_frequency(Frequency::Low);
        }
    });

    assert!(!geo.set_frequency(Frequency::Medium), "not started yet");
    assert!(geo.start(hw.clone()));
    assert_eq!(hw.frequency_log(), [Frequency::Medium], "sent on start");

    let mut sim = BoatSim::new(ORIGIN, 0, 0.0, 3.0);
    sim.add_leg(30.0, 0.0, 3.0);
    hw.play(&mut sim);

    assert_eq!(hw.frequency_log(), [Frequency::Medium, Frequency::Low]);
    assert_eq!(geo.frequency(), Frequency::Low);
    let times = times.lock().unwrap();
    assert_eq!(
        &times[..11],
        (0..=10).map(|s| s * 1_000).collect::<Vec<_>>()
    );
    assert_eq!(&times[11..], [15_000, 20_000, 25_000, 30_000]);
}

#[test]
fn start_and_stop_control_the_data_flow() {
    let (geo, hw, received) = setup();
    assert!(geo.is_running());
    assert!(!geo.start(hw.clone()), "second start is refused");

    hw.push_gps(fix(0, 0.0, 2.0));
    hw.push_gps(fix(1_000, 3.0, 2.0));
    assert_eq!(received.lock().unwrap().len(), 2);

    geo.stop();
    assert!(!geo.is_running());
    hw.push_gps(fix(2_000, 6.0, 2.0));
    assert_eq!(received.lock().unwrap().len(), 2, "ignored while stopped");

    // Restart on a new HW: the filter continues, the old HW is ignored.
    let hw2 = Arc::new(DummyHw::new());
    assert!(geo.start(hw2.clone()));
    hw2.push_gps(fix(3_000, 9.0, 2.0));
    assert_eq!(received.lock().unwrap().len(), 3);
    assert!(
        received.lock().unwrap()[2].speed_mps > 2.5,
        "velocity was kept"
    );
}

#[test]
fn old_hw_is_ignored_after_restart_on_another() {
    let (geo, hw, received) = setup();
    geo.stop();
    let hw2 = Arc::new(DummyHw::new());
    assert!(geo.start(hw2.clone()));
    hw.push_gps(fix(0, 0.0, 2.0));
    assert!(received.lock().unwrap().is_empty());
    hw2.push_gps(fix(0, 0.0, 2.0));
    assert_eq!(received.lock().unwrap().len(), 1);
}

#[test]
fn update_changes_limits_and_rejects_bad_settings() {
    let (geo, hw, received) = setup();
    hw.push_gps(fix(0, 0.0, 10.0));
    assert_eq!(received.lock().unwrap().len(), 1);

    assert!(!geo.update(GeoLibSettings {
        max_accuracy_m: f64::NAN,
        ..GeoLibSettings::default()
    }));
    assert_eq!(geo.settings(), GeoLibSettings::default());

    assert!(geo.update(GeoLibSettings {
        max_accuracy_m: 5.0,
        ..GeoLibSettings::default()
    }));
    hw.push_gps(fix(1_000, 3.0, 10.0));
    assert_eq!(
        received.lock().unwrap().len(),
        1,
        "10 m fix is now too coarse"
    );
    hw.push_gps(fix(2_000, 6.0, 4.0));
    assert_eq!(received.lock().unwrap().len(), 2);

    assert!(
        GeoLib::new(GeoLibSettings {
            max_boat_speed_mps: 0.0,
            ..GeoLibSettings::default()
        })
        .is_err()
    );
}

#[test]
fn unusable_first_fixes_do_not_set_the_origin() {
    let (geo, hw, received) = setup();
    let mut bad_position = fix(0, 0.0, 2.0);
    bad_position.position = LatLon::new(f64::NAN, 12.98);
    hw.push_gps(bad_position);
    hw.push_gps(fix(1_000, 0.0, 500.0)); // far too coarse
    assert!(received.lock().unwrap().is_empty());
    assert!(geo.latest().is_none());
    assert!(geo.extrapolate(2_000).is_none());

    hw.push_gps(fix(2_000, 6.0, 2.0));
    let latest = geo.latest().unwrap();
    assert!(distance_m(latest.position, fix(2_000, 6.0, 2.0).position) < 1e-6);
}

#[test]
fn extrapolate_predicts_ahead_without_changing_the_filter() {
    let (geo, hw, _received) = setup();
    for sec in 0..5 {
        hw.push_gps(fix(sec * 1_000, sec as f64 * 3.0, 2.0));
    }
    let before = geo.latest().unwrap();
    let ahead = geo.extrapolate(6_000).unwrap(); // 2 s after the last fix
    assert_eq!(ahead.timestamp_ms, 6_000);
    let moved = distance_m(before.position, ahead.position);
    assert!((moved - 6.0).abs() < 0.3, "moved {moved:.2} m");
    assert!(ahead.sigma_pos_m > before.sigma_pos_m);
    assert_eq!(geo.latest().unwrap(), before);
}

#[test]
fn several_callbacks_all_receive_data() {
    let (geo, hw, first) = setup();
    let second = Arc::new(Mutex::new(0));
    let counter = second.clone();
    geo.register_callback(move |_| *counter.lock().unwrap() += 1);
    hw.push_gps(fix(0, 0.0, 2.0));
    assert_eq!(first.lock().unwrap().len(), 1);
    assert_eq!(*second.lock().unwrap(), 1);
}
