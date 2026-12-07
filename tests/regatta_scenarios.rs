use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use sail_nav_core::{
    ActiveGate, CrossingDirection, EngineSettings, EnuProjector, GateTriangle, GpsHardware,
    GpsSample, ImuSample, LatLon, LineCrossingEvent, NavSnapshot, PositionFilter, RaceNavRuntime,
    RateControlMode, ReferencePoint, SampleRate, StartStatus, SubscriptionId, Vec2,
};

struct RecordingHardware {
    rates: Arc<Mutex<Vec<SampleRate>>>,
}

impl GpsHardware for RecordingHardware {
    fn set_sample_rate(&mut self, rate: SampleRate) {
        self.rates.lock().unwrap().push(rate);
    }
}

fn make_test_gates(proj: &EnuProjector) -> (GateTriangle, GateTriangle) {
    // 100m line along East-West axis from (-50, 0) to (+50, 0), first mark 300m North (0, +300)
    let start_gate = GateTriangle {
        pin_a: proj.to_lat_lon(Vec2::new(-50.0, 0.0)),
        pin_b: proj.to_lat_lon(Vec2::new(50.0, 0.0)),
        inside_mark: proj.to_lat_lon(Vec2::new(0.0, 300.0)),
    };
    (start_gate, start_gate)
}

#[test]
fn ocs_and_dip_start_recovery() {
    let origin = LatLon::new(55.6050, 12.9800);
    let proj = EnuProjector::new(origin);
    let (start_gate, finish_gate) = make_test_gates(&proj);

    // Gun fires at t = 10_000 ms
    let gun_ms = 10_000;
    let mut settings = EngineSettings::new(start_gate, finish_gate);
    settings.output_interval_ms = 100;
    settings.reference_point = ReferencePoint::Custom(4.0); // 4m bow offset
    settings.race_start_time_ms = Some(gun_ms);

    let rates = Arc::new(Mutex::new(Vec::new()));
    let runtime = RaceNavRuntime::start(
        settings,
        RecordingHardware {
            rates: rates.clone(),
        },
    )
    .unwrap();
    let handle = runtime.handle();

    let crossings: Arc<Mutex<Vec<LineCrossingEvent>>> = Arc::new(Mutex::new(Vec::new()));
    let c_clone = crossings.clone();
    handle.on_crossing(SubscriptionId(1), move |ev| {
        c_clone.lock().unwrap().push(ev);
    });

    let latest_snap: Arc<Mutex<Option<NavSnapshot>>> = Arc::new(Mutex::new(None));
    let s_clone = latest_snap.clone();
    handle.on_telemetry(SubscriptionId(2), move |snap| {
        *s_clone.lock().unwrap() = Some(snap);
    });

    // Physically smooth trajectory (ts_ms, rx_y, speed_mps, course_deg, heading_deg):
    // Boat approaches early, crosses IN before gun, slows & turns smoothly to dip OUT, then accelerates IN cleanly.
    let track: &[(i64, f64, f64, f64)] = &[
        (5_000, -14.0, 4.0, 0.0),   // bow = -10.0
        (6_000, -10.0, 4.0, 0.0),   // bow = -6.0
        (7_000, -6.0, 4.0, 0.0),    // bow = -2.0
        (8_000, -2.0, 4.0, 0.0),    // bow = +2.0 (bow crosses IN early at ~7500ms)
        (9_000, 1.5, 3.0, 0.0),     // bow = +5.5 (rx crosses IN -> confirms early IN)
        (10_000, 3.0, 1.0, 0.0),    // GUN: bow = +7.0 (inside line -> OCS!)
        (11_000, 2.5, 1.0, 180.0),  // turning back South (bow = -1.5)
        (12_000, 0.5, 2.5, 180.0),  // rx = +0.5, bow = -3.5
        (13_000, -2.5, 3.0, 180.0), // rx crosses OUT -> confirms dip OUT; clears OCS!
        (14_000, -5.0, 2.0, 180.0), // rx = -5.0, bow = -9.0
        (15_000, -6.0, 1.0, 0.0),   // turning North again (bow = -2.0)
        (16_000, -3.5, 3.0, 0.0),   // bow = +0.5 (bow crosses IN cleanly)
        (17_000, 0.5, 4.0, 0.0),    // rx crosses IN -> confirms clean start!
    ];

    for &(ts, rx_y, spd, hdg) in track {
        handle.push_gps(GpsSample {
            timestamp_ms: ts,
            position: proj.to_lat_lon(Vec2::new(0.0, rx_y)),
            speed_mps: Some(spd),
            course_deg: Some(hdg),
            true_heading_deg: Some(hdg),
            h_accuracy_m: 1.5,
        });
        thread::sleep(Duration::from_millis(35));

        if ts == 10_000 {
            thread::sleep(Duration::from_millis(130));
            let snap = latest_snap.lock().unwrap().unwrap();
            assert_eq!(
                snap.start_status,
                Some(StartStatus::Ocs),
                "Boat should be flagged OCS when inside line at gun"
            );
        }
    }

    thread::sleep(Duration::from_millis(200));

    let events = crossings.lock().unwrap();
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

    let final_snap = latest_snap.lock().unwrap().unwrap();
    assert_eq!(final_snap.start_status, Some(StartStatus::ClearStart));
}

#[test]
fn passing_outside_pins_never_fires_crossing_and_measures_buoy_distance() {
    let origin = LatLon::new(55.6050, 12.9800);
    let proj = EnuProjector::new(origin);
    let (start_gate, finish_gate) = make_test_gates(&proj);

    let mut settings = EngineSettings::new(start_gate, finish_gate);
    settings.output_interval_ms = 100;
    settings.reference_point = ReferencePoint::GpsAntenna;

    let runtime = RaceNavRuntime::start(
        settings,
        RecordingHardware {
            rates: Arc::new(Mutex::new(Vec::new())),
        },
    )
    .unwrap();
    let handle = runtime.handle();

    let crossings = Arc::new(Mutex::new(Vec::new()));
    let c_clone = crossings.clone();
    handle.on_crossing(SubscriptionId(1), move |ev| {
        c_clone.lock().unwrap().push(ev);
    });

    let latest_snap = Arc::new(Mutex::new(None));
    let s_clone = latest_snap.clone();
    handle.on_telemetry(SubscriptionId(2), move |snap| {
        *s_clone.lock().unwrap() = Some(snap);
    });

    // Boat sails North at x = +65m (15m East of pin_b at x = +50m)
    for sec in 0..=4 {
        let y = -10.0 + (sec as f64) * 5.0; // passes y = 0 at t = 2s
        handle.push_gps(GpsSample {
            timestamp_ms: sec * 1_000,
            position: proj.to_lat_lon(Vec2::new(65.0, y)),
            speed_mps: Some(5.0),
            course_deg: Some(0.0),
            true_heading_deg: Some(0.0),
            h_accuracy_m: 1.5,
        });
        thread::sleep(Duration::from_millis(35));

        if sec == 2 {
            thread::sleep(Duration::from_millis(130));
            let snap = latest_snap.lock().unwrap().unwrap();
            assert!(
                (snap.distance_to_line_m - 15.0).abs() < 1.0,
                "Expected ~15m to pin_b, got {}",
                snap.distance_to_line_m
            );
        }
    }

    thread::sleep(Duration::from_millis(150));
    assert!(
        crossings.lock().unwrap().is_empty(),
        "Passing outside pin_b must not trigger a crossing event"
    );
}

#[test]
fn false_bow_dip_without_receiver_transit_is_canceled() {
    let origin = LatLon::new(55.6050, 12.9800);
    let proj = EnuProjector::new(origin);
    let (start_gate, finish_gate) = make_test_gates(&proj);

    let mut settings = EngineSettings::new(start_gate, finish_gate);
    settings.reference_point = ReferencePoint::Custom(6.0); // 6m bow offset
    settings.crossing_confirm_timeout_ms = 5_000;

    let runtime = RaceNavRuntime::start(
        settings,
        RecordingHardware {
            rates: Arc::new(Mutex::new(Vec::new())),
        },
    )
    .unwrap();
    let handle = runtime.handle();

    let crossings = Arc::new(Mutex::new(Vec::new()));
    let c_clone = crossings.clone();
    handle.on_crossing(SubscriptionId(1), move |ev| {
        c_clone.lock().unwrap().push(ev);
    });

    // Bow pokes +1m across line (rx = -5m), then boat backs/turns away so rx never crosses
    let steps = [
        (1_000, -8.0, 2.0, 0.0),   // bow = -2m
        (2_000, -5.0, 2.0, 0.0),   // bow = +1m (pending crossing created)
        (3_000, -7.5, 2.5, 180.0), // bow = -1.5m (bow reversed before rx crossed -> canceled!)
    ];

    for (ts, rx_y, spd, hdg) in steps {
        handle.push_gps(GpsSample {
            timestamp_ms: ts,
            position: proj.to_lat_lon(Vec2::new(0.0, rx_y)),
            speed_mps: Some(spd),
            course_deg: Some(hdg),
            true_heading_deg: Some(hdg),
            h_accuracy_m: 1.5,
        });
        thread::sleep(Duration::from_millis(35));
    }

    thread::sleep(Duration::from_millis(150));
    assert!(
        crossings.lock().unwrap().is_empty(),
        "Bow dip that reverses before receiver crosses must be canceled"
    );
}

#[test]
fn dynamic_pin_update_and_start_to_finish_transition() {
    let origin = LatLon::new(55.6050, 12.9800);
    let proj = EnuProjector::new(origin);
    let (start_gate, finish_gate) = make_test_gates(&proj);

    let mut settings = EngineSettings::new(start_gate, finish_gate);
    settings.output_interval_ms = 100;
    settings.reference_point = ReferencePoint::GpsAntenna;

    let runtime = RaceNavRuntime::start(
        settings,
        RecordingHardware {
            rates: Arc::new(Mutex::new(Vec::new())),
        },
    )
    .unwrap();
    let handle = runtime.handle();

    let crossings = Arc::new(Mutex::new(Vec::new()));
    let c_clone = crossings.clone();
    handle.on_crossing(SubscriptionId(1), move |ev| {
        c_clone.lock().unwrap().push(ev);
    });

    let latest_snap = Arc::new(Mutex::new(None));
    let s_clone = latest_snap.clone();
    handle.on_telemetry(SubscriptionId(2), move |snap| {
        *s_clone.lock().unwrap() = Some(snap);
    });

    // Boat stationary at (0, -20) -> distance to line = 20m
    handle.push_gps(GpsSample {
        timestamp_ms: 1_000,
        position: proj.to_lat_lon(Vec2::new(0.0, -20.0)),
        speed_mps: Some(0.0),
        course_deg: Some(0.0),
        true_heading_deg: Some(0.0),
        h_accuracy_m: 1.5,
    });
    thread::sleep(Duration::from_millis(150));

    let snap1 = latest_snap.lock().unwrap().unwrap();
    assert!((snap1.distance_to_line_m - 20.0).abs() < 0.5);
    // Re-ping both pins 10m further North (line now at y = +10) -> distance becomes 30m
    let shifted_gate = GateTriangle {
        pin_a: proj.to_lat_lon(Vec2::new(-50.0, 10.0)),
        pin_b: proj.to_lat_lon(Vec2::new(50.0, 10.0)),
        inside_mark: proj.to_lat_lon(Vec2::new(0.0, 300.0)),
    };
    handle.update_start_gate(shifted_gate);
    handle.update_finish_gate(shifted_gate);
    thread::sleep(Duration::from_millis(150));
    let snap2 = latest_snap.lock().unwrap().unwrap();
    assert!(
        (snap2.distance_to_line_m - 30.0).abs() < 0.5,
        "Expected 30m after live pin re-ping, got {}",
        snap2.distance_to_line_m
    );
    // Smoothly sail North at 5 m/s across the shifted Start line (y = +10m)
    let start_leg: &[(i64, f64, f64, f64)] = &[
        (2_000, -15.0, 5.0, 0.0),
        (3_000, -10.0, 5.0, 0.0),
        (4_000, -5.0, 5.0, 0.0),
        (5_000, 0.0, 5.0, 0.0),
        (6_000, 5.0, 5.0, 0.0),
        (7_000, 10.0, 5.0, 0.0),
        (8_000, 15.0, 5.0, 0.0), // Crosses Start IN at t = 7000ms
    ];
    for &(ts, y, spd, hdg) in start_leg {
        handle.push_gps(GpsSample {
            timestamp_ms: ts,
            position: proj.to_lat_lon(Vec2::new(0.0, y)),
            speed_mps: Some(spd),
            course_deg: Some(hdg),
            true_heading_deg: Some(hdg),
            h_accuracy_m: 1.5,
        });
        thread::sleep(Duration::from_millis(30));
    }
    // Switch active gate to Finish triangle and sail smoothly South across y = +10m
    handle.set_active_gate(ActiveGate::Finish);
    thread::sleep(Duration::from_millis(30));
    let finish_leg: &[(i64, f64, f64, f64)] = &[
        (9_000, 17.0, 2.0, 180.0),
        (10_000, 15.0, 3.0, 180.0),
        (11_000, 11.0, 4.0, 180.0),
        (12_000, 7.0, 4.0, 180.0), // Crosses Finish OUT at ~11250ms
    ];
    for &(ts, y, spd, hdg) in finish_leg {
        handle.push_gps(GpsSample {
            timestamp_ms: ts,
            position: proj.to_lat_lon(Vec2::new(0.0, y)),
            speed_mps: Some(spd),
            course_deg: Some(hdg),
            true_heading_deg: Some(hdg),
            h_accuracy_m: 1.5,
        });
        thread::sleep(Duration::from_millis(30));
    }
    thread::sleep(Duration::from_millis(120));
    let events = crossings.lock().unwrap();
    assert_eq!(events.len(), 2);
    assert_eq!(events[0].gate, ActiveGate::Start);
    assert_eq!(events[0].direction, CrossingDirection::In);
    assert_eq!(events[1].gate, ActiveGate::Finish);
    assert_eq!(events[1].direction, CrossingDirection::Out);
}
#[test]
fn imu_acceleration_improves_velocity_response_off_start_line() {
    let origin = LatLon::new(55.6050, 12.9800);
    let proj = EnuProjector::new(origin);
    let (start_gate, finish_gate) = make_test_gates(&proj);
    let settings = EngineSettings::new(start_gate, finish_gate);
    let mut gps_only = PositionFilter::new(proj, &settings);
    let mut imu_aided = PositionFilter::new(proj, &settings);
    let start_fix = GpsSample {
        timestamp_ms: 1_000,
        position: proj.to_lat_lon(Vec2::new(0.0, -20.0)),
        speed_mps: Some(0.0),
        course_deg: Some(0.0),
        true_heading_deg: Some(0.0),
        h_accuracy_m: 2.0,
    };
    gps_only.update_gps(start_fix);
    imu_aided.update_gps(start_fix);
    for step in 1..=10 {
        let ts = 1_000 + step * 100;
        imu_aided.update_imu(ImuSample {
            timestamp_ms: ts,
            accel_enu_mps2: Some((0.0, 2.0)),
            yaw_rate_rad_s: Some(0.0),
            true_heading_deg: Some(0.0),
        });
    }
    let est_gps = gps_only.extrapolate(2_000).unwrap();
    let est_imu = imu_aided.extrapolate(2_000).unwrap();
    assert!(est_gps.vy_mps < 0.1);
    assert!(
        (est_imu.vy_mps - 2.0).abs() < 0.15,
        "Expected IMU-aided velocity ~2.0 m/s, got {}",
        est_imu.vy_mps
    );
    assert!(est_imu.imu_active);
}
#[test]
fn adaptive_sample_rate_transitions_low_medium_high() {
    let origin = LatLon::new(55.6050, 12.9800);
    let proj = EnuProjector::new(origin);
    let (start_gate, finish_gate) = make_test_gates(&proj);
    let mut settings = EngineSettings::new(start_gate, finish_gate);
    settings.reference_point = ReferencePoint::GpsAntenna;
    settings.high_rate_distance_m = 150.0;
    settings.medium_rate_distance_m = 500.0;
    settings.high_rate_eta_s = 30.0;
    let rates = Arc::new(Mutex::new(Vec::new()));
    let runtime = RaceNavRuntime::start(
        settings,
        RecordingHardware {
            rates: rates.clone(),
        },
    )
    .unwrap();
    let handle = runtime.handle();
    handle.set_rate_mode(RateControlMode::Auto);
    // 1. 700m away moving at 5 m/s (ETA 140s > 30s, dist 700m > 500m) => Low rate
    handle.push_gps(GpsSample {
        timestamp_ms: 0,
        position: proj.to_lat_lon(Vec2::new(0.0, -700.0)),
        speed_mps: Some(5.0),
        course_deg: Some(0.0),
        true_heading_deg: Some(0.0),
        h_accuracy_m: 2.0,
    });
    thread::sleep(Duration::from_millis(40));
    assert_eq!(*rates.lock().unwrap().last().unwrap(), SampleRate::Low);
    // 2. Sail steadily at 5 m/s to 300m away (t = 80s; ETA = 60s > 30s, dist = 300m in) => Medium rate
    for sec in (5..=80).step_by(5) {
        let y = -700.0 + (sec as f64) * 5.0;
        handle.push_gps(GpsSample {
            timestamp_ms: sec * 1_000,
            position: proj.to_lat_lon(Vec2::new(0.0, y)),
            speed_mps: Some(5.0),
            course_deg: Some(0.0),
            true_heading_deg: Some(0.0),
            h_accuracy_m: 2.0,
        });
    }
    thread::sleep(Duration::from_millis(50));
    assert_eq!(*rates.lock().unwrap().last().unwrap(), SampleRate::Medium);
    // 3. Continue sailing at 5 m/s to 100m away (t = 120s; dist 100m <= 150m, ETA 20s <= 30s) => High rate
    for sec in 81..=120 {
        let y = -700.0 + (sec as f64) * 5.0;
        handle.push_gps(GpsSample {
            timestamp_ms: sec * 1_000,
            position: proj.to_lat_lon(Vec2::new(0.0, y)),
            speed_mps: Some(5.0),
            course_deg: Some(0.0),
            true_heading_deg: Some(0.0),
            h_accuracy_m: 2.0,
        });
    }
    thread::sleep(Duration::from_millis(50));
    assert_eq!(*rates.lock().unwrap().last().unwrap(), SampleRate::High);
}
