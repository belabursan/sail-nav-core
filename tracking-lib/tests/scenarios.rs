//! TrackingLib driven end to end by the dummy hardware interface.

use std::sync::{Arc, Mutex};

use geo_lib::{BoatSim, DummyHw, EnuProjector, Frequency, GpsSample, LatLon, Vec2};
use tracking_lib::{
    ActiveGate, CrossingDirection, FrequencyMode, GateTriangle, LineCrossingEvent, LineMetrics,
    TrackingEvent, TrackingLib, TrackingLibSettings,
};

const ORIGIN: LatLon = LatLon::new(55.6050, 12.9800);

fn proj() -> EnuProjector {
    EnuProjector::new(ORIGIN)
}

/// 100 m line along the East-West axis from (-50, y) to (+50, y), mark 300 m North.
fn gate_at(line_y: f64) -> GateTriangle {
    GateTriangle {
        pin_a: proj().to_lat_lon(Vec2::new(-50.0, line_y)),
        pin_b: proj().to_lat_lon(Vec2::new(50.0, line_y)),
        inside_mark: proj().to_lat_lon(Vec2::new(0.0, 300.0)),
    }
}

fn default_settings() -> TrackingLibSettings {
    let mut settings = TrackingLibSettings::new(gate_at(0.0), gate_at(0.0));
    settings.output_interval_ms = 0; // metrics on every update
    settings
}

struct Rig {
    tracking: TrackingLib,
    hw: Arc<DummyHw>,
    crossings: Arc<Mutex<Vec<LineCrossingEvent>>>,
    metrics: Arc<Mutex<Vec<LineMetrics>>>,
}

impl Rig {
    fn new(settings: TrackingLibSettings) -> Self {
        let tracking = TrackingLib::new(settings).unwrap();
        let crossings = Arc::new(Mutex::new(Vec::new()));
        let metrics = Arc::new(Mutex::new(Vec::new()));
        let (c, m) = (crossings.clone(), metrics.clone());
        tracking.register_tracking_cb(move |event| match event {
            TrackingEvent::Crossing(ev) => c.lock().unwrap().push(ev),
            TrackingEvent::Metrics(data) => m.lock().unwrap().push(data),
        });
        let hw = Arc::new(DummyHw::new());
        assert!(tracking.start(hw.clone()));
        Self {
            tracking,
            hw,
            crossings,
            metrics,
        }
    }

    /// One fix at (x, y) meters with the given speed, course and heading.
    fn fix(&self, ts: i64, x: f64, y: f64, speed: f64, course: f64) {
        self.hw.push_gps(GpsSample {
            timestamp_ms: ts,
            position: proj().to_lat_lon(Vec2::new(x, y)),
            speed_mps: Some(speed),
            course_deg: Some(course),
            true_heading_deg: Some(course),
            h_accuracy_m: 1.5,
        });
    }

    fn crossings(&self) -> Vec<LineCrossingEvent> {
        self.crossings.lock().unwrap().clone()
    }

    fn last_metrics(&self) -> LineMetrics {
        *self.metrics.lock().unwrap().last().unwrap()
    }
}

#[test]
fn bow_crossing_is_confirmed_by_receiver_with_retroactive_time() {
    let mut settings = default_settings();
    settings.bow_offset_m = 6.0;
    let rig = Rig::new(settings);

    // Sailing North at 4 m/s: the bow (6 m ahead) reaches the line at t = 1000 ms,
    // the receiver crosses between t = 2000 and 3000 ms.
    for sec in 0..=3 {
        rig.fix(sec * 1_000, 0.0, -10.0 + sec as f64 * 4.0, 4.0, 0.0);
        if sec < 3 {
            assert!(rig.crossings().is_empty(), "not confirmed before t = 3 s");
        }
    }
    let crossings = rig.crossings();
    assert_eq!(crossings.len(), 1);
    assert_eq!(crossings[0].direction, CrossingDirection::In);
    assert_eq!(crossings[0].gate, ActiveGate::Start);
    assert!((crossings[0].timestamp_ms - 1_000).abs() <= 150);
    assert!((crossings[0].line_fraction - 0.5).abs() < 0.01);
}

#[test]
fn passing_outside_pins_never_fires_crossing_and_measures_buoy_distance() {
    let rig = Rig::new(default_settings());

    // Boat sails North at x = +65 m (15 m East of pin_b at x = +50 m)
    for sec in 0..=4 {
        rig.fix(sec * 1_000, 65.0, -10.0 + sec as f64 * 5.0, 5.0, 0.0);
        if sec == 2 {
            let m = rig.last_metrics();
            assert!(
                (m.distance_to_line_m - 15.0).abs() < 1.0,
                "Expected ~15m to pin_b, got {}",
                m.distance_to_line_m
            );
        }
    }
    assert!(
        rig.crossings().is_empty(),
        "Passing outside pin_b must not trigger a crossing event"
    );
}

#[test]
fn false_bow_dip_without_receiver_transit_is_canceled() {
    let mut settings = default_settings();
    settings.bow_offset_m = 6.0;
    settings.crossing_confirm_timeout_ms = 5_000;
    let rig = Rig::new(settings);

    // Bow pokes +1 m across the line (rx = -5 m), then the boat turns away
    rig.fix(1_000, 0.0, -8.0, 2.0, 0.0); // bow = -2 m
    rig.fix(2_000, 0.0, -5.0, 2.0, 0.0); // bow = +1 m (pending)
    rig.fix(3_000, 0.0, -7.5, 2.5, 180.0); // bow = -13.5 m (reversed -> canceled)
    rig.fix(4_000, 0.0, -10.0, 2.5, 180.0);

    assert!(
        rig.crossings().is_empty(),
        "Bow dip that reverses before receiver crosses must be canceled"
    );
}

#[test]
fn dynamic_pin_update_and_start_to_finish_transition() {
    let rig = Rig::new(default_settings());

    // Boat stationary at (0, -20) -> distance to line = 20 m
    rig.fix(1_000, 0.0, -20.0, 0.0, 0.0);
    assert!((rig.last_metrics().distance_to_line_m - 20.0).abs() < 0.5);

    // Re-ping both pins 10 m further North (line now at y = +10) -> distance becomes 30 m
    let mut settings = rig.tracking.settings();
    settings.start_gate = gate_at(10.0);
    settings.finish_gate = gate_at(10.0);
    assert!(rig.tracking.update(settings));
    rig.fix(1_500, 0.0, -20.0, 0.0, 0.0);
    let d = rig.last_metrics().distance_to_line_m;
    assert!(
        (d - 30.0).abs() < 0.5,
        "Expected 30m after pin re-ping, got {d}"
    );

    // Sail North at 5 m/s across the shifted Start line (y = +10 m)
    for (i, y) in [-15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0]
        .into_iter()
        .enumerate()
    {
        rig.fix(2_000 + i as i64 * 1_000, 0.0, y, 5.0, 0.0);
    }

    // Switch to the Finish triangle and sail South across y = +10 m
    rig.tracking.set_active_gate(ActiveGate::Finish);
    assert_eq!(rig.tracking.settings().active_gate, ActiveGate::Finish);
    let finish_leg = [
        (9_000, 17.0, 2.0),
        (10_000, 15.0, 3.0),
        (11_000, 11.0, 4.0),
        (12_000, 7.0, 4.0),
    ];
    for (ts, y, speed) in finish_leg {
        rig.fix(ts, 0.0, y, speed, 180.0);
    }

    let events = rig.crossings();
    assert_eq!(events.len(), 2);
    assert_eq!(events[0].gate, ActiveGate::Start);
    assert_eq!(events[0].direction, CrossingDirection::In);
    assert_eq!(events[1].gate, ActiveGate::Finish);
    assert_eq!(events[1].direction, CrossingDirection::Out);
    assert_eq!(rig.last_metrics().active_gate, ActiveGate::Finish);
}

#[test]
fn adaptive_frequency_transitions_low_medium_high() {
    let mut settings = default_settings();
    settings.high_rate_eta_s = 30.0;
    let rig = Rig::new(settings);
    assert_eq!(rig.tracking.frequency_mode(), FrequencyMode::Auto);
    let last_requested = || *rig.hw.frequency_log().last().unwrap();

    // 1. 700 m away at 5 m/s (ETA 140 s, distance > 500 m) => Low
    rig.fix(0, 0.0, -700.0, 5.0, 0.0);
    assert_eq!(last_requested(), Frequency::Low);

    // 2. Sail to 300 m away (ETA 60 s > 30 s, distance within 500 m) => Medium
    for sec in (5..=80).step_by(5) {
        rig.fix(sec * 1_000, 0.0, -700.0 + sec as f64 * 5.0, 5.0, 0.0);
    }
    assert_eq!(last_requested(), Frequency::Medium);

    // 3. Continue to 100 m away (distance <= 150 m, ETA 20 s) => High
    for sec in 81..=120 {
        rig.fix(sec * 1_000, 0.0, -700.0 + sec as f64 * 5.0, 5.0, 0.0);
    }
    assert_eq!(last_requested(), Frequency::High);
    assert_eq!(rig.last_metrics().frequency, Frequency::High);
    assert_eq!(
        rig.hw.frequency_log(),
        [
            Frequency::High,
            Frequency::Low,
            Frequency::Medium,
            Frequency::High
        ],
        "one request per change, plus the initial one on start"
    );
}

#[test]
fn manual_frequency_overrides_auto_until_switched_back() {
    let rig = Rig::new(default_settings());
    rig.fix(0, 0.0, -700.0, 5.0, 0.0);
    assert_eq!(rig.tracking.frequency(), Frequency::Low);

    assert!(rig.tracking.set_frequency(Frequency::High));
    assert_eq!(
        rig.tracking.frequency_mode(),
        FrequencyMode::Manual(Frequency::High)
    );
    rig.fix(5_000, 0.0, -675.0, 5.0, 0.0);
    assert_eq!(
        rig.tracking.frequency(),
        Frequency::High,
        "auto must not undo it"
    );

    rig.tracking.set_frequency_mode(FrequencyMode::Auto);
    assert_eq!(
        rig.tracking.frequency(),
        Frequency::Low,
        "re-evaluated at once"
    );
}

#[test]
fn high_frequency_window_holds_high_far_from_the_line() {
    let rig = Rig::new(default_settings());
    rig.tracking
        .set_high_frequency_window(Some((10_000, 20_000)));
    rig.fix(0, 0.0, -700.0, 5.0, 0.0);
    assert_eq!(rig.tracking.frequency(), Frequency::Low);
    rig.fix(10_000, 0.0, -650.0, 5.0, 0.0);
    assert_eq!(rig.tracking.frequency(), Frequency::High);
    rig.fix(25_000, 0.0, -575.0, 5.0, 0.0);
    assert_eq!(rig.tracking.frequency(), Frequency::Low);
}

#[test]
fn metrics_report_distance_vmg_and_eta() {
    let mut settings = default_settings();
    settings.bow_offset_m = 4.0;
    settings.ui_ema_alpha = 1.0; // no smoothing
    let rig = Rig::new(settings);
    for sec in 0..=5 {
        rig.fix(sec * 1_000, 10.0, -60.0 + sec as f64 * 4.0, 4.0, 0.0);
    }
    // Receiver at y = -40, bow at y = -36, closing at 4 m/s
    let m = rig.last_metrics();
    assert!((m.distance_to_line_m - 36.0).abs() < 0.2);
    assert!((m.signed_cross_track_m + 36.0).abs() < 0.2);
    assert!((m.vmg_to_line_mps - 4.0).abs() < 0.1);
    assert!((m.inward_speed_mps - 4.0).abs() < 0.1);
    assert!((m.eta_seconds.unwrap() - 9.0).abs() < 0.3);
    assert_eq!(m.eta_seconds, m.raw_eta_seconds);
    assert!((m.sog_mps - 4.0).abs() < 0.1);
    let bow = proj().to_enu(m.bow_position);
    let rx = proj().to_enu(m.receiver_position);
    assert!((bow.y - rx.y - 4.0).abs() < 1e-6);
}

#[test]
fn metrics_are_throttled_to_the_output_interval() {
    let mut settings = default_settings();
    settings.output_interval_ms = 1_000;
    let rig = Rig::new(settings);
    // 5 Hz fixes for 4 s
    for i in 0..=20 {
        rig.fix(i * 200, 0.0, -100.0 + i as f64 * 0.8, 4.0, 0.0);
    }
    let times: Vec<i64> = rig
        .metrics
        .lock()
        .unwrap()
        .iter()
        .map(|m| m.timestamp_ms)
        .collect();
    assert_eq!(times, [0, 1_000, 2_000, 3_000, 4_000]);
}

#[test]
fn invalid_settings_are_refused() {
    let degenerate = GateTriangle {
        pin_a: ORIGIN,
        pin_b: ORIGIN,
        inside_mark: ORIGIN,
    };
    assert!(TrackingLib::new(TrackingLibSettings::new(degenerate, gate_at(0.0))).is_err());

    let mut negative_bow = default_settings();
    negative_bow.bow_offset_m = -1.0;
    assert!(TrackingLib::new(negative_bow).is_err());

    let rig = Rig::new(default_settings());
    let mut bad = rig.tracking.settings();
    bad.finish_gate = degenerate;
    assert!(!rig.tracking.update(bad));
    assert_eq!(
        rig.tracking.settings(),
        default_settings(),
        "nothing changed"
    );
}

#[test]
fn geo_data_callback_passes_through_and_stop_silences_everything() {
    let rig = Rig::new(default_settings());
    let geo_count = Arc::new(Mutex::new(0));
    let counter = geo_count.clone();
    rig.tracking
        .register_geo_data_cb(move |_| *counter.lock().unwrap() += 1);

    rig.fix(0, 0.0, -50.0, 4.0, 0.0);
    rig.fix(1_000, 0.0, -46.0, 4.0, 0.0);
    assert_eq!(*geo_count.lock().unwrap(), 2);
    assert_eq!(rig.metrics.lock().unwrap().len(), 2);

    rig.tracking.stop();
    rig.fix(2_000, 0.0, -42.0, 4.0, 0.0);
    assert_eq!(*geo_count.lock().unwrap(), 2);
    assert_eq!(rig.metrics.lock().unwrap().len(), 2);
}

#[test]
fn simulated_sail_across_the_line_with_auto_frequency() {
    let mut settings = default_settings();
    settings.bow_offset_m = 5.0;
    let rig = Rig::new(settings);

    // Start 800 m South of the line and sail North at 5 m/s with 2 m GPS noise.
    // The simulator obeys the frequency the library requests.
    let mut sim = BoatSim::new(ORIGIN, 0, 0.0, 5.0)
        .with_start_offset(5.0, -800.0)
        .with_noise(2.0, 11)
        .with_high_rate_interval_ms(200);
    sim.add_leg(200.0, 0.0, 5.0);
    rig.hw.play(&mut sim);

    // Far away the library asks for Low, then Medium, then High near the line.
    let log = rig.hw.frequency_log();
    assert_eq!(
        &log[..4],
        [
            Frequency::High,
            Frequency::Low,
            Frequency::Medium,
            Frequency::High
        ]
    );

    // The bow (5 m ahead of the receiver) truly crosses when the receiver is at y = -5:
    // 795 m at 5 m/s = 159 s.
    let crossings = rig.crossings();
    assert_eq!(crossings.len(), 1, "exactly one crossing: {crossings:?}");
    assert_eq!(crossings[0].direction, CrossingDirection::In);
    let error_ms = crossings[0].timestamp_ms - 159_000;
    assert!(error_ms.abs() < 1_500, "crossing time off by {error_ms} ms");

    // Fixes were 5 s apart at Low and 0.2 s apart at High
    let truth = sim.truth();
    assert_eq!(truth[2].timestamp_ms - truth[1].timestamp_ms, 5_000);
    let near_line: Vec<i64> = truth
        .iter()
        .map(|t| t.timestamp_ms)
        .filter(|t| (158_000..=160_000).contains(t))
        .collect();
    assert_eq!(near_line.len(), 11);
}
