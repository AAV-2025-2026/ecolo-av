//! The level body against made-up drives whose truth is known.

use car_model::springs::{BodySprings, Ride};

use crate::body::{ImuSample, LevelBody, OdomSample, State, G};
use crate::settings::Settings;

const DESCRIPTION: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../../../bringup/aav_description/config"
);

fn settings() -> Settings {
    let mut s = Settings::from_files(
        &format!("{DESCRIPTION}/vehicle.yaml"),
        &format!("{DESCRIPTION}/sensors/imu_yahboom.yaml"),
    )
    .unwrap();
    // The IMU square on the body here; the springs without masts or delays, the truth's.
    s.imu.rotation = crate::frame::rpy(0.0, 0.0, 0.0);
    s.springs.mounts.clear();
    s.springs.delays = car_model::springs::Delays::default();
    s.springs.imu_lag = 0.0;
    s
}

/// A drive at 50 Hz: speed(t) and the road's pitch(t) given; the body's pitch the springs'
/// (the truth); the IMU reads what that body feels. Returns (t, truth's body pitch, the
/// level body's).
fn drive(
    seconds: f64,
    speed: impl Fn(f64) -> f64,
    road_pitch: impl Fn(f64) -> f64,
) -> (LevelBody, Vec<(f64, f64, f64)>) {
    let s = settings();
    let pv = s.springs.pivots();
    let h = s.imu.xyz[2] - pv.pitch_z;
    let mut truth = BodySprings::new(s.springs.clone());
    let mut lb = LevelBody::new(s, false);
    let dt = 0.02;
    let (mut last_pitch, mut last_rate) = (0.0, 0.0);
    let mut out = Vec::new();
    for i in 0..(seconds / dt) as usize {
        let t = i as f64 * dt;
        let v = speed(t);
        let a = (speed(t + 1e-3) - speed(t - 1e-3)) / 2e-3;
        for _ in 0..20 {
            truth.step(
                Ride {
                    accel: a,
                    ..Ride::default()
                },
                dt / 20.0,
            );
        }
        let body = truth.body().pitch;
        let theta = body + road_pitch(t);
        let rate = (theta - last_pitch) / dt;
        let turn_accel = (rate - last_rate) / dt;
        last_pitch = theta;
        last_rate = rate;
        lb.on_odom(OdomSample {
            stamp: t,
            speed: v,
            yaw_rate: 0.0,
            yaw: 0.0,
        });
        lb.on_imu(ImuSample {
            stamp: t,
            // A real IMU is never quite still: a hair of noise, so no value repeats.
            gyro: [if i % 2 == 0 { 1e-9 } else { -1e-9 }, rate, 0.0],
            accel: [
                a * theta.cos() - G * theta.sin() + turn_accel * h,
                0.0,
                G * theta.cos() + a * theta.sin(),
            ],
        });
        out.push((t, body, lb.status(t).body.pitch));
    }
    (lb, out)
}

/// 0 to 3 m/s in 1 s, held, stopped at 3 m/s² from 5 s, stood.
fn stop(t: f64) -> f64 {
    match t {
        t if t < 0.0 => 0.0,
        t if t < 1.0 => 3.0 * t,
        t if t < 5.0 => 3.0,
        t if t < 6.0 => 3.0 - 3.0 * (t - 5.0),
        _ => 0.0,
    }
}

#[test]
fn standing_level_is_level() {
    let (lb, out) = drive(5.0, |_| 0.0, |_| 0.0);
    assert!(out.iter().all(|(_, _, p)| p.abs() < 1e-6));
    assert_eq!(lb.status(4.9).state, State::Level);
}

#[test]
fn a_hard_stop_is_taken_out() {
    let (_, out) = drive(9.0, stop, |_| 0.0);
    let during: Vec<_> = out
        .iter()
        .filter(|(t, _, _)| (5.3..6.0).contains(t))
        .collect();
    let peak = during.iter().map(|(_, b, _)| b.abs()).fold(0.0, f64::max);
    assert!(peak > 0.01, "the truth pitched {peak}");
    for (t, b, p) in &during {
        assert!((p - b).abs() < 0.25 * peak, "{t}: truth {b}, measured {p}");
    }
}

#[test]
fn a_hill_is_the_road_not_the_body() {
    // Standing on a 3° slope, then driving onto 5°: the road, learnt as the slope.
    let road = |t: f64| {
        if t < 10.0 {
            3f64.to_radians()
        } else {
            5f64.to_radians()
        }
    };
    let (lb, out) = drive(30.0, |t| (0.5 * (t - 8.0)).clamp(0.0, 1.0), road);
    let (_, _, last) = out.last().copied().unwrap_or_default();
    assert!(last.abs() < 0.1f64.to_radians(), "{last}");
    let slope = lb.status(29.9).slope.1;
    assert!(
        (slope - 5f64.to_radians()).abs() < 0.2f64.to_radians(),
        "{slope}"
    );
    // While the slope is learnt, the sway never passes the cap (3°).
    assert!(out
        .iter()
        .all(|(_, _, p)| p.abs() <= 3f64.to_radians() + 1e-9));
}

#[test]
fn a_quiet_imu_eases_to_level_and_never_blocks() {
    let (lb, _) = drive(7.0, stop, |_| 0.0);
    let (fresh, state) = lb.frame(6.98);
    assert_eq!(state, State::Level);
    assert!(fresh.body.pitch.abs() > 0.0);
    let (half, state) = lb.frame(6.98 + 0.2 + 0.25);
    assert_eq!(state, State::Stale);
    assert!((half.body.pitch / fresh.body.pitch - 0.5).abs() < 0.1);
    let (gone, _) = lb.frame(10.0);
    assert_eq!(gone.body.pitch, 0.0);
    assert!((gone.stamp - 10.0).abs() < 1e-12);
    let (level, msg, _) = lb.status_values(10.0);
    assert_eq!(level, 1);
    assert!(msg.contains("stale"), "{msg}");
}

#[test]
fn repeated_values_are_one_value() {
    let mut lb = LevelBody::new(settings(), false);
    let s = ImuSample {
        stamp: 0.0,
        gyro: [0.0; 3],
        accel: [0.0, 0.0, G],
    };
    lb.on_imu(s);
    // The module sends each value 4 times: the repeats change nothing.
    let before = lb.status(0.0);
    for k in 1..4 {
        lb.on_imu(ImuSample {
            stamp: f64::from(k) * 0.005,
            ..s
        });
    }
    assert_eq!(lb.status(0.0), before);
}

#[test]
fn the_status_carries_what_a_screen_needs() {
    let (lb, _) = drive(9.0, stop, |_| 0.0);
    let (_, _, values) = lb.status_values(8.99);
    let keys: Vec<&str> = values.iter().map(|(k, _)| k.as_str()).collect();
    for k in [
        "state",
        "roll",
        "pitch",
        "pred_pitch",
        "tilt_pitch",
        "slope_pitch",
        "yaw",
        "step_t",
        "step_pitch",
        "step_pred",
    ] {
        assert!(keys.contains(&k), "{k} missing: {keys:?}");
    }
}
