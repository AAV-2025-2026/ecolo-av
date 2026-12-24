//! The level body against made-up drives whose truth is known.

use car_model::springs::{BodySprings, Ride};

use crate::body::{ImuSample, LevelBody, OdomSample, State, WheelSample, G};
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
    // The odometry here is the truth's speed, on time.
    s.odom_lag = 0.0;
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

/// A hard stop as the stack sees it (Ravensim, 18 Dec): the brake builds over 0.8 s to
/// 2 m/s² and holds till the car stands. The truth is the whole springs (the delays, the
/// IMU's mast); the IMU reads its own point on the mast; the odometry comes at 25 Hz,
/// `settings.odom_lag` s behind its stamp (the EKF's). Returns (t, the truth's body pitch,
/// the level body's).
fn hard_stop(lag: f64) -> Vec<(f64, f64, f64)> {
    let mut s = Settings::from_files(
        &format!("{DESCRIPTION}/vehicle.yaml"),
        &format!("{DESCRIPTION}/sensors/imu_yahboom.yaml"),
    )
    .unwrap();
    s.imu.rotation = crate::frame::rpy(0.0, 0.0, 0.0);
    s.springs.imu_lag = 0.0;
    s.odom_lag = lag;
    let pv = s.springs.pivots();
    let mast = s
        .springs
        .mounts
        .iter()
        .find(|m| m.link == "imu_link")
        .map_or(0.0, |m| m.length);
    let [xi, _, zi] = s.imu.xyz;
    // Turned by `angle` (+ nose down) about the y axis: (x, z).
    let turn = |angle: f64, x: f64, z: f64| {
        let (sn, c) = angle.sin_cos();
        (x * c + z * sn, -x * sn + z * c)
    };
    // The IMU's point in base_link, the body at `body` and the mast at `swing` over it.
    let point = |body: f64, swing: f64| {
        let (fx, fz) = turn(body, xi - pv.pitch_x, zi - mast - pv.pitch_z);
        let (mx, mz) = turn(body + swing, 0.0, mast);
        (pv.pitch_x + fx + mx, pv.pitch_z + fz + mz)
    };
    let mut truth = BodySprings::new(s.springs.clone());
    let mut lb = LevelBody::new(s, false);
    let h = 1e-3;
    let (brake, build, most) = (4.0, 0.8, 2.0);
    let mut v = 3.0;
    let mut speeds = Vec::new();
    let mut states: Vec<(f64, f64, f64)> = Vec::new();
    let mut out = Vec::new();
    for i in 0..8000usize {
        let t = i as f64 * h;
        let a = if t >= brake && v > 0.0 {
            -most * ((t - brake) / build).min(1.0)
        } else {
            0.0
        };
        speeds.push(v);
        truth.step(
            Ride {
                accel: a,
                ..Ride::default()
            },
            h,
        );
        v = (v + a * h).max(0.0);
        let swing = truth.mount("imu_link").map_or(0.0, |(m, _)| m.pitch);
        let body = truth.body().pitch;
        states.push((body, swing, a));
        // The odometry: 25 Hz, `lag` s late.
        if i % 40 == 0 {
            let late = ((t - lag) / h).round().max(0.0) as usize;
            lb.on_odom(OdomSample {
                stamp: t,
                speed: speeds[late.min(i)],
                yaw_rate: 0.0,
                yaw: 0.0,
            });
        }
        // The IMU: 50 Hz, its point's acceleration and turn from the steps either side.
        if i % 20 == 0 && i >= 2 {
            let k = i - 1;
            let (b0, s0, _) = states[k - 1];
            let (b1, s1, a1) = states[k];
            let (b2, s2, _) = states[k + 1];
            let (p0, p1, p2) = (point(b0, s0), point(b1, s1), point(b2, s2));
            let ax = a1 + (p2.0 - 2.0 * p1.0 + p0.0) / (h * h);
            let az = G + (p2.1 - 2.0 * p1.1 + p0.1) / (h * h);
            let tilt = b1 + s1;
            let rate = ((b2 + s2) - (b0 + s0)) / (2.0 * h);
            let (sn, c) = tilt.sin_cos();
            let tk = k as f64 * h;
            lb.on_imu(ImuSample {
                stamp: tk,
                gyro: [if i % 40 == 0 { 1e-9 } else { -1e-9 }, rate, 0.0],
                accel: [c * ax - sn * az, 0.0, sn * ax + c * az],
            });
            out.push((tk, b1, lb.status(tk).body.pitch));
        }
    }
    out
}

#[test]
fn a_hard_stop_s_peak_is_measured_within_a_tenth() {
    // The odometry 80 ms late, as Ravensim's EKF was on 18 Dec (`Settings::odom_lag`).
    let out = hard_stop(0.08);
    let stop: Vec<_> = out.iter().filter(|(t, _, _)| *t > 4.0).collect();
    let true_peak = stop.iter().map(|(_, b, _)| *b).fold(0.0, f64::max);
    let peak = stop.iter().map(|(_, _, p)| *p).fold(0.0, f64::max);
    assert!(
        true_peak > 1f64.to_radians(),
        "the truth pitched {true_peak}"
    );
    assert!(
        (peak - true_peak).abs() < 0.1 * true_peak,
        "the peak: truth {:.3}°, measured {:.3}°",
        true_peak.to_degrees(),
        peak.to_degrees()
    );
    let rms =
        (stop.iter().map(|(_, b, p)| (p - b).powi(2)).sum::<f64>() / stop.len() as f64).sqrt();
    assert!(rms < 0.1 * true_peak, "RMS {:.3}°", rms.to_degrees());
}

/// A rigid body braking harder and harder (as an e-stop's brake builds), level all along:
/// the IMU (50 Hz) feels only the push; the odometry comes with every `every`-th IMU
/// value, its speed `odom_lag` late. The filter is told a noisy gyro, so gravity steers it
/// and any push left in the force shows as tilt. Returns the most tilt seen (rad).
fn braking_rigid_tilt(jerk: f64, every: usize) -> f64 {
    let mut s = settings();
    s.springs.pitch.frequency = 0.0;
    s.springs.roll.frequency = 0.0;
    s.springs.heave.frequency = 0.0;
    s.odom_lag = 0.08;
    s.noise.gyro_white = 3e-3;
    let lag = s.odom_lag;
    let mut lb = LevelBody::new(s, false);
    let dt = 0.02;
    let speed = |t: f64| -> f64 {
        let u = (t - 5.0).max(0.0);
        (3.0 - 0.5 * jerk * u * u).max(0.0)
    };
    let mut most: f64 = 0.0;
    for i in 0..(7.0 / dt) as usize {
        let t = i as f64 * dt;
        let a = (speed(t + 1e-4) - speed(t - 1e-4)) / 2e-4;
        if i % every == 0 {
            lb.on_odom(OdomSample {
                stamp: t,
                speed: speed(t - lag),
                yaw_rate: 0.0,
                yaw: 0.0,
            });
        }
        lb.on_imu(ImuSample {
            stamp: t,
            gyro: [if i % 2 == 0 { 1e-9 } else { -1e-9 }, 0.0, 0.0],
            accel: [a, 0.0, G],
        });
        if t > 5.0 && speed(t) > 0.0 {
            most = most.max(lb.status(t).tilt.1.abs());
        }
    }
    most
}

#[test]
fn a_building_brake_is_not_read_as_tilt() {
    // 19 Dec: the force was held back `odom_lag` and low-passed at the IMU's rate, against
    // Δv/Δt that stands for the middle of the odometry's step, low-passed at its rate and
    // held till the next: as the brake built at 2.5 m/s³ the push came short, and gravity
    // read the level body 0.2° nose down (25 Hz odometry; 0.33° at 10 Hz). Each step's push
    // is now set against the mean force over that same step, at any odometry rate.
    for every in [1, 2, 5] {
        let tilt = braking_rigid_tilt(2.5, every);
        assert!(
            tilt < 0.01f64.to_radians(),
            "odometry at {} Hz: tilt {:.3}° on a level body",
            50 / every,
            tilt.to_degrees()
        );
    }
}

/// A rigid body braking at 2.5 m/s³ from 5 s, level all along, as
/// [`braking_rigid_tilt`]: the EKF's odometry at 25 Hz reads `ekf(t)` (it says it is
/// `odom_lag` 0.08 s late); the wheels at 50 Hz read the true speed until `wheels_until` s.
/// Returns the most tilt seen while stopping (rad).
fn braking_with_wheels(ekf: impl Fn(f64) -> f64, wheels_until: f64) -> f64 {
    let mut s = settings();
    s.springs.pitch.frequency = 0.0;
    s.springs.roll.frequency = 0.0;
    s.springs.heave.frequency = 0.0;
    s.odom_lag = 0.08;
    s.wheels_lag = 0.0;
    s.noise.gyro_white = 3e-3;
    let mut lb = LevelBody::new(s, false);
    let dt = 0.02;
    let speed = |t: f64| -> f64 {
        let u = (t - 5.0).max(0.0);
        (3.0 - 1.25 * u * u).max(0.0)
    };
    let mut most: f64 = 0.0;
    for i in 0..(7.0 / dt) as usize {
        let t = i as f64 * dt;
        let a = (speed(t + 1e-4) - speed(t - 1e-4)) / 2e-4;
        if i % 2 == 0 {
            lb.on_odom(OdomSample {
                stamp: t,
                speed: ekf(t),
                yaw_rate: 0.0,
                yaw: 0.0,
            });
        }
        if t < wheels_until {
            lb.on_wheels(WheelSample {
                stamp: t,
                speed: speed(t),
            });
        }
        lb.on_imu(ImuSample {
            stamp: t,
            gyro: [if i % 2 == 0 { 1e-9 } else { -1e-9 }, 0.0, 0.0],
            accel: [a, 0.0, G],
        });
        if t > 5.0 && speed(t) > 0.0 {
            most = most.max(lb.status(t).tilt.1.abs());
        }
    }
    most
}

/// The EKF's speed with its control term, as Ravensim's on 22 Dec: told to stop, it runs
/// 0.05 s ahead of the wheels.
fn ekf_ahead(t: f64) -> f64 {
    let u = (t + 0.05 - 5.0).max(0.0);
    (3.0 - 1.25 * u * u).max(0.0)
}

#[test]
fn the_push_is_the_wheels_not_the_ekfs_guess() {
    // 22 Dec: the EKF's speed ran ahead of the wheels through a hard stop (its control
    // term), where `odom_lag` took it as 0.08 s behind: the push came early and gravity
    // read tilt (the peak 7 % low on average). The wheels' own speed carries the push.
    let alone = braking_with_wheels(ekf_ahead, 0.0);
    let wheels = braking_with_wheels(ekf_ahead, f64::INFINITY);
    assert!(
        alone > 1f64.to_radians(),
        "the EKF alone: tilt {:.3}°",
        alone.to_degrees()
    );
    assert!(
        wheels < 0.01f64.to_radians(),
        "with the wheels: tilt {:.3}° on a level body",
        wheels.to_degrees()
    );
}

#[test]
fn silent_wheels_leave_the_push_to_the_ekf() {
    // The wheels go quiet at 2 s; the EKF's speed (here 0.08 s late, as it says) carries
    // the push through the stop at 5 s.
    let tilt = braking_with_wheels(
        |t| {
            let u = (t - 0.08 - 5.0).max(0.0);
            (3.0 - 1.25 * u * u).max(0.0)
        },
        2.0,
    );
    assert!(
        tilt < 0.01f64.to_radians(),
        "tilt {:.3}° on a level body",
        tilt.to_degrees()
    );
}
