//! The level body: the body's sway from the IMU, the masts from the springs, the frames.
//!
//! At each new IMU value ([`LevelBody::on_imu`]; the design's "How the filter works"):
//!
//! 1. the reading into `base_link`'s axes by the IMU's mount;
//! 2. each axis's filter predicts with the gyro (Euler's rates, r the EKF's yaw rate);
//! 3. the push taken out of the accelerometer: the odometry's forward acceleration and
//!    v r, the yaw's lever arms, and the body's own turning × the IMU's height above
//!    its pivot; gravity's angle corrects, unless it can't be trusted (D6);
//! 4. the springs predict the body and each mast (D2);
//! 5. the body = the tilt less the IMU's mast less the road's slope, capped (D3, D8, D9);
//! 6. the frame, stamped with the IMU's stamp less its lag (D12).

use std::collections::VecDeque;

use car_model::springs::{BodySprings, Ride, Sway as SpringSway};

use crate::filter::{Axis, Noise};
use crate::frame::{turn, Frame, History, Sway};
use crate::selfcheck::{SelfCheck, Verdict};
use crate::settings::Settings;

/// m/s²: gravity.
pub const G: f64 = 9.80665;
/// rad/s²: the body turning faster than this, gravity's angle isn't trusted (D6).
const MOST_TURN_ACCEL: f64 = 2.0;
/// m/s³: the odometry's jerk over this, the same.
const MOST_JERK: f64 = 5.0;
/// m/s²: the specific force off g by more than this (a kerb, a pothole), the same.
const MOST_OFF_G: f64 = 1.5;
/// m/s² of forward and sideways push under which the car counts as steady (D8).
const STEADY: f64 = 0.3;
/// s: the odometry's acceleration and the gyro's rate of change, low-passed alike.
const SMOOTH: f64 = 0.1;
/// s: a gap between IMU values longer than this starts the filter's step afresh.
const LONGEST_STEP: f64 = 0.2;
/// m/s and rad/s: the car stands under these (the self-check).
const STILL_SPEED: f64 = 0.02;
const STILL_TURN: f64 = 0.01;
/// m/s²: a stop this hard starts a step response's record (D19).
const STEP_PUSH: f64 = 1.5;
/// s of a step response kept: before it, and in all.
const STEP_BEFORE: f64 = 0.5;
const STEP_LONG: f64 = 3.0;

/// One IMU message, in the IMU's own axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    /// s.
    pub stamp: f64,
    /// rad/s.
    pub gyro: [f64; 3],
    /// m/s², gravity included.
    pub accel: [f64; 3],
}

/// One odometry message (`/localization/odom/local`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OdomSample {
    /// s.
    pub stamp: f64,
    /// m/s, forward.
    pub speed: f64,
    /// rad/s.
    pub yaw_rate: f64,
    /// rad.
    pub yaw: f64,
}

/// Whether the frames can be believed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No IMU value yet: level.
    Waiting,
    /// The IMU and the odometry are fresh.
    Level,
    /// One of them went quiet: easing to level (D11).
    Stale,
}

impl State {
    /// Its word.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            State::Waiting => "WAITING",
            State::Level => "LEVEL",
            State::Stale => "STALE",
        }
    }
}

/// A recorded step: the stop's start, then the measured and predicted pitch (rad) each
/// 50 ms.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct StepRecord {
    /// s from the record's start.
    pub t: Vec<f64>,
    /// rad: the IMU's pitch, its slope taken out.
    pub measured: Vec<f64>,
    /// rad: the springs' body and IMU mast.
    pub predicted: Vec<f64>,
}

/// The odometry, differentiated and smoothed.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Push {
    stamp: f64,
    speed: f64,
    yaw_rate: f64,
    yaw: f64,
    accel: f64,
    /// m/s² and 1/s²: v r and r², low-passed as the acceleration is.
    lateral: f64,
    spin: f64,
    yaw_accel: f64,
    jerk: f64,
    seen: bool,
}

/// Everything the status says.
#[derive(Debug, Clone, PartialEq)]
pub struct Status {
    /// The state.
    pub state: State,
    /// rad: the body's sway (what is taken out).
    pub body: Sway,
    /// rad: the filter's tilt (the IMU's).
    pub tilt: (f64, f64),
    /// rad: the springs' body.
    pub predicted: Sway,
    /// rad: the road.
    pub slope: (f64, f64),
    /// rad, rad/s: the EKF's yaw and turn; the gyro's z.
    pub yaw: f64,
    /// rad/s.
    pub yaw_rate: f64,
    /// rad/s: the raw gyro's z, in `base_link`'s axes.
    pub gyro_z: f64,
    /// Whether the sway was cut by the cap this value.
    pub capped: bool,
}

/// The level body.
#[derive(Debug, Clone)]
pub struct LevelBody {
    settings: Settings,
    noise: Noise,
    roll: Option<Axis>,
    pitch: Option<Axis>,
    springs: BodySprings,
    push: Push,
    last_values: Option<[f64; 6]>,
    last_new: Option<f64>,
    last_rates: [f64; 3],
    turn_accel: [f64; 3],
    /// The specific force less the yaw's and the body's own push (`base_link`'s axes), and
    /// the filters' roll and pitch, low-passed as the odometry's acceleration is (D5).
    felt: Option<([f64; 3], (f64, f64))>,
    /// The raw force and the angles, kept `odom_lag` s (the odometry's own lag).
    waiting: VecDeque<(f64, [f64; 3], (f64, f64))>,
    slope: Option<(f64, f64)>,
    status: Status,
    history: History,
    selfcheck: SelfCheck,
    step: Option<(f64, StepRecord)>,
    /// The last whole step response.
    pub last_step: Option<StepRecord>,
}

impl LevelBody {
    /// From the car's numbers. `model_checks`: the self-check also against the IMU's model
    /// file (the real car); off in the simulator.
    #[must_use]
    pub fn new(settings: Settings, model_checks: bool) -> Self {
        let n = settings.noise;
        // R: the accelerometer's spread at ~50 values a second, the 10 Hz line, and the
        // odometry's acceleration error (0.2 m/s²), as an angle.
        let spread = n.accel_white * 50f64.sqrt() + n.line + 0.2;
        let noise = Noise {
            q_angle: (10.0 * n.gyro_white).powi(2),
            q_bias: n.gyro_bias_walk.powi(2).max(1e-12),
            r: (spread / G).powi(2),
        };
        let selfcheck = SelfCheck::new(n, model_checks, settings.still_min, settings.still_max);
        LevelBody {
            springs: BodySprings::new(settings.springs.clone()),
            settings,
            noise,
            roll: None,
            pitch: None,
            push: Push::default(),
            last_values: None,
            last_new: None,
            last_rates: [0.0; 3],
            turn_accel: [0.0; 3],
            felt: None,
            waiting: VecDeque::new(),
            slope: None,
            status: Status {
                state: State::Waiting,
                body: Sway::default(),
                tilt: (0.0, 0.0),
                predicted: Sway::default(),
                slope: (0.0, 0.0),
                yaw: 0.0,
                yaw_rate: 0.0,
                gyro_z: 0.0,
                capped: false,
            },
            history: History::new(1.0),
            selfcheck,
            step: None,
            last_step: None,
        }
    }

    /// The settings.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// The odometry: its speed, turn and yaw; the acceleration and jerk from them.
    pub fn on_odom(&mut self, o: OdomSample) {
        let p = &mut self.push;
        if p.seen && o.stamp > p.stamp {
            let dt = o.stamp - p.stamp;
            let k = (dt / SMOOTH).min(1.0);
            let accel = p.accel + k * ((o.speed - p.speed) / dt - p.accel);
            p.jerk += k * ((accel - p.accel) / dt - p.jerk);
            p.accel = accel;
            p.yaw_accel += k * ((o.yaw_rate - p.yaw_rate) / dt - p.yaw_accel);
            p.lateral += k * (o.speed * o.yaw_rate - p.lateral);
            p.spin += k * (o.yaw_rate * o.yaw_rate - p.spin);
        } else if !p.seen {
            p.lateral = o.speed * o.yaw_rate;
            p.spin = o.yaw_rate * o.yaw_rate;
        }
        if !p.seen || o.stamp >= p.stamp {
            p.stamp = o.stamp;
            p.speed = o.speed;
            p.yaw_rate = o.yaw_rate;
            p.yaw = o.yaw;
            p.seen = true;
        }
        self.status.yaw = o.yaw;
        self.status.yaw_rate = o.yaw_rate;
    }

    /// One IMU message. A new value (not a repeat) steps everything: the self-check's
    /// verdict, when a still window closes.
    pub fn on_imu(&mut self, s: ImuSample) -> Option<Verdict> {
        let values = [
            s.gyro[0], s.gyro[1], s.gyro[2], s.accel[0], s.accel[1], s.accel[2],
        ];
        if !values.iter().all(|v| v.is_finite()) || self.last_values == Some(values) {
            return None;
        }
        self.last_values = Some(values);
        let dt = match self.last_new {
            Some(t) if s.stamp > t && s.stamp - t <= LONGEST_STEP => s.stamp - t,
            Some(t) if s.stamp <= t => return None,
            _ => 0.0,
        };
        self.last_new = Some(s.stamp);
        let m = self.settings.imu;
        let w = turn(&m.rotation, s.gyro);
        let f = turn(&m.rotation, s.accel);
        self.status.gyro_z = w[2];
        // The body's own turning this step (rad/s²): raw for the push, smoothed for D6.
        let mut turning = [0.0; 3];
        if dt > 0.0 {
            let k = (dt / (0.5 * SMOOTH)).min(1.0);
            for (((acc, raw), now), before) in self
                .turn_accel
                .iter_mut()
                .zip(&mut turning)
                .zip(w)
                .zip(self.last_rates)
            {
                *raw = (now - before) / dt;
                *acc += k * (*raw - *acc);
            }
        }
        self.last_rates = w;
        let fresh_odom = self.push.seen && s.stamp - self.push.stamp <= self.settings.stale_odom;
        let (v, r, a, r_dot, jerk) = if fresh_odom {
            let p = &self.push;
            (p.speed, p.yaw_rate, p.accel, p.yaw_accel, p.jerk)
        } else {
            (0.0, w[2], 0.0, 0.0, 0.0)
        };
        // The odometry's push, each part low-passed (SMOOTH): the plane's, the yaw's
        // lever arms.
        let (lateral, spin) = if fresh_odom {
            (self.push.lateral, self.push.spin)
        } else {
            (0.0, w[2] * w[2])
        };

        // The push taken out (D5): the plane's and the yaw's lever arms from the odometry,
        // the body's own turning from the gyro. The odometry's come low-passed (SMOOTH) and
        // `odom_lag` s late: the IMU's force is held back as long and low-passed alike, and
        // gravity's angle is set against the filter's angle of that time. Unmatched, a
        // stop's start reads as tilt (the acceleration ~0.1 s behind the force).
        let pv = self.settings.springs.pivots();
        let [xi, _, zi] = m.xyz;
        let felt_now = [
            f[0] - turning[1] * (zi - pv.pitch_z),
            f[1] + turning[0] * (zi - pv.roll_z),
            f[2],
        ];
        let push = [a - spin * xi, lateral + r_dot * xi];
        let trusted = self.turn_accel[0].abs() <= MOST_TURN_ACCEL
            && self.turn_accel[1].abs() <= MOST_TURN_ACCEL
            && jerk.abs() <= MOST_JERK
            && ((f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt() - G).abs() <= MOST_OFF_G;

        // The filters: started from gravity, then the gyro predicts and gravity corrects.
        let noise = self.noise;
        let lag = self.settings.odom_lag;
        let (roll, pitch) = match (&mut self.roll, &mut self.pitch) {
            (Some(roll), Some(pitch)) if dt > 0.0 => {
                let (phi, theta) = (roll.angle, pitch.angle);
                let phi_dot = w[0] + (w[1] * phi.sin() + r * phi.cos()) * theta.tan();
                let theta_dot = w[1] * phi.cos() - r * phi.sin();
                roll.predict(phi_dot, dt, &noise);
                pitch.predict(theta_dot, dt, &noise);
                // The force and the angles `lag` s ago, low-passed as the acceleration is.
                self.waiting
                    .push_back((s.stamp, felt_now, (roll.angle, pitch.angle)));
                while self.waiting.len() > 1 && self.waiting[1].0 <= s.stamp - lag + 1e-9 {
                    self.waiting.pop_front();
                }
                let (_, felt_then, angles_then) = self.waiting[0];
                let k = (dt / SMOOTH).min(1.0);
                let (felt, then) = self.felt.get_or_insert((felt_then, angles_then));
                for (lp, x) in felt.iter_mut().zip(felt_then) {
                    *lp += k * (x - *lp);
                }
                then.0 += k * (angles_then.0 - then.0);
                then.1 += k * (angles_then.1 - then.1);
                let fx = felt[0] - push[0];
                let fy = felt[1] - push[1];
                let fz = felt[2];
                if trusted {
                    let (_, moved) = roll.correct_then(fy.atan2(fz), then.0, &noise);
                    then.0 += moved;
                    let (_, moved) = pitch.correct_then((-fx).atan2(fy.hypot(fz)), then.1, &noise);
                    then.1 += moved;
                }
                (roll.angle, pitch.angle)
            }
            (Some(roll), Some(pitch)) => {
                // A gap: the low-passes start afresh.
                self.felt = None;
                self.waiting.clear();
                (roll.angle, pitch.angle)
            }
            _ => {
                let fx = felt_now[0] - push[0];
                let fy = felt_now[1] - push[1];
                let gravity_roll = fy.atan2(felt_now[2]);
                let gravity_pitch = (-fx).atan2(fy.hypot(felt_now[2]));
                self.roll = Some(Axis::new(gravity_roll, 0.02, 0.01));
                self.pitch = Some(Axis::new(gravity_pitch, 0.02, 0.01));
                (gravity_roll, gravity_pitch)
            }
        };

        // The springs predict the body and the masts.
        self.springs.step(
            Ride {
                accel: a,
                lateral: v * r,
                vertical: 0.0,
            },
            dt,
        );
        let mast = |link: &str| -> SpringSway {
            self.springs
                .mount(link)
                .map_or(SpringSway::default(), |(s, _)| s)
        };
        let (imu_mast, lidar_mast) = (mast("imu_link"), mast("lidar_link"));
        let predicted = self.springs.body();

        // The slope: the tilt's slow part, learnt only while steady.
        let level = (roll - imu_mast.roll, pitch - imu_mast.pitch);
        let steady = a.abs() < STEADY && (v * r).abs() < STEADY;
        let slope = match self.slope {
            None => level,
            Some(s) if steady && dt > 0.0 => {
                let k = (dt / self.settings.slope_tau).min(1.0);
                (s.0 + k * (level.0 - s.0), s.1 + k * (level.1 - s.1))
            }
            Some(s) => s,
        };
        self.slope = Some(slope);

        // The body: capped at 3°, and at twice the prediction plus 1° (D9).
        let one = 1f64.to_radians();
        let cap = |x: f64, pred: f64| {
            let most = self.settings.cap.min(2.0 * pred.abs() + one);
            (x.clamp(-most, most), x.abs() > most)
        };
        let (body_roll, cut_r) = cap(level.0 - slope.0, predicted.roll);
        let (body_pitch, cut_p) = cap(level.1 - slope.1, predicted.pitch);
        let frame = Frame {
            stamp: s.stamp - self.settings.springs.imu_lag,
            body: Sway {
                roll: body_roll,
                pitch: body_pitch,
                heave: predicted.heave,
            },
            mast: Sway {
                roll: lidar_mast.roll,
                pitch: lidar_mast.pitch,
                heave: 0.0,
            },
        };
        self.history.push(frame);
        self.status = Status {
            state: if fresh_odom {
                State::Level
            } else {
                State::Stale
            },
            body: frame.body,
            tilt: (roll, pitch),
            predicted: Sway {
                roll: predicted.roll,
                pitch: predicted.pitch,
                heave: predicted.heave,
            },
            slope,
            capped: cut_r || cut_p,
            ..self.status
        };

        self.record_step(
            s.stamp,
            a,
            level.1 - slope.1,
            predicted.pitch + imu_mast.pitch,
        );
        let still = fresh_odom && v.abs() < STILL_SPEED && r.abs() < STILL_TURN;
        self.selfcheck.add(s.stamp, still, values)
    }

    fn record_step(&mut self, stamp: f64, accel: f64, measured: f64, predicted: f64) {
        match &mut self.step {
            None if accel < -STEP_PUSH => {
                self.step = Some((stamp - STEP_BEFORE, StepRecord::default()));
            }
            Some((start, rec)) => {
                let t = stamp - *start;
                if rec.t.last().is_none_or(|last| t - last >= 0.05) {
                    rec.t.push(t);
                    rec.measured.push(measured);
                    rec.predicted.push(predicted);
                }
                if t >= STEP_LONG {
                    self.last_step = self.step.take().map(|(_, r)| r);
                }
            }
            None => {}
        }
    }

    /// The frames to publish `now` (s): the newest while fresh; stale, the last one eased
    /// to level over `ease` s and stamped `now`; level before the first IMU value.
    #[must_use]
    pub fn frame(&self, now: f64) -> (Frame, State) {
        let Some(newest) = self.history.newest() else {
            return (
                Frame {
                    stamp: now,
                    ..Frame::default()
                },
                State::Waiting,
            );
        };
        let quiet_imu = self
            .last_new
            .is_none_or(|t| now - t > self.settings.stale_imu);
        let quiet_odom = !self.push.seen || now - self.push.stamp > self.settings.stale_odom;
        if !quiet_imu && !quiet_odom {
            return (*newest, State::Level);
        }
        let since = self
            .last_new
            .map_or(0.0, |t| (now - t - self.settings.stale_imu).max(0.0));
        let since = if quiet_imu {
            since
        } else {
            (now - self.push.stamp - self.settings.stale_odom).max(0.0)
        };
        let k = (1.0 - since / self.settings.ease).clamp(0.0, 1.0);
        (
            Frame {
                stamp: now,
                body: newest.body.scaled(k),
                mast: newest.mast.scaled(k),
            },
            State::Stale,
        )
    }

    /// The newest frame, as made from the newest IMU value.
    #[must_use]
    pub fn newest_frame(&self) -> Option<Frame> {
        self.history.newest().copied()
    }

    /// The frame at a reading's own stamp (interpolated).
    #[must_use]
    pub fn frame_at(&self, stamp: f64) -> Option<Frame> {
        self.history.at(stamp)
    }

    /// What the status says, `now`.
    #[must_use]
    pub fn status(&self, now: f64) -> Status {
        Status {
            state: self.frame(now).1,
            ..self.status.clone()
        }
    }

    /// The self-check: s stood in the open window, and the last window's verdict.
    #[must_use]
    pub fn selfcheck(&self) -> (f64, Option<&Verdict>) {
        (self.selfcheck.still_for(), self.selfcheck.last.as_ref())
    }

    /// The status's values, key and text, for `diagnostic_msgs/DiagnosticStatus`
    /// (the design's status table), and its level (0 OK, 1 WARN) and message.
    #[must_use]
    pub fn status_values(&self, now: f64) -> (u8, String, Vec<(String, String)>) {
        let s = self.status(now);
        let (still, verdict) = self.selfcheck();
        let num = |v: f64| format!("{v:.5}");
        let join = |v: &[f64]| {
            v.iter()
                .map(|x| format!("{x:.5}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let mut out: Vec<(String, String)> = vec![
            ("state".into(), s.state.as_str().into()),
            ("roll".into(), num(s.body.roll)),
            ("pitch".into(), num(s.body.pitch)),
            ("tilt_roll".into(), num(s.tilt.0)),
            ("tilt_pitch".into(), num(s.tilt.1)),
            ("pred_roll".into(), num(s.predicted.roll)),
            ("pred_pitch".into(), num(s.predicted.pitch)),
            ("slope_roll".into(), num(s.slope.0)),
            ("slope_pitch".into(), num(s.slope.1)),
            ("yaw".into(), num(s.yaw)),
            ("yaw_rate".into(), num(s.yaw_rate)),
            ("gyro_z".into(), num(s.gyro_z)),
            ("capped".into(), s.capped.to_string()),
            ("still_s".into(), format!("{still:.1}")),
        ];
        if let Some(step) = &self.last_step {
            out.push(("step_t".into(), join(&step.t)));
            out.push(("step_pitch".into(), join(&step.measured)));
            out.push(("step_pred".into(), join(&step.predicted)));
        }
        let mut level = 0;
        let mut message = match s.state {
            State::Level => "level".to_string(),
            State::Waiting => "waiting for the IMU".to_string(),
            State::Stale => "stale: easing to level".to_string(),
        };
        if s.state == State::Stale {
            level = 1;
        }
        if let Some(v) = verdict {
            out.push((
                "selfcheck".into(),
                if v.warnings.is_empty() {
                    "OK".into()
                } else {
                    "WARN".into()
                },
            ));
            out.push(("line_10hz".into(), num(v.line)));
            out.push(("offset_x".into(), num(v.offset[0])));
            out.push(("offset_y".into(), num(v.offset[1])));
            for (i, axis) in ["gx", "gy", "gz", "ax", "ay", "az"].iter().enumerate() {
                out.push((format!("spread_{axis}"), format!("{:.3e}", v.spread[i])));
            }
            if let Some(c) = v.allan.first() {
                out.push(("allan_tau".into(), join(&c.taus)));
            }
            for (c, axis) in v.allan.iter().zip(["gx", "gy", "ax", "ay"]) {
                out.push((
                    format!("allan_{axis}"),
                    c.devs
                        .iter()
                        .map(|d| format!("{d:.3e}"))
                        .collect::<Vec<_>>()
                        .join(" "),
                ));
            }
            if !v.warnings.is_empty() {
                level = 1;
                message = format!(
                    "the IMU's self-check: {}",
                    v.warnings
                        .iter()
                        .map(ToString::to_string)
                        .collect::<Vec<_>>()
                        .join("; ")
                );
            }
        }
        (level, message, out)
    }
}
