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
/// s: how long the IMU's force is kept for the odometry's late steps to be matched.
const LONGEST_WAIT: f64 = 1.0;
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

/// One wheel speed reading (`/vehicle/odom`): what the wheels measured, before any filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelSample {
    /// s.
    pub stamp: f64,
    /// m/s, forward.
    pub speed: f64,
}

/// Which stream the push's speed comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SpeedSource {
    /// The EKF's odometry: only while the wheels are silent.
    Odometry,
    /// The wheels' own speed.
    Wheels,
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

/// One odometry step's push, raw: what the speed and the turn did between two
/// odometry messages, and when that was on the IMU's clock (the odometry's lag taken off,
/// the IMU's own put on).
#[derive(Debug, Clone, Copy, PartialEq)]
struct OdomStep {
    /// s, the IMU's stamps.
    from: f64,
    to: f64,
    /// m/s², Δv/Δt.
    accel: f64,
    /// m/s² and 1/s²: v r and r², their means over the step.
    lateral: f64,
    spin: f64,
    /// rad/s², Δr/Δt.
    yaw_accel: f64,
}

/// One IMU value kept: its stamp, its force less the body's own turning (`base_link`'s
/// axes), and the filters' roll and pitch then.
type Felt = (f64, [f64; 3], (f64, f64));

/// The mean of the kept values over `[from, to]` (each line drawn between neighbours):
/// the force and the angles. None if no kept value spans any of it.
fn mean_between(kept: &VecDeque<Felt>, from: f64, to: f64) -> Option<([f64; 3], (f64, f64))> {
    let value = |&(_, f, (r, p)): &Felt| [f[0], f[1], f[2], r, p];
    let mut sum = [0.0; 5];
    let mut span = 0.0;
    for (a, b) in kept.iter().zip(kept.iter().skip(1)) {
        let (lo, hi) = (a.0.max(from), b.0.min(to));
        if hi <= lo || b.0 <= a.0 {
            continue;
        }
        let (va, vb) = (value(a), value(b));
        let at = |t: f64, i: usize| va[i] + (vb[i] - va[i]) * (t - a.0) / (b.0 - a.0);
        for (i, total) in sum.iter_mut().enumerate() {
            *total += 0.5 * (at(lo, i) + at(hi, i)) * (hi - lo);
        }
        span += hi - lo;
    }
    (span > 0.0).then(|| {
        let m = sum.map(|x| x / span);
        ([m[0], m[1], m[2]], (m[3], m[4]))
    })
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
    /// Which stream the push's speed came from last.
    push_from: Option<SpeedSource>,
    /// The newest wheel speed's stamp (s).
    wheels_at: Option<f64>,
    /// rad/s: the EKF's newest turn, for the wheels' steps.
    yaw_rate: f64,
    last_values: Option<[f64; 6]>,
    last_new: Option<f64>,
    last_rates: [f64; 3],
    turn_accel: [f64; 3],
    /// The specific force less the push (`base_link`'s axes), and the filters' roll and
    /// pitch of the same time, low-passed (SMOOTH) alike (D5).
    felt: Option<([f64; 3], (f64, f64))>,
    /// The IMU's values kept, `LONGEST_WAIT` s.
    kept: VecDeque<Felt>,
    /// The newest odometry step not yet matched with the IMU's force.
    odom_step: Option<OdomStep>,
    /// The newest match: the mean force over an odometry step less its push, and the
    /// angles' means; held till the next.
    matched: Option<([f64; 3], (f64, f64))>,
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
            push_from: None,
            wheels_at: None,
            yaw_rate: 0.0,
            last_values: None,
            last_new: None,
            last_rates: [0.0; 3],
            turn_accel: [0.0; 3],
            felt: None,
            kept: VecDeque::new(),
            odom_step: None,
            matched: None,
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

    /// The odometry (the EKF's): its turn and yaw; its speed only while the wheels are
    /// silent (`stale_odom`).
    ///
    /// The EKF's speed is a filter's, not a measurement: with its control term
    /// (robot_localization's, TODO 207) it runs ahead of the wheels as soon as the car is
    /// told to stop (22 Dec: 0.12 m/s below them through a hard stop, about 0.05 s early,
    /// where `odom_lag` says 0.08 s late), and the push taken out of the accelerometer then
    /// reads as tilt.
    pub fn on_odom(&mut self, o: OdomSample) {
        self.status.yaw = o.yaw;
        self.status.yaw_rate = o.yaw_rate;
        if o.yaw_rate.is_finite() {
            self.yaw_rate = o.yaw_rate;
        }
        let wheels_fresh = self
            .wheels_at
            .is_some_and(|t| o.stamp - t <= self.settings.stale_odom);
        if !wheels_fresh {
            let lag = self.settings.odom_lag;
            self.push_step(SpeedSource::Odometry, o.stamp, o.speed, o.yaw_rate, lag);
            self.push.yaw = o.yaw;
        }
    }

    /// The wheels' speed (`/vehicle/odom`): the push's speed whenever it comes, with the
    /// EKF's newest turn.
    pub fn on_wheels(&mut self, w: WheelSample) {
        if !w.stamp.is_finite() || !w.speed.is_finite() {
            return;
        }
        self.wheels_at = Some(self.wheels_at.map_or(w.stamp, |t| t.max(w.stamp)));
        let lag = self.settings.wheels_lag;
        self.push_step(SpeedSource::Wheels, w.stamp, w.speed, self.yaw_rate, lag);
    }

    /// One speed and turn, `lag` s late against its stamp: the acceleration and jerk from
    /// the last (from the same source: a change of source starts afresh).
    fn push_step(&mut self, from: SpeedSource, stamp: f64, speed: f64, yaw_rate: f64, lag: f64) {
        if self.push_from != Some(from) {
            self.push.seen = false;
            self.odom_step = None;
            self.push_from = Some(from);
        }
        let p = &mut self.push;
        if p.seen && stamp > p.stamp {
            let dt = stamp - p.stamp;
            // The step on the IMU's clock: the speed is `lag` late, the IMU's force
            // `imu_lag`.
            let shift = self.settings.springs.imu_lag - lag;
            self.odom_step = Some(OdomStep {
                from: p.stamp + shift,
                to: stamp + shift,
                accel: (speed - p.speed) / dt,
                lateral: 0.5 * (p.speed * p.yaw_rate + speed * yaw_rate),
                spin: 0.5 * (p.yaw_rate * p.yaw_rate + yaw_rate * yaw_rate),
                yaw_accel: (yaw_rate - p.yaw_rate) / dt,
            });
            let k = (dt / SMOOTH).min(1.0);
            let accel = p.accel + k * ((speed - p.speed) / dt - p.accel);
            p.jerk += k * ((accel - p.accel) / dt - p.jerk);
            p.accel = accel;
            p.yaw_accel += k * ((yaw_rate - p.yaw_rate) / dt - p.yaw_accel);
            p.lateral += k * (speed * yaw_rate - p.lateral);
            p.spin += k * (yaw_rate * yaw_rate - p.spin);
        } else if !p.seen {
            p.lateral = speed * yaw_rate;
            p.spin = yaw_rate * yaw_rate;
        }
        if !p.seen || stamp >= p.stamp {
            p.stamp = stamp;
            p.speed = speed;
            p.yaw_rate = yaw_rate;
            p.seen = true;
        }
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
        // the body's own turning from the gyro. Each odometry step's push (Δv/Δt, v·r) is
        // what the car did over that step, `odom_lag` s late: it is set against the IMU's
        // mean force over that same span, and gravity's angle against the filters' mean
        // angle then; both low-passed alike (SMOOTH). Unmatched, a stop's start reads as
        // tilt: the force held back `odom_lag` alone, at the IMU's rate, against Δv/Δt
        // that stands for the middle of the odometry's step, low-passed at the odometry's
        // rate and held till the next, left the push about 0.02 s late (19 Dec: 0.07 m/s²
        // short as the brake built; the peak 11 % high on average over nine noise seeds).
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
        let (roll, pitch) = match (&mut self.roll, &mut self.pitch) {
            (Some(roll), Some(pitch)) if dt > 0.0 => {
                let (phi, theta) = (roll.angle, pitch.angle);
                let phi_dot = w[0] + (w[1] * phi.sin() + r * phi.cos()) * theta.tan();
                let theta_dot = w[1] * phi.cos() - r * phi.sin();
                roll.predict(phi_dot, dt, &noise);
                pitch.predict(theta_dot, dt, &noise);
                self.kept
                    .push_back((s.stamp, felt_now, (roll.angle, pitch.angle)));
                while self
                    .kept
                    .front()
                    .is_some_and(|k| k.0 < s.stamp - LONGEST_WAIT)
                {
                    self.kept.pop_front();
                }
                // The newest odometry step, once the IMU has passed its end: its push
                // against the mean force over it. No fresh odometry: no push, the force now.
                let raw = if fresh_odom {
                    if let Some(step) = self.odom_step.filter(|step| step.to <= s.stamp) {
                        if let Some((force, angles)) = mean_between(&self.kept, step.from, step.to)
                        {
                            self.matched = Some((
                                [
                                    force[0] - (step.accel - step.spin * xi),
                                    force[1] - (step.lateral + step.yaw_accel * xi),
                                    force[2],
                                ],
                                angles,
                            ));
                        }
                        self.odom_step = None;
                    }
                    self.matched
                } else {
                    self.odom_step = None;
                    self.matched = None;
                    Some((felt_now, (roll.angle, pitch.angle)))
                };
                if let Some((force, angles)) = raw {
                    let k = (dt / SMOOTH).min(1.0);
                    let (felt, then) = self.felt.get_or_insert((force, angles));
                    for (lp, x) in felt.iter_mut().zip(force) {
                        *lp += k * (x - *lp);
                    }
                    then.0 += k * (angles.0 - then.0);
                    then.1 += k * (angles.1 - then.1);
                    let [fx, fy, fz] = *felt;
                    if trusted {
                        let (_, moved_roll) = roll.correct_then(fy.atan2(fz), then.0, &noise);
                        let (_, moved_pitch) =
                            pitch.correct_then((-fx).atan2(fy.hypot(fz)), then.1, &noise);
                        // A correction moves every angle still to be matched too: each was
                        // the gyro's sum, now shifted alike. Unmoved, the next match would
                        // see the same error and correct it again.
                        then.0 += moved_roll;
                        then.1 += moved_pitch;
                        for (_, _, kept) in &mut self.kept {
                            kept.0 += moved_roll;
                            kept.1 += moved_pitch;
                        }
                        if let Some((_, held)) = &mut self.matched {
                            held.0 += moved_roll;
                            held.1 += moved_pitch;
                        }
                    }
                }
                (roll.angle, pitch.angle)
            }
            (Some(roll), Some(pitch)) => {
                // A gap: the low-passes and the matching start afresh.
                self.felt = None;
                self.kept.clear();
                self.odom_step = None;
                self.matched = None;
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
