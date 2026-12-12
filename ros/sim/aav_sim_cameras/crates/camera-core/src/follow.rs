//! A camera that follows a car with a little lag (Ben, 5 Dec: "The car jumps around a lot
//! and the camera really reflects that. Maybe a little lag or spring so if it jumps around
//! the camera takes a bit of time to settle"). No engine: every chase or attached camera
//! (the views in a browser, the world sim, the developer window) puts its eye where
//! [`Follow`] says, never where the last pose says. The car is still drawn where its pose
//! says: only the camera is smoothed.
//!
//! A critically damped spring, on the position (x, y) and on the heading:
//!
//! ```text
//!   x'' = w^2 (target - x) + 2 w (target' - x')      w = 1 / TIME_CONSTANT
//! ```
//!
//! | Property | Why |
//! |---|---|
//! | critically damped | a step settles without overshoot: the camera never swings past the car |
//! | time constant 0.5 s | a pose jump at the pose's 10 Hz is cut more than 100 times; a real turn is followed within about 1.5 s (80 %); 0.4 s let localization's corrections show, 0.6 s felt late in the turns |
//! | the car's own speed fed forward (`target'`) | at a steady speed the camera keeps its place behind the car (no lag that grows with speed) |
//! | over [`SNAP_DISTANCE`] in one step: snap | a teleport (another car, a reset) moves the camera at once instead of gliding across the campus |
//!
//! [`FreeFly`]: the views' free camera, flown by the keys, the drag and the wheel.
//!
//! Each step is the spring's exact solution over `dt` (the target held through the step),
//! so a slow frame never makes it overshoot or blow up.

/// The spring's time constant, seconds (`1 / w`).
pub const TIME_CONSTANT: f64 = 0.5;
/// A target further than this from the camera's (metres) is a teleport: snap to it.
pub const SNAP_DISTANCE: f64 = 20.0;
/// A step longer than this (seconds: a hidden tab, a stall) snaps too.
pub const SNAP_AFTER: f64 = 2.0;

/// Where a followed car is: x, y (metres), heading (radians), and its speed along the
/// heading (m/s), fed forward.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Target {
    /// East, m (the map frame).
    pub x: f64,
    /// North, m.
    pub y: f64,
    /// Heading, rad from east, left positive.
    pub yaw: f64,
    /// Speed along the heading, m/s.
    pub speed: f64,
}

/// One damped value: where it is and how fast it moves.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Axis {
    at: f64,
    rate: f64,
}

impl Axis {
    /// The critically damped spring's exact step towards `target` (where it is at the
    /// step's end), which moved at `target_rate` through the step.
    fn step(&mut self, target: f64, target_rate: f64, w: f64, dt: f64) {
        // In the moving target's frame: y = at - target(start), v = rate - target_rate;
        // y(t) = (y0 + (v0 + w y0) t) e^(-wt), v(t) = (v0 - w (v0 + w y0) t) e^(-wt).
        let start = target - target_rate * dt;
        let (y, v) = (self.at - start, self.rate - target_rate);
        let e = (-w * dt).exp();
        let c = v + w * y;
        let (y1, v1) = ((y + c * dt) * e, (v - w * c * dt) * e);
        self.at = target + y1;
        self.rate = target_rate + v1;
    }
}

/// The smoothed pose a camera follows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Follow {
    x: Axis,
    y: Axis,
    yaw: Axis,
    started: bool,
    time_constant: f64,
}

impl Follow {
    /// A follow with [`TIME_CONSTANT`].
    #[must_use]
    pub fn new() -> Self {
        Self::with_time_constant(TIME_CONSTANT)
    }

    /// A follow with its own time constant (seconds); 0 follows the target exactly.
    #[must_use]
    pub fn with_time_constant(time_constant: f64) -> Self {
        Self {
            time_constant: time_constant.max(0.0),
            ..Self::default()
        }
    }

    /// Jumps to `target` (a new car, a teleport): the next steps go on from there.
    pub fn snap(&mut self, target: Target) {
        let (s, c) = target.yaw.sin_cos();
        self.x = Axis {
            at: target.x,
            rate: target.speed * c,
        };
        self.y = Axis {
            at: target.y,
            rate: target.speed * s,
        };
        self.yaw = Axis {
            at: target.yaw,
            rate: 0.0,
        };
        self.started = true;
    }

    /// One step of `dt` seconds towards `target`; returns where the camera looks from now.
    pub fn step(&mut self, target: Target, dt: f64) -> Target {
        let far = (self.x.at - target.x).hypot(self.y.at - target.y) > SNAP_DISTANCE;
        if !self.started || far || dt > SNAP_AFTER || self.time_constant <= 0.0 {
            self.snap(target);
            return self.now();
        }
        let dt = dt.max(0.0);
        let w = 1.0 / self.time_constant;
        let (s, c) = target.yaw.sin_cos();
        self.x.step(target.x, target.speed * c, w, dt);
        self.y.step(target.y, target.speed * s, w, dt);
        // The heading the short way round: the target taken within half a turn of it.
        let near_yaw = self.yaw.at + wrap(target.yaw - self.yaw.at);
        self.yaw.step(near_yaw, 0.0, w, dt);
        self.yaw.at = wrap(self.yaw.at);
        self.now()
    }

    /// Where the camera looks from now (the speed: along its heading).
    #[must_use]
    pub fn now(&self) -> Target {
        let (s, c) = self.yaw.at.sin_cos();
        Target {
            x: self.x.at,
            y: self.y.at,
            yaw: self.yaw.at,
            speed: self.x.rate * c + self.y.rate * s,
        }
    }
}

/// A free camera (Ben, 5 Dec: "the ability to attach to any vehicle or fly around"):
/// where it is (m, map frame), which way it looks, and how fast it flies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreeFly {
    /// Where the eye is: east, north, up (m).
    pub at: [f64; 3],
    /// Which way it looks: rad from east (left positive), and up from level.
    pub yaw: f64,
    /// Up from level, rad (negative: looking down).
    pub pitch: f64,
    /// Its speed, m/s (the wheel changes it).
    pub speed: f64,
}

/// What a person asks of the free camera this frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlyInput {
    /// Forward (+) or back (-), -1 to 1 (W/S, the arrows).
    pub forward: f64,
    /// Left (+) or right (-), -1 to 1 (A/D).
    pub left: f64,
    /// Up (+) or down (-), -1 to 1 (E/Q).
    pub up: f64,
    /// The drag: turn left (+) and look up (+), rad.
    pub turn: f64,
    /// Look up (+) or down (-), rad.
    pub tilt: f64,
    /// Wheel steps: faster (+) or slower (-).
    pub faster: f64,
}

impl FreeFly {
    /// The slowest and fastest it flies, m/s.
    pub const SPEEDS: (f64, f64) = (2.0, 200.0);

    /// A free camera where `follow`'s eye was: the same place and way.
    #[must_use]
    pub fn at_eye(at: [f64; 3], yaw: f64, pitch: f64) -> Self {
        Self {
            at,
            yaw: wrap(yaw),
            pitch: pitch.clamp(-1.5, 1.5),
            speed: 20.0,
        }
    }

    /// One frame of `dt` s: turned by the drag, moved along the way it looks (forward and
    /// left level, up straight up), never under the ground.
    pub fn step(&mut self, input: FlyInput, dt: f64) {
        let (lo, hi) = Self::SPEEDS;
        self.speed = (self.speed * 1.25_f64.powf(input.faster)).clamp(lo, hi);
        self.yaw = wrap(self.yaw + input.turn);
        self.pitch = (self.pitch + input.tilt).clamp(-1.5, 1.5);
        let (s, c) = self.yaw.sin_cos();
        let d = self.speed * dt.max(0.0);
        self.at[0] += (input.forward * c - input.left * s) * d;
        self.at[1] += (input.forward * s + input.left * c) * d;
        self.at[2] = (self.at[2] + input.up * d).max(0.5);
    }

    /// The point it looks at, 10 m ahead.
    #[must_use]
    pub fn looking_at(&self) -> [f64; 3] {
        let (s, c) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        [
            self.at[0] + 10.0 * c * cp,
            self.at[1] + 10.0 * s * cp,
            self.at[2] + 10.0 * sp,
        ]
    }
}

/// An angle into (-pi, pi].
#[must_use]
pub fn wrap(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let r = a.rem_euclid(t);
    if r > std::f64::consts::PI {
        r - t
    } else {
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 1.0 / 60.0;

    fn at(x: f64, y: f64, yaw: f64) -> Target {
        Target {
            x,
            y,
            yaw,
            speed: 0.0,
        }
    }

    #[test]
    fn a_step_settles_without_overshoot() {
        let mut f = Follow::new();
        f.step(at(0.0, 0.0, 0.0), DT);
        let (mut most, mut t) = (0.0_f64, 0.0);
        let mut at_one = 0.0;
        while t < 5.0 {
            let now = f.step(at(5.0, 0.0, 0.5), DT);
            most = most.max(now.x);
            t += DT;
            if (t - TIME_CONSTANT * 3.0).abs() < DT / 2.0 {
                at_one = now.x;
            }
            assert!(now.yaw <= 0.5 + 1e-9, "the heading overshot: {}", now.yaw);
        }
        assert!(most <= 5.0 + 1e-9, "overshot: {most}");
        // Critically damped: 1 - (1 + 3) e^-3 = 80 % after three time constants.
        assert!((at_one / 5.0 - 0.80).abs() < 0.02, "{at_one}");
        assert!((f.now().x - 5.0).abs() < 0.01 && (f.now().yaw - 0.5).abs() < 0.01);
    }

    #[test]
    fn a_noisy_pose_is_smoothed() {
        // A car parked at the origin whose pose jumps 0.5 m at 10 Hz (a poor fix).
        let (mut raw, mut smooth) = (Vec::new(), Vec::new());
        let mut f = Follow::new();
        let mut seed = 7_u64;
        let mut noise = || {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            ((seed >> 33) as f64 / f64::from(u32::MAX) - 0.25) * 2.0
        };
        let mut pose = at(0.0, 0.0, 0.0);
        for frame in 0..1200 {
            if frame % 6 == 0 {
                pose = at(noise(), noise(), noise() * 0.1);
            }
            raw.push(pose.x);
            smooth.push(f.step(pose, DT).x);
        }
        let spread = |v: &[f64]| {
            let v = &v[120..];
            let mean = v.iter().sum::<f64>() / v.len() as f64;
            (v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / v.len() as f64).sqrt()
        };
        assert!(
            spread(&smooth) < spread(&raw) / 4.0,
            "{} vs {}",
            spread(&smooth),
            spread(&raw)
        );
    }

    #[test]
    fn a_teleport_snaps_instead_of_gliding() {
        let mut f = Follow::new();
        f.step(at(0.0, 0.0, 0.0), DT);
        let now = f.step(at(25.0, 0.0, 1.0), DT);
        assert_eq!((now.x, now.yaw), (25.0, 1.0));
        // A small move glides.
        let now = f.step(at(30.0, 0.0, 1.0), DT);
        assert!(now.x < 26.0, "{}", now.x);
    }

    #[test]
    fn at_a_steady_speed_it_keeps_its_place() {
        // 10 m/s east: the speed fed forward, the camera stays on the car.
        let mut f = Follow::new();
        let mut x = 0.0;
        let mut now = Target::default();
        for _ in 0..600 {
            x += 10.0 * DT;
            now = f.step(
                Target {
                    x,
                    y: 0.0,
                    yaw: 0.0,
                    speed: 10.0,
                },
                DT,
            );
        }
        assert!((now.x - x).abs() < 0.05, "{} behind", x - now.x);
    }

    #[test]
    fn the_heading_turns_the_short_way() {
        let mut f = Follow::new();
        f.step(at(0.0, 0.0, 3.0), DT);
        for _ in 0..600 {
            f.step(at(0.0, 0.0, -3.0), DT);
        }
        // 3.0 to -3.0 is 0.28 rad across pi, not 6 rad back round.
        assert!((wrap(f.now().yaw + 3.0)).abs() < 0.01, "{}", f.now().yaw);
    }

    #[test]
    fn the_free_camera_flies_the_way_it_looks() {
        let mut fly = FreeFly::at_eye([0.0, 0.0, 10.0], std::f64::consts::FRAC_PI_2, -0.3);
        fly.speed = 10.0;
        let forward = FlyInput {
            forward: 1.0,
            ..FlyInput::default()
        };
        fly.step(forward, 1.0);
        // Facing north: 10 m north, level.
        assert!(fly.at[0].abs() < 1e-9 && (fly.at[1] - 10.0).abs() < 1e-9);
        assert_eq!(fly.at[2], 10.0);
        let left = FlyInput {
            left: 1.0,
            up: -5.0,
            ..FlyInput::default()
        };
        fly.step(left, 1.0);
        // Left of north is west; down, but never under the ground.
        assert!((fly.at[0] + 10.0).abs() < 1e-9);
        assert_eq!(fly.at[2], 0.5);
        fly.step(
            FlyInput {
                faster: 1.0,
                turn: 0.1,
                tilt: -9.0,
                ..FlyInput::default()
            },
            0.0,
        );
        assert!((fly.speed - 12.5).abs() < 1e-9);
        assert!((fly.yaw - (std::f64::consts::FRAC_PI_2 + 0.1)).abs() < 1e-9);
        assert_eq!(fly.pitch, -1.5);
        assert!(fly.looking_at()[2] < fly.at[2]);
    }

    #[test]
    fn a_long_stall_snaps() {
        let mut f = Follow::new();
        f.step(at(0.0, 0.0, 0.0), DT);
        let now = f.step(at(3.0, 0.0, 0.0), 5.0);
        assert_eq!(now.x, 3.0);
    }
}
