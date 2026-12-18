//! The body on springs: how the car's body pitches, rolls and heaves on its suspension,
//! and how a sensor's mast swings on the body.
//!
//! The car model moves `base_link` in the plane, on the ground. The sprung body above it
//! tilts: braking dips the nose, a turn leans the body out, a kerb lifts it. Each motion
//! is one spring-damper, `x'' + 2 ζ ω x' + ω² x = f`, with ω = 2π × `frequency`:
//!
//! | Motion | Pushed by | Steady answer |
//! |---|---|---|
//! | pitch (rad, + nose down) | `f = -(h / r²) a`, `a` the forward acceleration | `θ = -h a / (r² ω²)` |
//! | roll (rad, + left side up) | `f = (h / r²) a_y`, `a_y = v × yaw rate` | `φ = h a_y / (r² ω²)` |
//! | heave (m, + up) | `f = -a_z`, the ground's own up acceleration | 0: it only lags |
//!
//! `h` is the centre of mass's height (`vehicle.yaml`), `r` the body's radius of
//! gyration about that axis (its inertia over its mass, square-rooted). A mast's swing
//! (a mount spring) is its own spring-damper on top of the body, pushed by the body's
//! own turn and by the acceleration over the mast's `length`:
//! `δ'' + 2 ζ ω δ' + ω² δ = -θ'' - a / L` (pitch), `-φ'' + a_y / L` (roll).
//!
//! A motion with `frequency` 0 is rigid: it never moves. [`BodySpringsConfig::default`]
//! is all rigid, so the body stays flat until a file sets the springs.
//!
//! Units: m, rad, s, Hz. REP-103: x forward, y left, z up; pitch + nose down, roll + left
//! side up (`vehicle.yaml`'s `rpy`).
//!
//! ```
//! use car_model::springs::{BodySprings, BodySpringsConfig, Mode, Ride};
//!
//! let cfg = BodySpringsConfig {
//!     pitch: Mode { frequency: 2.0, damping: 0.4, gyration: 0.6 },
//!     cg_height: 0.55,
//!     ..BodySpringsConfig::default()
//! };
//! let mut body = BodySprings::new(cfg);
//! for _ in 0..3000 {
//!     body.step(Ride { accel: -3.0, ..Ride::default() }, 0.001);
//! }
//! assert!(body.body().pitch > 0.0); // braking: the nose dips
//! ```

use serde::Deserialize;

use crate::ConfigError;

/// One motion's spring and damper.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Default)]
#[serde(default, deny_unknown_fields)]
pub struct Mode {
    /// Hz: its natural frequency, undamped. 0: rigid, it never moves.
    pub frequency: f64,
    /// Its damping ratio ζ: 1 settles without overshoot, below 1 swings past.
    pub damping: f64,
    /// m: the body's radius of gyration about this axis (pitch and roll; heave has none).
    pub gyration: f64,
}

impl Mode {
    /// rad/s: ω = 2π × frequency.
    #[must_use]
    pub fn omega(&self) -> f64 {
        std::f64::consts::TAU * self.frequency
    }

    /// Whether it moves at all.
    #[must_use]
    pub fn is_rigid(&self) -> bool {
        !(self.frequency > 0.0 && self.frequency.is_finite())
    }
}

/// A sensor's mast: its own spring-damper on top of the body.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MountSpring {
    /// The mount's link in `vehicle.yaml`'s `sensors:` (`lidar_link`).
    pub link: String,
    /// Hz: the mast's own frequency. 0: rigid.
    pub frequency: f64,
    /// Its damping ratio.
    pub damping: f64,
    /// m: from the mast's foot to the sensor; it swings about its foot.
    pub length: f64,
}

impl MountSpring {
    fn mode(&self) -> Mode {
        Mode {
            frequency: if self.length > 0.0 {
                self.frequency
            } else {
                0.0
            },
            damping: self.damping,
            gyration: 0.0,
        }
    }
}

/// `vehicle.yaml`'s `body_springs:`, with the centre of mass from its `vehicle:` section.
/// The default is rigid: a flat body, as before the springs.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct BodySpringsConfig {
    /// Nose up and down.
    pub pitch: Mode,
    /// Side to side.
    pub roll: Mode,
    /// Up and down (its `gyration` unused).
    pub heave: Mode,
    /// m: the centre of mass above the ground (`vehicle: centre_of_mass: height`).
    pub cg_height: f64,
    /// m: the centre of mass ahead of the rear axle (`centre_of_mass: x`): the body
    /// pitches and rolls about it.
    pub cg_x: f64,
    /// The masts.
    pub mounts: Vec<MountSpring>,
}

#[derive(Deserialize)]
struct SpringsFile {
    vehicle: SpringsVehicle,
    #[serde(default)]
    body_springs: Option<SpringsSection>,
}

#[derive(Deserialize)]
struct SpringsVehicle {
    #[serde(default)]
    centre_of_mass: Option<CentreOfMass>,
}

#[derive(Deserialize)]
struct CentreOfMass {
    x: f64,
    height: f64,
}

#[derive(Deserialize, Default)]
#[serde(default, deny_unknown_fields)]
struct SpringsSection {
    pitch: Mode,
    roll: Mode,
    heave: Mode,
    mounts: std::collections::BTreeMap<String, MountNumbers>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MountNumbers {
    frequency: f64,
    damping: f64,
    length: f64,
}

impl BodySpringsConfig {
    /// Read it from a `vehicle.yaml` file. No `body_springs:` section: rigid.
    ///
    /// # Errors
    ///
    /// [`ConfigError::Read`] if the file can't be read; [`ConfigError::Yaml`] if it
    /// isn't the YAML expected.
    pub fn from_vehicle_yaml(path: impl AsRef<std::path::Path>) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path).map_err(ConfigError::Read)?;
        Self::from_vehicle_yaml_str(&text)
    }

    /// Read it from the text of a `vehicle.yaml`.
    ///
    /// # Errors
    ///
    /// [`ConfigError::Yaml`] if it isn't the YAML expected.
    pub fn from_vehicle_yaml_str(text: &str) -> Result<Self, ConfigError> {
        let file: SpringsFile = serde_saphyr::from_str(text).map_err(ConfigError::Yaml)?;
        let section = file.body_springs.unwrap_or_default();
        let (cg_x, cg_height) = file
            .vehicle
            .centre_of_mass
            .map_or((0.0, 0.0), |c| (c.x, c.height));
        Ok(BodySpringsConfig {
            pitch: section.pitch,
            roll: section.roll,
            heave: section.heave,
            cg_height,
            cg_x,
            mounts: section
                .mounts
                .into_iter()
                .map(|(link, m)| MountSpring {
                    link,
                    frequency: m.frequency,
                    damping: m.damping,
                    length: m.length,
                })
                .collect(),
        })
    }

    /// Whether nothing moves: every motion and every mast rigid.
    #[must_use]
    pub fn is_rigid(&self) -> bool {
        self.pitch.is_rigid()
            && self.roll.is_rigid()
            && self.heave.is_rigid()
            && self.mounts.iter().all(|m| m.mode().is_rigid())
    }

    /// rad, + nose down: the pitch the body settles at under a steady forward `accel`
    /// (m/s²). 0 when rigid.
    #[must_use]
    pub fn steady_pitch(&self, accel: f64) -> f64 {
        -self.lean(&self.pitch) * accel
    }

    /// rad, + left side up: the roll the body settles at under a steady sideways
    /// acceleration `lateral` (m/s², + left: a left turn leans the body out, right). 0
    /// when rigid.
    #[must_use]
    pub fn steady_roll(&self, lateral: f64) -> f64 {
        self.lean(&self.roll) * lateral
    }

    /// rad per m/s²: `h / (r² ω²)`.
    fn lean(&self, mode: &Mode) -> f64 {
        let w = mode.omega();
        if mode.is_rigid() || mode.gyration <= 0.0 {
            0.0
        } else {
            self.cg_height / (mode.gyration * mode.gyration * w * w)
        }
    }

    /// 1/m: the push per m/s², `h / r²` (0 when rigid or with no gyration).
    fn push(&self, mode: &Mode) -> f64 {
        if mode.is_rigid() || mode.gyration <= 0.0 {
            0.0
        } else {
            self.cg_height / (mode.gyration * mode.gyration)
        }
    }
}

/// What pushes the body this step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Ride {
    /// m/s², + forward: the car's forward acceleration.
    pub accel: f64,
    /// m/s², + left: the turn's pull, speed × yaw rate.
    pub lateral: f64,
    /// m/s², + up: how the ground under the car speeds up and down (a kerb, a bump).
    pub vertical: f64,
}

/// How far the body (or a mast) has moved off its rest.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Sway {
    /// rad, + left side up.
    pub roll: f64,
    /// rad, + nose down.
    pub pitch: f64,
    /// m, + up (a mast: always 0).
    pub heave: f64,
}

/// One spring-damper's state.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Oscillator {
    /// Its displacement (rad or m).
    pub x: f64,
    /// Its rate (rad/s or m/s).
    pub rate: f64,
    /// Its acceleration, the last step's (rad/s² or m/s²).
    pub accel: f64,
}

/// The longest sub-step, as a share of the period over 2π: ω h ≤ this keeps the
/// semi-implicit Euler step close to the exact answer.
const MOST_PHASE_STEP: f64 = 0.02;

impl Oscillator {
    /// Advance `dt` s under `force` (per unit, the right-hand side `f`). Rigid: stays 0.
    pub fn step(&mut self, mode: &Mode, force: f64, dt: f64) {
        if mode.is_rigid() || dt <= 0.0 {
            *self = Oscillator::default();
            return;
        }
        let w = mode.omega();
        let parts = (w * dt / MOST_PHASE_STEP).ceil().max(1.0);
        let h = dt / parts;
        // At most a few hundred sub-steps: `parts` is a small whole number.
        for _ in 0..parts as u32 {
            self.accel = force - 2.0 * mode.damping * w * self.rate - w * w * self.x;
            self.rate += self.accel * h;
            self.x += self.rate * h;
        }
    }
}

/// The body on its springs, and each mast on the body.
#[derive(Debug, Clone, PartialEq)]
pub struct BodySprings {
    config: BodySpringsConfig,
    pitch: Oscillator,
    roll: Oscillator,
    heave: Oscillator,
    /// Each mast's pitch and roll, in `config.mounts`' order.
    masts: Vec<(Oscillator, Oscillator)>,
}

impl BodySprings {
    /// At rest.
    #[must_use]
    pub fn new(config: BodySpringsConfig) -> Self {
        let masts = vec![(Oscillator::default(), Oscillator::default()); config.mounts.len()];
        BodySprings {
            config,
            pitch: Oscillator::default(),
            roll: Oscillator::default(),
            heave: Oscillator::default(),
            masts,
        }
    }

    /// Its numbers.
    #[must_use]
    pub fn config(&self) -> &BodySpringsConfig {
        &self.config
    }

    /// One step of `dt` s under `ride`.
    pub fn step(&mut self, ride: Ride, dt: f64) {
        let c = &self.config;
        self.pitch
            .step(&c.pitch, -c.push(&c.pitch) * ride.accel, dt);
        self.roll.step(&c.roll, c.push(&c.roll) * ride.lateral, dt);
        self.heave.step(&c.heave, -ride.vertical, dt);
        for (mount, (pitch, roll)) in c.mounts.iter().zip(self.masts.iter_mut()) {
            let mode = mount.mode();
            if mode.is_rigid() {
                continue;
            }
            let on = 1.0 / mount.length;
            pitch.step(&mode, -self.pitch.accel - ride.accel * on, dt);
            roll.step(&mode, -self.roll.accel + ride.lateral * on, dt);
        }
    }

    /// The body's sway now.
    #[must_use]
    pub fn body(&self) -> Sway {
        Sway {
            roll: self.roll.x,
            pitch: self.pitch.x,
            heave: self.heave.x,
        }
    }

    /// The body's pitch, roll and heave springs, as they are (rates too).
    #[must_use]
    pub fn oscillators(&self) -> [Oscillator; 3] {
        [self.pitch, self.roll, self.heave]
    }

    /// A mast's own swing over the body (its heave 0), about its foot `length` m below
    /// the sensor; None for a link with no mast spring.
    #[must_use]
    pub fn mount(&self, link: &str) -> Option<(Sway, f64)> {
        self.config
            .mounts
            .iter()
            .zip(&self.masts)
            .find(|(m, _)| m.link == link)
            .map(|(m, (pitch, roll))| {
                (
                    Sway {
                        roll: roll.x,
                        pitch: pitch.x,
                        heave: 0.0,
                    },
                    m.length,
                )
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pitchy() -> BodySpringsConfig {
        BodySpringsConfig {
            pitch: Mode {
                frequency: 2.0,
                damping: 0.4,
                gyration: 0.6,
            },
            roll: Mode {
                frequency: 2.5,
                damping: 0.3,
                gyration: 0.4,
            },
            heave: Mode {
                frequency: 2.0,
                damping: 0.4,
                gyration: 0.0,
            },
            cg_height: 0.55,
            cg_x: 0.7,
            mounts: vec![MountSpring {
                link: "lidar_link".into(),
                frequency: 6.0,
                damping: 0.1,
                length: 0.5,
            }],
        }
    }

    fn run(body: &mut BodySprings, ride: Ride, seconds: f64) -> Vec<Sway> {
        (0..(seconds / 0.001).round() as usize)
            .map(|_| {
                body.step(ride, 0.001);
                body.body()
            })
            .collect()
    }

    #[test]
    fn rigid_is_flat_whatever_the_ride() {
        let mut body = BodySprings::new(BodySpringsConfig {
            cg_height: 0.55,
            ..BodySpringsConfig::default()
        });
        assert!(body.config().is_rigid());
        let trace = run(
            &mut body,
            Ride {
                accel: -3.0,
                lateral: 2.0,
                vertical: 5.0,
            },
            2.0,
        );
        assert!(trace.iter().all(|s| *s == Sway::default()));
        assert_eq!(body.mount("lidar_link"), None);
    }

    #[test]
    fn braking_dips_the_nose_and_settles_at_its_steady_pitch() {
        let cfg = pitchy();
        let want = cfg.steady_pitch(-3.0);
        assert!(want > 0.0);
        let mut body = BodySprings::new(cfg);
        let trace = run(
            &mut body,
            Ride {
                accel: -3.0,
                ..Ride::default()
            },
            5.0,
        );
        let last = trace.last().map_or(0.0, |s| s.pitch);
        assert!(
            (last - want).abs() < 1e-4 * want.max(1.0),
            "{last} vs {want}"
        );
        // ζ 0.4: the first peak overshoots by exp(-ζπ/√(1-ζ²)), about 25 %.
        let peak = trace.iter().map(|s| s.pitch).fold(f64::MIN, f64::max);
        let zeta: f64 = 0.4;
        let over = (-zeta * std::f64::consts::PI / (1.0 - zeta * zeta).sqrt()).exp();
        assert!(
            ((peak - want) / want - over).abs() < 0.01,
            "overshoot {} vs {over}",
            (peak - want) / want
        );
    }

    #[test]
    fn a_steady_left_turn_rolls_out_to_the_right() {
        let cfg = pitchy();
        let lateral = 2.0; // 2 m/s at 1 rad/s, turning left
        let want = cfg.steady_roll(lateral);
        // h a / (r² ω²) = 0.55 × 2 / (0.16 × (5π)²)
        let by_hand = 0.55 * 2.0 / (0.16 * (5.0 * std::f64::consts::PI).powi(2));
        assert!((want - by_hand).abs() < 1e-12);
        let mut body = BodySprings::new(cfg);
        let trace = run(
            &mut body,
            Ride {
                lateral,
                ..Ride::default()
            },
            5.0,
        );
        let last = trace.last().map_or(0.0, |s| s.roll);
        // + roll is left side up: the body leans out of a left turn.
        assert!(last > 0.0 && (last - want).abs() < 1e-4, "{last} vs {want}");
    }

    #[test]
    fn heave_only_lags_the_ground() {
        let mut body = BodySprings::new(pitchy());
        let up = run(
            &mut body,
            Ride {
                vertical: 2.0,
                ..Ride::default()
            },
            0.1,
        );
        assert!(up.last().map_or(0.0, |s| s.heave) < 0.0);
        let rest = run(&mut body, Ride::default(), 5.0);
        assert!(rest.last().map_or(1.0, |s| s.heave).abs() < 1e-4);
    }

    #[test]
    fn a_mast_swings_under_braking() {
        let mut body = BodySprings::new(pitchy());
        let mast: Vec<f64> = (0..3000)
            .map(|_| {
                body.step(
                    Ride {
                        accel: -3.0,
                        ..Ride::default()
                    },
                    0.001,
                );
                body.mount("lidar_link").map_or(0.0, |(s, _)| s.pitch)
            })
            .collect();
        // Its steady swing: the braking over its length, a / (L ω²), forward.
        let w = std::f64::consts::TAU * 6.0;
        let want = 3.0 / (0.5 * w * w);
        let last = mast.last().copied().unwrap_or(0.0);
        assert!((last - want).abs() < 1e-4, "{last} vs {want}");
        // It swings: it crosses its rest again and again (ζ 0.1).
        let crossings = mast
            .windows(2)
            .filter(|p| (p[0] - want).signum() != (p[1] - want).signum())
            .count();
        assert!(crossings >= 3, "{crossings}");
        assert_eq!(body.mount("camera_rear_link"), None);
    }

    #[test]
    fn a_mast_lags_behind_the_body() {
        // A long mast: the braking's own push on it is small, the body's turn leads.
        let mut cfg = pitchy();
        cfg.mounts[0].length = 50.0;
        cfg.mounts[0].frequency = 3.0;
        cfg.mounts[0].damping = 0.3;
        let mut body = BodySprings::new(cfg);
        let half = body.config().steady_pitch(-3.0) / 2.0;
        let (mut body_at, mut mast_at) = (None, None);
        for i in 0..3000 {
            body.step(
                Ride {
                    accel: -3.0,
                    ..Ride::default()
                },
                0.001,
            );
            let b = body.body().pitch;
            let m = b + body.mount("lidar_link").map_or(0.0, |(s, _)| s.pitch);
            if i == 50 {
                // Early on the mast is behind: its own swing is backwards.
                assert!(m < b, "mast {m} body {b}");
            }
            body_at = body_at.or((b >= half).then_some(i));
            mast_at = mast_at.or((m >= half).then_some(i));
        }
        let (b, m) = (body_at.unwrap_or(0), mast_at.unwrap_or(0));
        assert!(
            m > b,
            "the mast reached half the tilt at step {m}, the body at {b}"
        );
    }

    #[test]
    fn reads_the_section_and_the_centre_of_mass() {
        let text = "vehicle:\n  centre_of_mass: {x: 0.7, height: 0.55}\n\
            body_springs:\n  pitch: {frequency: 2.0, damping: 0.4, gyration: 0.6}\n  \
            mounts:\n    lidar_link: {frequency: 6.0, damping: 0.1, length: 0.5}\n";
        let cfg = BodySpringsConfig::from_vehicle_yaml_str(text).unwrap();
        assert_eq!(cfg.cg_height, 0.55);
        assert_eq!(cfg.cg_x, 0.7);
        assert_eq!(cfg.pitch.frequency, 2.0);
        assert!(cfg.roll.is_rigid());
        assert_eq!(cfg.mounts[0].link, "lidar_link");
        let none = BodySpringsConfig::from_vehicle_yaml_str("vehicle: {}\n").unwrap();
        assert!(none.is_rigid());
        assert!(BodySpringsConfig::from_vehicle_yaml_str(
            "vehicle: {}\nbody_springs: {pitch: {bounce: 1}}\n"
        )
        .is_err());
    }

    #[test]
    fn reads_the_real_vehicle_yaml() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../config/vehicle.yaml");
        let cfg = BodySpringsConfig::from_vehicle_yaml(path).unwrap();
        assert_eq!(cfg.cg_height, 0.55);
        assert!(!cfg.is_rigid());
    }
}
