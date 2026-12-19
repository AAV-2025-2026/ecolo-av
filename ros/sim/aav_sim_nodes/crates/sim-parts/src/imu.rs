//! The IMU in Ravensim: its covariances, and the car's own acceleration from the odometry.
//!
//! Since 18 Nov (S3) Ravensim's own IMU reads everything a real one feels, and `sim_imu`
//! passes it on (`accel_from simulator`, the default). The old way stays as `accel_from
//! odometry`: forward and sideways worked out from the odometry,
//!
//! ```text
//!     forward = dv/dt - x r^2        left = v r + x dr/dt
//! ```
//!
//! v the speed, r the yaw rate, x how far the IMU sits ahead of the rear axle. Don't pair
//! it with noisy wheels: dv/dt of a noisy speed at 50 Hz is far noisier.
//!
//! The covariances: today's (`gyro_stddev²`, `accel_stddev²`), or a sensor model file's
//! (`aav_description` `config/sensors/<name>.yaml`, under `sensor_noise:=measured`): a
//! reading's variance at the IMU's rate (white² × rate + the start bias² + the
//! Gauss-Markov sigma²), as `sensor_models.py`'s `imu_variances`.

use std::fmt;
use std::path::{Path, PathBuf};
use std::str::FromStr;

use serde::Deserialize;

/// The most any model number may be (sim-core's `MOST_IMU_NOISE`): more is a typo.
pub const MOST_IMU_NOISE: f64 = 10.0;

/// Where `sim_imu`'s forward and sideways acceleration comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelFrom {
    /// Ravensim's own reading (the default since 18 Nov).
    Simulator,
    /// Worked out from the odometry (the way before).
    Odometry,
}

impl FromStr for AccelFrom {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "simulator" => Ok(AccelFrom::Simulator),
            "odometry" => Ok(AccelFrom::Odometry),
            _ => Err(format!(
                "accel_from:='{s}': one of ('simulator', 'odometry')"
            )),
        }
    }
}

/// (forward, left) acceleration (m/s²) at a point `x` m ahead of the rear axle.
#[must_use]
pub fn body_acceleration(
    accel: f64,
    speed: f64,
    yaw_rate: f64,
    yaw_accel: f64,
    x: f64,
) -> (f64, f64) {
    (
        accel - x * yaw_rate * yaw_rate,
        speed * yaw_rate + x * yaw_accel,
    )
}

/// The car's speed and acceleration from Ravensim's odometry: dv/dt between messages.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Speedometer {
    /// m/s.
    pub speed: f64,
    /// m/s².
    pub accel: f64,
    stamp: Option<f64>,
}

impl Speedometer {
    /// Whether a message has come: before it, Ravensim's own reading stands.
    #[must_use]
    pub fn ready(&self) -> bool {
        self.stamp.is_some()
    }

    /// Take one odometry message: its forward speed (m/s) and stamp (s).
    pub fn update(&mut self, speed: f64, stamp: f64) {
        if let Some(before) = self.stamp {
            let dt = stamp - before;
            if dt > 0.0 {
                self.accel = (speed - self.speed) / dt;
            } else if dt < 0.0 {
                self.accel = 0.0; // the clock went back: the world was reset
            }
        }
        self.speed = speed;
        self.stamp = Some(stamp);
    }
}

/// Why a sensor model file couldn't be used.
#[derive(Debug)]
pub enum ModelError {
    /// The file couldn't be read.
    Read(PathBuf, std::io::Error),
    /// Its YAML (or `model_noise`'s) isn't an IMU model.
    Yaml(String, String),
    /// A number is out of range, or the kind isn't imu.
    Bad(String),
}

impl fmt::Display for ModelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ModelError::Read(path, e) => write!(f, "sensor model {}: {e}", path.display()),
            ModelError::Yaml(what, e) => write!(f, "{what}: {e}"),
            ModelError::Bad(why) => f.write_str(why),
        }
    }
}

impl std::error::Error for ModelError {}

/// A Gauss-Markov bias, as the file writes it: `{sigma, tau}`.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct GaussMarkov {
    sigma: Option<f64>,
    tau: Option<f64>,
}

/// An IMU model's numbers, as the file (or `model_noise`) gives them: each may be left out.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct ImuModel {
    kind: Option<String>,
    /// Where the numbers came from: words, read by people.
    #[serde(rename = "source")]
    _source: Option<String>,
    /// The record behind the numbers (each axis's Allan numbers, T6.5): read by people
    /// and tests, never by the simulator, as `sensor_models.imu_numbers` skips it.
    #[serde(rename = "measured")]
    _measured: Option<serde::de::IgnoredAny>,
    gyro_white: Option<f64>,
    gyro_bias_walk: Option<f64>,
    gyro_bias_start: Option<f64>,
    gyro_bias_gm: Option<GaussMarkov>,
    gyro_bias_gm_sigma: Option<f64>,
    gyro_bias_gm_tau: Option<f64>,
    accel_white: Option<f64>,
    accel_bias_walk: Option<f64>,
    accel_bias_start: Option<f64>,
    accel_bias_gm: Option<GaussMarkov>,
    accel_bias_gm_sigma: Option<f64>,
    accel_bias_gm_tau: Option<f64>,
}

/// One axis kind's numbers that set a reading's variance.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Spread {
    white: Option<f64>,
    bias_start: Option<f64>,
    gm_sigma: Option<f64>,
}

impl ImuModel {
    fn gyro(&self) -> Spread {
        Spread {
            white: self.gyro_white,
            bias_start: self.gyro_bias_start,
            gm_sigma: self
                .gyro_bias_gm_sigma
                .or(self.gyro_bias_gm.and_then(|g| g.sigma)),
        }
    }

    fn accel(&self) -> Spread {
        Spread {
            white: self.accel_white,
            bias_start: self.accel_bias_start,
            gm_sigma: self
                .accel_bias_gm_sigma
                .or(self.accel_bias_gm.and_then(|g| g.sigma)),
        }
    }

    /// Every number given, checked: 0 to [`MOST_IMU_NOISE`].
    fn check(&self, where_: &str) -> Result<(), ModelError> {
        let named = [
            ("gyro_white", self.gyro_white),
            ("gyro_bias_walk", self.gyro_bias_walk),
            ("gyro_bias_start", self.gyro_bias_start),
            ("gyro_bias_gm_sigma", self.gyro_bias_gm_sigma),
            ("gyro_bias_gm_tau", self.gyro_bias_gm_tau),
            (
                "gyro_bias_gm.sigma",
                self.gyro_bias_gm.and_then(|g| g.sigma),
            ),
            ("gyro_bias_gm.tau", self.gyro_bias_gm.and_then(|g| g.tau)),
            ("accel_white", self.accel_white),
            ("accel_bias_walk", self.accel_bias_walk),
            ("accel_bias_start", self.accel_bias_start),
            ("accel_bias_gm_sigma", self.accel_bias_gm_sigma),
            ("accel_bias_gm_tau", self.accel_bias_gm_tau),
            (
                "accel_bias_gm.sigma",
                self.accel_bias_gm.and_then(|g| g.sigma),
            ),
            ("accel_bias_gm.tau", self.accel_bias_gm.and_then(|g| g.tau)),
        ];
        match named.iter().find_map(|(name, v)| {
            v.filter(|v| !(0.0..=MOST_IMU_NOISE).contains(v))
                .map(|v| (name, v))
        }) {
            Some((name, v)) => Err(ModelError::Bad(format!(
                "{where_}: {name}: {v} is not between 0 and {MOST_IMU_NOISE}"
            ))),
            None => Ok(()),
        }
    }
}

impl Spread {
    /// `over`'s numbers where it gives them, else these.
    fn under(self, over: Spread) -> Spread {
        Spread {
            white: over.white.or(self.white),
            bias_start: over.bias_start.or(self.bias_start),
            gm_sigma: over.gm_sigma.or(self.gm_sigma),
        }
    }

    fn variance(self, rate: f64) -> f64 {
        let w = self.white.unwrap_or(0.0);
        let b = self.bias_start.unwrap_or(0.0);
        let g = self.gm_sigma.unwrap_or(0.0);
        w * w * rate + b * b + g * g
    }
}

/// Where a sensor model is: a path (`*.yaml`) as it is, or a name in the installed
/// `aav_description`'s `config/sensors/` (found through `AMENT_PREFIX_PATH`).
#[must_use]
pub fn model_path(name_or_path: &str) -> PathBuf {
    if name_or_path.ends_with(".yaml") {
        return PathBuf::from(name_or_path);
    }
    let file = format!("{name_or_path}.yaml");
    std::env::var("AMENT_PREFIX_PATH")
        .unwrap_or_default()
        .split(':')
        .map(|prefix| {
            Path::new(prefix)
                .join("share/aav_description/config/sensors")
                .join(&file)
        })
        .find(|p| p.is_file())
        .unwrap_or_else(|| PathBuf::from(file))
}

/// `sim_imu`'s gyro and accelerometer variances (each axis).
///
/// No `model_file` (the default, and always on the stands model): today's,
/// `gyro_stddev²` and `accel_stddev²`. With one: the file's numbers, `model_noise`'s
/// overrides (YAML flow text, `{gyro_white: 0.01}`) on top, a reading's worth at
/// `model_rate` Hz.
///
/// # Errors
///
/// The file can't be read, isn't an IMU model, or a number is out of range; `model_noise`
/// isn't a map; the rate isn't above 0.
pub fn covariances(
    gyro_stddev: f64,
    accel_stddev: f64,
    model_file: &str,
    model_rate: f64,
    model_noise: &str,
) -> Result<(f64, f64), ModelError> {
    if model_file.is_empty() {
        return Ok((gyro_stddev * gyro_stddev, accel_stddev * accel_stddev));
    }
    let path = model_path(model_file);
    let text = std::fs::read_to_string(&path).map_err(|e| ModelError::Read(path.clone(), e))?;
    let where_ = path.display().to_string();
    let model: ImuModel = serde_saphyr::from_str(&text)
        .map_err(|e| ModelError::Yaml(where_.clone(), e.to_string()))?;
    if model.kind.as_deref() != Some("imu") {
        return Err(ModelError::Bad(format!(
            "{where_}: kind {:?}, not imu",
            model.kind
        )));
    }
    model.check(&where_)?;
    let overrides: ImuModel = if model_noise.trim().is_empty() {
        ImuModel::default()
    } else {
        serde_saphyr::from_str(model_noise).map_err(|e| {
            ModelError::Yaml(
                format!("model_noise:={model_noise}: a map ({{gyro_white: 0.01}})"),
                e.to_string(),
            )
        })?
    };
    overrides.check(&where_)?;
    if model_rate.is_nan() || model_rate <= 0.0 {
        return Err(ModelError::Bad(format!("rate {model_rate}: above 0 Hz")));
    }
    Ok((
        model.gyro().under(overrides.gyro()).variance(model_rate),
        model.accel().under(overrides.accel()).variance(model_rate),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-12 * b.abs().max(1.0)
    }

    /// The source tree's imu_yahboom.yaml.
    fn yahboom() -> String {
        concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../../bringup/aav_description/config/sensors/imu_yahboom.yaml"
        )
        .into()
    }

    #[test]
    fn the_acceleration_comes_from_the_simulator_unless_asked() {
        assert_eq!("simulator".parse(), Ok(AccelFrom::Simulator));
        assert_eq!("odometry".parse(), Ok(AccelFrom::Odometry));
        assert!("wheels"
            .parse::<AccelFrom>()
            .unwrap_err()
            .contains("accel_from"));
    }

    #[test]
    fn without_a_model_file_the_covariances_are_todays() {
        let (g, a) = covariances(0.02, 0.2, "", 200.0, "").unwrap();
        assert!(near(g, 0.02 * 0.02) && near(a, 0.2 * 0.2));
        let (g, _) = covariances(0.02, 0.2, "", 200.0, "{gyro_white: 1}").unwrap();
        assert!(near(g, 0.0004));
    }

    #[test]
    fn a_model_file_gives_its_readings_spread() {
        let (g, a) = covariances(0.02, 0.2, &yahboom(), 200.0, "").unwrap();
        // T6.5's measured white noise (imu_yahboom.yaml)
        assert!(near(g, 6.6e-5f64.powi(2) * 200.0 + 0.002f64.powi(2)));
        assert!(near(a, 5.0e-4f64.powi(2) * 200.0 + 0.05f64.powi(2)));
        let (louder, _) = covariances(0.02, 0.2, &yahboom(), 200.0, "{gyro_white: 0.01}").unwrap();
        assert!(near(louder, 0.01f64.powi(2) * 200.0 + 0.002f64.powi(2)));
        let gm = covariances(0.02, 0.2, &yahboom(), 200.0, "{gyro_bias_gm: {sigma: 0.1}}").unwrap();
        assert!(near(
            gm.0,
            6.6e-5f64.powi(2) * 200.0 + 0.002f64.powi(2) + 0.01
        ));
        let bad = covariances(0.02, 0.2, &yahboom(), 200.0, "[1]").unwrap_err();
        assert!(bad.to_string().contains("model_noise"));
        assert!(covariances(0.02, 0.2, &yahboom(), 200.0, "{gyro_white: 11}").is_err());
        assert!(covariances(0.02, 0.2, &yahboom(), 200.0, "{nonsense: 1}").is_err());
        assert!(covariances(0.02, 0.2, "/nowhere/imu.yaml", 200.0, "").is_err());
        assert!(covariances(0.02, 0.2, &yahboom(), 0.0, "").is_err());
    }

    #[test]
    fn straight_line_is_the_speed_change() {
        assert_eq!(body_acceleration(1.2, 3.0, 0.0, 0.0, 0.0), (1.2, 0.0));
        assert_eq!(body_acceleration(-2.5, 3.0, 0.0, 0.0, 0.5), (-2.5, 0.0));
    }

    #[test]
    fn a_steady_left_turn_pulls_left() {
        let r = 1.0 / 2.87;
        let (fwd, left) = body_acceleration(0.0, 1.0, r, 0.0, 0.0);
        assert!(near(left, 1.0 / 2.87) && fwd == 0.0);
        let (fwd, left) = body_acceleration(0.0, 1.0, r, 0.0, 0.5);
        assert!(near(fwd, -0.5 * r * r));
        assert!(near(fwd.hypot(left), r * r * 2.87f64.hypot(0.5)));
        assert!(near(body_acceleration(0.0, 2.0, -0.1, 0.0, 0.0).1, -0.2));
        assert!(near(body_acceleration(0.0, 0.0, 0.0, 0.4, 0.5).1, 0.2));
    }

    #[test]
    fn the_speedometer_differentiates_the_simulators_odometry() {
        let mut s = Speedometer::default();
        assert!(!s.ready());
        s.update(0.0, 10.00);
        assert!(s.ready() && s.accel == 0.0);
        s.update(0.02, 10.02);
        assert!((s.accel - 1.0).abs() < 1e-9);
        s.update(0.02, 10.02);
        assert!((s.accel - 1.0).abs() < 1e-9);
        s.update(0.0, 10.04);
        assert!(s.speed == 0.0 && (s.accel + 1.0).abs() < 1e-9);
        s.update(0.0, 0.5);
        assert_eq!(s.accel, 0.0);
    }
}
