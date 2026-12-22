//! What the level body knows of the car: from `vehicle.yaml` (the springs, the pivots, the
//! IMU's and lidar's mounts, the IMU's lag) and the IMU's model file (`imu_yahboom.yaml`:
//! its measured noise). Nothing is copied: both files are read.

use car_model::springs::BodySpringsConfig;
use serde_json::Value;

use crate::frame::{Mat3, Vec3};

/// Why the files can't be read.
#[derive(Debug)]
pub enum SettingsError {
    /// A file can't be read.
    Read(String, std::io::Error),
    /// A file isn't the YAML expected: which, and what.
    Yaml(String, String),
}

impl std::fmt::Display for SettingsError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SettingsError::Read(path, e) => write!(f, "{path}: {e}"),
            SettingsError::Yaml(path, e) => write!(f, "{path}: {e}"),
        }
    }
}

impl std::error::Error for SettingsError {}

/// A sensor's mount in `base_link`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mount {
    /// m.
    pub xyz: Vec3,
    /// From the sensor's axes into `base_link`'s.
    pub rotation: Mat3,
}

/// The IMU's noise, from its model file: the measured numbers (T6.5).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuNoise {
    /// rad/s/√Hz: the gyro's white noise (the worst axis, operational).
    pub gyro_white: f64,
    /// rad/s²/√Hz.
    pub gyro_bias_walk: f64,
    /// m/s²/√Hz: the accelerometer's white noise (the worst axis, operational).
    pub accel_white: f64,
    /// m/s²: the 10 Hz line's size on ax and ay (0: none expected, as in the simulator).
    pub line: f64,
    /// m/s²/√Hz: each axis's density with the module's still filter on (`as_found`), gx gy
    /// gz ax ay az; 0 where not measured.
    pub as_found: [f64; 6],
}

/// Everything the level body needs.
#[derive(Debug, Clone, PartialEq)]
pub struct Settings {
    /// The springs, the pivots, the delays, the IMU's lag.
    pub springs: BodySpringsConfig,
    /// The IMU's mount.
    pub imu: Mount,
    /// The lidar's mount: where its mast stands.
    pub lidar: Mount,
    /// The IMU's noise.
    pub noise: ImuNoise,
    /// rad: the most the body may be turned (D9).
    pub cap: f64,
    /// s: the slope's low-pass (D8).
    pub slope_tau: f64,
    /// s: no new IMU value for this long is stale (D11).
    pub stale_imu: f64,
    /// s: no odometry for this long is stale.
    pub stale_odom: f64,
    /// s: how late the odometry's speed is against its stamp (the EKF's own lag); each
    /// odometry step is matched with the IMU's force this much earlier (D5).
    pub odom_lag: f64,
    /// s: how late the wheels' speed (`/vehicle/odom`) is against its stamp. 0 in
    /// Ravensim (its wheels read the car's own speed); on the car the speed node's
    /// counting window: UNMEASURED (the ladder's hard stops, rung 4).
    pub wheels_lag: f64,
    /// s: stale, the frames ease to level over this.
    pub ease: f64,
    /// s: the still window's least and most (D17).
    pub still_min: f64,
    /// s.
    pub still_max: f64,
}

impl Settings {
    /// From the two files' text.
    ///
    /// # Errors
    ///
    /// [`SettingsError::Yaml`]: a file isn't as expected (a mount missing, a number not one).
    pub fn from_text(vehicle: &str, imu_model: &str) -> Result<Self, SettingsError> {
        let springs = BodySpringsConfig::from_vehicle_yaml_str(vehicle)
            .map_err(|e| SettingsError::Yaml("vehicle.yaml".into(), e.to_string()))?;
        let v: Value = serde_saphyr::from_str(vehicle)
            .map_err(|e| SettingsError::Yaml("vehicle.yaml".into(), e.to_string()))?;
        let mount = |link: &str| -> Result<Mount, SettingsError> {
            let s = &v["sensors"][link];
            let three = |key: &str| -> Result<Vec3, SettingsError> {
                let n = |i: usize| s[key][i].as_f64();
                match (n(0), n(1), n(2)) {
                    (Some(a), Some(b), Some(c)) => Ok([a, b, c]),
                    _ => Err(SettingsError::Yaml(
                        "vehicle.yaml".into(),
                        format!("sensors.{link}.{key}: three numbers"),
                    )),
                }
            };
            let [r, p, y] = three("rpy")?;
            Ok(Mount {
                xyz: three("xyz")?,
                rotation: crate::frame::rpy(r, p, y),
            })
        };
        let m: Value = serde_saphyr::from_str(imu_model)
            .map_err(|e| SettingsError::Yaml("imu model".into(), e.to_string()))?;
        let op = &m["measured"]["operational"]["noise_density"];
        // The worst measured axis, else the file's own key; neither: say so.
        let worst = |axes: &[&str], key: &str| -> Result<f64, SettingsError> {
            axes.iter()
                .filter_map(|a| op[*a].as_f64())
                .reduce(f64::max)
                .or_else(|| m[key].as_f64())
                .ok_or_else(|| SettingsError::Yaml("imu model".into(), format!("{key}: a number")))
        };
        let found = &m["measured"]["as_found"]["intrinsic_noise_density"];
        let amp = &m["measured"]["tone"]["amplitude"];
        let noise = ImuNoise {
            gyro_white: worst(&["gx", "gy"], "gyro_white")?,
            gyro_bias_walk: m["gyro_bias_walk"].as_f64().unwrap_or(0.0),
            accel_white: worst(&["ax", "ay"], "accel_white")?,
            line: match (amp["ax"].as_f64(), amp["ay"].as_f64()) {
                (Some(x), Some(y)) => x.max(y),
                _ => 0.0,
            },
            as_found: std::array::from_fn(|i| {
                found[["gx", "gy", "gz", "ax", "ay", "az"][i]]
                    .as_f64()
                    .unwrap_or(0.0)
            }),
        };
        Ok(Settings {
            springs,
            imu: mount("imu_link")?,
            lidar: mount("lidar_link")?,
            noise,
            cap: 3f64.to_radians(),
            slope_tau: 4.0,
            stale_imu: 0.2,
            stale_odom: 0.5,
            odom_lag: 0.08,
            wheels_lag: 0.0,
            ease: 0.5,
            still_min: 30.0,
            still_max: 60.0,
        })
    }

    /// From the two files.
    ///
    /// # Errors
    ///
    /// [`SettingsError`]: a file can't be read, or isn't as expected.
    pub fn from_files(vehicle: &str, imu_model: &str) -> Result<Self, SettingsError> {
        let read =
            |p: &str| std::fs::read_to_string(p).map_err(|e| SettingsError::Read(p.to_string(), e));
        Self::from_text(&read(vehicle)?, &read(imu_model)?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DESCRIPTION: &str = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../../bringup/aav_description/config"
    );

    #[test]
    fn reads_the_real_files() {
        let s = Settings::from_files(
            &format!("{DESCRIPTION}/vehicle.yaml"),
            &format!("{DESCRIPTION}/sensors/imu_yahboom.yaml"),
        )
        .unwrap();
        assert!(s.imu.xyz[2] > 1.0 && s.lidar.xyz[2] > s.imu.xyz[2]);
        assert!(s.noise.gyro_white > 6e-5 && s.noise.gyro_white < 1e-4);
        assert!(s.noise.line > 0.04 && s.noise.line < 0.07);
        assert!(s.noise.as_found[3] > 0.0);
        assert!(!s.springs.is_rigid());
        assert!(s.springs.imu_lag > 0.0);
    }

    #[test]
    fn a_missing_mount_is_said() {
        let e = Settings::from_text(
            "vehicle: {}\nsensors: {}\n",
            "gyro_white: 1.0\naccel_white: 1.0\n",
        )
        .unwrap_err();
        assert!(e.to_string().contains("imu_link"), "{e}");
    }
}
