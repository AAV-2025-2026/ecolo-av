//! A recorded drive as the fits want it, and the jobs its data allows (⑤ Process: "springs
//! only with hard stops; noise only with still stops of 30 s+").
//!
//! | Series | Topic |
//! |---|---|
//! | the IMU | `/sensors/imu/data_raw` (the raw gyro and accelerometer) |
//! | the speed, the turn rate | `/vehicle/odom` (the wheels), else `/localization/odom/local` |
//! | steering asked, done | `/ego/actuator_cmd`'s angle; `/vehicle/steering`'s measured |
//! | throttle, brake | `/vehicle/throttle`, `/vehicle/brake`: command and measured |

use std::path::Path;

use crate::{
    bag::{self, Bag, BagError},
    springs::Drive,
};

/// The IMU's topic.
pub const IMU: &str = "/sensors/imu/data_raw";
/// The speed's topics, the first heard wins.
pub const SPEEDS: [&str; 2] = ["/vehicle/odom", "/localization/odom/local"];
/// m/s: slower is standing.
pub const STILL_SPEED: f64 = 0.05;
/// s: a still stretch this long or more is enough for the IMU's noise.
pub const STILL_FOR: f64 = 30.0;
/// m/s²: a stop at least this hard shows the springs.
pub const HARD_STOP: f64 = 1.5;
/// rad: a steering step at least this big shows the steering's lag.
pub const STEER_STEP: f64 = 0.05;

/// The series a fit reads, each with its own stamps.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Series {
    /// The IMU: stamps, and gx, gy, gz, ax, ay, az.
    pub imu_t: Vec<f64>,
    /// gx, gy, gz, ax, ay, az.
    pub imu: Vec<[f64; 6]>,
    /// The speed's stamps, the speed (m/s), the turn rate (rad/s).
    pub speed_t: Vec<f64>,
    /// m/s.
    pub speed: Vec<f64>,
    /// rad/s.
    pub yaw_rate: Vec<f64>,
    /// Steering asked: stamps, rad.
    pub steer_asked_t: Vec<f64>,
    /// rad.
    pub steer_asked: Vec<f64>,
    /// Steering done: stamps, rad.
    pub steer_t: Vec<f64>,
    /// rad.
    pub steer: Vec<f64>,
    /// The throttle and brake: (stamps, command, measured) each.
    pub throttle: (Vec<f64>, Vec<f64>, Vec<f64>),
    /// The brake's.
    pub brake: (Vec<f64>, Vec<f64>, Vec<f64>),
    /// Where the speed came from.
    pub speed_from: Option<String>,
    /// Chunks skipped (compressed).
    pub skipped: usize,
}

/// Read a bag's series. The messages' own stamps (header) are used, not the log time.
///
/// # Errors
/// The bag can't be read, or a message is malformed.
pub fn read(path: &Path) -> Result<Series, BagError> {
    let wanted = [
        IMU,
        SPEEDS[0],
        SPEEDS[1],
        "/ego/actuator_cmd",
        "/vehicle/steering",
        "/vehicle/throttle",
        "/vehicle/brake",
    ];
    let b: Bag = bag::read(path, &wanted)?;
    let mut s = Series {
        skipped: b.skipped.len(),
        ..Series::default()
    };
    let speed_topic = SPEEDS
        .iter()
        .find(|t| b.topics.iter().any(|x| x == *t))
        .copied();
    s.speed_from = speed_topic.map(str::to_owned);
    for m in &b.messages {
        let topic = b.topics.get(m.topic).map_or("", String::as_str);
        match topic {
            IMU => {
                let (t, v) = bag::imu(&m.data)?;
                s.imu_t.push(t);
                s.imu.push(v);
            }
            t if Some(t) == speed_topic => {
                let (t, v, w) = bag::odometry(&m.data)?;
                s.speed_t.push(t);
                s.speed.push(v);
                s.yaw_rate.push(w);
            }
            "/ego/actuator_cmd" => {
                let (t, steer, _, _) = bag::ackermann(&m.data)?;
                s.steer_asked_t.push(t);
                s.steer_asked.push(steer);
            }
            "/vehicle/steering" => {
                let (t, _, measured) = bag::actuator(&m.data)?;
                s.steer_t.push(t);
                s.steer.push(measured);
            }
            "/vehicle/throttle" | "/vehicle/brake" => {
                let (t, c, measured) = bag::actuator(&m.data)?;
                let into = if topic == "/vehicle/throttle" {
                    &mut s.throttle
                } else {
                    &mut s.brake
                };
                into.0.push(t);
                into.1.push(c);
                into.2.push(measured);
            }
            _ => {}
        }
    }
    Ok(s)
}

/// `y` (at `t`) at each of `at`, between samples; the ends held.
#[must_use]
pub fn resample(t: &[f64], y: &[f64], at: &[f64]) -> Vec<f64> {
    at.iter()
        .map(|&x| {
            let k = t.partition_point(|v| *v <= x);
            match (k.checked_sub(1), t.get(k)) {
                (Some(i), Some(&t1)) => {
                    let (t0, y0, y1) = (t[i], y[i], y[k]);
                    if t1 > t0 {
                        y0 + (y1 - y0) * (x - t0) / (t1 - t0)
                    } else {
                        y0
                    }
                }
                (Some(i), None) => y[i],
                (None, _) => y.first().copied().unwrap_or(f64::NAN),
            }
        })
        .collect()
}

impl Series {
    /// The drive the springs' fit reads: the IMU's rates with the speed and turn rate at
    /// its stamps. `None` without both.
    #[must_use]
    pub fn drive(&self) -> Option<Drive> {
        if self.imu_t.len() < 2 || self.speed_t.len() < 2 {
            return None;
        }
        // Only while the speed is heard: the IMU from the first to the last speed.
        let (from, to) = (self.speed_t[0], *self.speed_t.last()?);
        let keep: Vec<usize> = (0..self.imu_t.len())
            .filter(|&i| self.imu_t[i] >= from && self.imu_t[i] <= to)
            .collect();
        let t: Vec<f64> = keep.iter().map(|&i| self.imu_t[i]).collect();
        Some(Drive {
            speed: resample(&self.speed_t, &self.speed, &t),
            gyro_x: keep.iter().map(|&i| self.imu[i][0]).collect(),
            gyro_y: keep.iter().map(|&i| self.imu[i][1]).collect(),
            yaw_rate: keep.iter().map(|&i| self.imu[i][2]).collect(),
            t,
        })
    }

    /// The still stretches (from, to), s: the speed under [`STILL_SPEED`] for
    /// [`STILL_FOR`] or more.
    #[must_use]
    pub fn still_stretches(&self) -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        let mut since: Option<f64> = None;
        for (i, (&t, &v)) in self.speed_t.iter().zip(&self.speed).enumerate() {
            let still = v.abs() < STILL_SPEED;
            match (still, since) {
                (true, None) => since = Some(t),
                (false, Some(s)) => {
                    if self.speed_t[i.saturating_sub(1)] - s >= STILL_FOR {
                        out.push((s, self.speed_t[i.saturating_sub(1)]));
                    }
                    since = None;
                }
                _ => {}
            }
        }
        if let (Some(s), Some(&end)) = (since, self.speed_t.last()) {
            if end - s >= STILL_FOR {
                out.push((s, end));
            }
        }
        out
    }

    /// The hard stops: each time the speed falls at [`HARD_STOP`] or more (over 0.3 s),
    /// its time; one per stop.
    #[must_use]
    pub fn hard_stops(&self) -> Vec<f64> {
        let mut out: Vec<f64> = Vec::new();
        let mut j = 0;
        for i in 0..self.speed_t.len() {
            while j < i && self.speed_t[i] - self.speed_t[j] > 0.3 {
                j += 1;
            }
            let dt = self.speed_t[i] - self.speed_t[j];
            if dt >= 0.2 {
                let a = (self.speed[i] - self.speed[j]) / dt;
                let t = self.speed_t[i];
                if a <= -HARD_STOP && out.last().is_none_or(|l| t - l > 2.0) {
                    out.push(t);
                }
            }
        }
        out
    }

    /// The steering steps asked ([`STEER_STEP`] or more between two commands 0.5 s apart).
    #[must_use]
    pub fn steering_steps(&self) -> usize {
        let mut n = 0;
        let mut last: Option<(f64, f64)> = None;
        for (&t, &v) in self.steer_asked_t.iter().zip(&self.steer_asked) {
            match last {
                Some((lt, lv)) if t - lt >= 0.5 => {
                    if (v - lv).abs() >= STEER_STEP {
                        n += 1;
                    }
                    last = Some((t, v));
                }
                None => last = Some((t, v)),
                _ => {}
            }
        }
        n
    }

    /// The IMU's samples in `from..=to`.
    #[must_use]
    pub fn imu_between(&self, from: f64, to: f64) -> (Vec<f64>, Vec<[f64; 6]>) {
        self.imu_t
            .iter()
            .zip(&self.imu)
            .filter(|(t, _)| **t >= from && **t <= to)
            .map(|(t, v)| (*t, *v))
            .unzip()
    }
}

/// The jobs a drive allows, and why not each other.
#[derive(Debug, Clone, PartialEq)]
pub struct Jobs {
    /// The IMU's noise: the longest still stretch, when one is long enough.
    pub allan: Result<(f64, f64), String>,
    /// The springs: the hard stops.
    pub springs: Result<Vec<f64>, String>,
    /// The steering's lag: its steps.
    pub steer_lag: Result<usize, String>,
}

/// What the drive's data allows.
#[must_use]
pub fn jobs(s: &Series) -> Jobs {
    let longest = s
        .still_stretches()
        .into_iter()
        .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)));
    let allan = match (s.imu.is_empty(), longest) {
        (true, _) => Err(format!("no IMU ({IMU})")),
        (false, None) => Err(format!("no still stretch of {STILL_FOR:.0} s or more")),
        (false, Some(r)) => Ok(r),
    };
    let stops = s.hard_stops();
    let springs = if s.imu.is_empty() || s.speed.is_empty() {
        Err("needs the IMU and the speed".to_owned())
    } else if stops.is_empty() {
        Err(format!("no hard stop ({HARD_STOP} m/s² or more)"))
    } else {
        Ok(stops)
    };
    let steps = s.steering_steps();
    let steer_lag = if s.steer.is_empty() || s.steer_asked.is_empty() {
        Err("needs /ego/actuator_cmd and /vehicle/steering".to_owned())
    } else if steps == 0 {
        Err(format!("no steering step ({STEER_STEP} rad or more)"))
    } else {
        Ok(steps)
    };
    Jobs {
        allan,
        springs,
        steer_lag,
    }
}

/// `vehicle.yaml`'s wheelbase and centre of mass height (m), read from its lines; `None`
/// for either not there. A tiny reader: `key: number` under `vehicle:` and
/// `centre_of_mass:`.
#[must_use]
pub fn vehicle_numbers(text: &str) -> (Option<f64>, Option<f64>) {
    let number = |line: &str| -> Option<f64> {
        line.split_once(':')?
            .1
            .split('#')
            .next()?
            .trim()
            .parse()
            .ok()
    };
    let mut wheelbase = None;
    let mut height = None;
    let mut in_com = false;
    for line in text.lines() {
        let trimmed = line.trim_start();
        let indent = line.len() - trimmed.len();
        if trimmed.starts_with("wheelbase:") && indent == 2 {
            wheelbase = number(trimmed);
        }
        if trimmed.starts_with("centre_of_mass:") {
            in_com = true;
            continue;
        }
        if in_com && indent <= 2 && !trimmed.is_empty() && !trimmed.starts_with('#') {
            in_com = false;
        }
        if in_com && trimmed.starts_with("height:") {
            height = number(trimmed);
        }
    }
    (wheelbase, height)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn series(speeds: &[(f64, f64)]) -> Series {
        Series {
            speed_t: speeds.iter().map(|s| s.0).collect(),
            speed: speeds.iter().map(|s| s.1).collect(),
            yaw_rate: vec![0.0; speeds.len()],
            imu_t: speeds.iter().map(|s| s.0).collect(),
            imu: vec![[0.0; 6]; speeds.len()],
            ..Series::default()
        }
    }

    #[test]
    fn a_still_minute_allows_the_noise_and_a_hard_stop_the_springs() {
        // 40 s still, then 2 m/s, then a stop at 2 m/s² from t = 50, still 29 s after.
        let mut sp = Vec::new();
        for k in 0..800 {
            let t = f64::from(k) * 0.1;
            let v = if t < 40.0 {
                0.0
            } else if t < 50.0 {
                2.0
            } else {
                (2.0 - 2.0 * (t - 50.0)).max(0.0)
            };
            sp.push((t, v));
        }
        let s = series(&sp);
        let j = jobs(&s);
        let (a, b) = j.allan.expect("allan");
        assert!(a < 0.1 && b > 39.0 && b < 40.0, "{a} {b}");
        let stops = j.springs.expect("springs");
        assert_eq!(stops.len(), 1);
        assert!(stops[0] > 50.0 && stops[0] < 51.0);
        assert!(j.steer_lag.is_err());
    }

    #[test]
    fn a_drive_with_no_stop_says_why() {
        let sp: Vec<(f64, f64)> = (0..100).map(|k| (f64::from(k) * 0.1, 1.0)).collect();
        let j = jobs(&series(&sp));
        assert!(j.allan.unwrap_err().contains("still"));
        assert!(j.springs.unwrap_err().contains("hard stop"));
    }

    #[test]
    fn resample_is_linear_and_holds_the_ends() {
        let r = resample(&[0.0, 1.0], &[0.0, 2.0], &[-1.0, 0.5, 2.0]);
        assert_eq!(r, vec![0.0, 1.0, 2.0]);
    }

    #[test]
    fn vehicle_yaml_gives_the_wheelbase_and_the_height() {
        let text = include_str!("../../config/vehicle.yaml");
        let (w, h) = vehicle_numbers(text);
        assert_eq!(w, Some(1.561));
        assert_eq!(h, Some(0.55));
    }

    #[test]
    fn a_bag_reads_into_series() {
        use crate::bag::write;
        let topics = [
            IMU,
            "/vehicle/odom",
            "/ego/actuator_cmd",
            "/vehicle/steering",
        ];
        let mut msgs = Vec::new();
        for k in 0..50 {
            let t = 100.0 + f64::from(k) * 0.1;
            msgs.push((0, t, write::imu(t, [0.01, 0.02, 0.03], [0.0, 0.0, 9.8])));
            msgs.push((1, t, write::odometry(t, (0.0, 0.0, 0.0), 1.5, 0.1)));
            msgs.push((2, t, write::ackermann(t, 0.2, 1.5, 0.0)));
            msgs.push((3, t, write::actuator(t, 0.2, 0.19)));
        }
        let dir = std::env::temp_dir().join(format!("car-fit-drive-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("dir");
        std::fs::write(dir.join("d_0.mcap"), write::mcap(&topics, &msgs, true)).expect("w");
        let s = read(&dir).expect("series");
        assert_eq!(s.imu.len(), 50);
        assert_eq!(s.speed_from.as_deref(), Some("/vehicle/odom"));
        assert!((s.steer[0] - 0.19).abs() < 1e-6);
        let d = s.drive().expect("drive");
        assert_eq!(d.t.len(), 50);
        assert!((d.speed[10] - 1.5).abs() < 1e-12);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
