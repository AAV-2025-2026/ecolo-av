//! The IMU's measured noise (`sensor_noise:=measured`): per axis, a reading is the truth
//! plus a bias plus white noise.
//!
//! ```text
//!   bias  = start (drawn once a run) + random walk + Gauss-Markov (if set)
//!   white = N(0, white / sqrt(dt))            dt: the time since the last reading
//!   walk += bias_walk * sqrt(dt) * N(0, 1)    (Kalibr's IMU noise model)
//!   gm    = phi gm + sigma sqrt(1 - phi²) N(0, 1),  phi = exp(-dt / tau)   (Gazebo's)
//! ```
//!
//! The numbers come from a sensor model file (`aav_description`'s
//! `config/sensors/imu_yahboom.yaml`, measured on the parked car in T6.5, 17 Dec), overridden
//! by the car file's component (`noise:`), then by a switch typed by hand; the launch
//! (`car_file.py` `sensor_params`) flattens them into `simulator`'s parameters.
//! Where the IMU really sits is `vehicle.yaml`'s `imu_link` then the component's
//! `mount_error`: the stack still believes `vehicle.yaml` (PQ3).

use crate::math::{Pose, Vec3};
use crate::noise::{GaussMarkov, Noise, RandomWalk};

/// One kind of reading's noise (the gyro's or the accelerometer's), the same on each axis.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AxisNoise {
    /// White noise density: rad/s/√Hz (gyro), m/s²/√Hz (accel). The Allan deviation at
    /// tau = 1 s.
    pub white: f64,
    /// The bias's random walk: rad/s²/√Hz, m/s³/√Hz. The Allan deviation's +1/2 slope.
    pub bias_walk: f64,
    /// The bias at the start, 1 sigma: rad/s, m/s². Drawn once a run, as Gazebo's.
    pub bias_start: f64,
    /// A Gauss-Markov bias: its settled sigma (rad/s, m/s²) and its memory (s). 0: off.
    pub bias_gm_sigma: f64,
    /// s.
    pub bias_gm_tau: f64,
}

/// An IMU type's noise and how this one is mounted wrong.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuModel {
    /// The gyro's.
    pub gyro: AxisNoise,
    /// The accelerometer's.
    pub accel: AxisNoise,
    /// Where it really sits against `vehicle.yaml`'s `imu_link` (m, rad): unknown to the stack.
    pub mount_error: Pose,
}

impl Default for ImuModel {
    fn default() -> Self {
        Self {
            gyro: AxisNoise::default(),
            accel: AxisNoise::default(),
            mount_error: Pose::IDENTITY,
        }
    }
}

/// The IMU slot's component: its model, how often it reads, its own seed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuComponent {
    /// Its noise and mount error.
    pub model: ImuModel,
    /// Hz (the car's IMU: 200).
    pub rate: f64,
    /// Its own seed, mixed with the run's and the slot's name.
    pub seed: u64,
}

impl Default for ImuComponent {
    fn default() -> Self {
        Self {
            model: ImuModel::default(),
            rate: 200.0,
            seed: 11,
        }
    }
}

/// One axis's bias as it goes.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Bias {
    start: f64,
    walk: RandomWalk,
    gm: GaussMarkov,
}

impl Bias {
    fn new(n: &AxisNoise, noise: &mut Noise) -> Self {
        Self {
            start: noise.gauss(n.bias_start),
            walk: RandomWalk::new(n.bias_walk),
            gm: GaussMarkov::new(n.bias_gm_sigma, n.bias_gm_tau),
        }
    }

    /// One reading's worth: the bias moves on by `dt`, then white noise on top.
    fn read(&mut self, white: f64, dt: f64, noise: &mut Noise) -> f64 {
        let walked = self.walk.step(dt, noise);
        let gm = self.gm.step(dt, noise);
        self.start + walked + gm + noise.gauss(white / dt.sqrt())
    }
}

/// A running IMU's noise: its biases, and its own stream.
#[derive(Debug, Clone)]
pub struct ImuNoise {
    model: ImuModel,
    noise: Noise,
    gyro: [Bias; 3],
    accel: [Bias; 3],
}

impl ImuNoise {
    /// The noise for one run: the start biases drawn now from `noise` (gyro x, y, z, then
    /// accel x, y, z), so the same seed gives the same biases.
    #[must_use]
    pub fn new(model: ImuModel, mut noise: Noise) -> Self {
        let gyro = [(); 3].map(|()| Bias::new(&model.gyro, &mut noise));
        let accel = [(); 3].map(|()| Bias::new(&model.accel, &mut noise));
        Self {
            model,
            noise,
            gyro,
            accel,
        }
    }

    /// The model it runs.
    #[must_use]
    pub fn model(&self) -> &ImuModel {
        &self.model
    }

    /// A reading: the true turn rate (rad/s) and specific force (m/s²), in the sensor's
    /// frame, with the noise of `dt` s since the last reading added. `dt` above 0.
    pub fn read(&mut self, rate: Vec3, accel: Vec3, dt: f64) -> (Vec3, Vec3) {
        let (g, a) = (self.model.gyro.white, self.model.accel.white);
        let n = &mut self.noise;
        let [gx, gy, gz] = &mut self.gyro;
        let rate = Vec3::new(
            rate.x + gx.read(g, dt, n),
            rate.y + gy.read(g, dt, n),
            rate.z + gz.read(g, dt, n),
        );
        let [ax, ay, az] = &mut self.accel;
        let accel = Vec3::new(
            accel.x + ax.read(a, dt, n),
            accel.y + ay.read(a, dt, n),
            accel.z + az.read(a, dt, n),
        );
        (rate, accel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The overlapping Allan deviation of `xs` (sampled every `dt` s) at `m` samples a cluster.
    fn allan(xs: &[f64], dt: f64, m: usize) -> f64 {
        // theta: the integral of the rate.
        let mut theta = vec![0.0];
        for x in xs {
            let last = *theta.last().unwrap_or(&0.0);
            theta.push(last + x * dt);
        }
        let tau = m as f64 * dt;
        let n = theta.len() - 2 * m;
        let sum: f64 = (0..n)
            .map(|k| (theta[k + 2 * m] - 2.0 * theta[k + m] + theta[k]).powi(2))
            .sum();
        (sum / (2.0 * tau * tau * n as f64)).sqrt()
    }

    fn only_gyro(axis: AxisNoise) -> ImuModel {
        ImuModel {
            gyro: axis,
            ..ImuModel::default()
        }
    }

    #[test]
    fn white_noise_reads_its_density_at_one_second() {
        let dt = 0.005;
        let mut imu = ImuNoise::new(
            only_gyro(AxisNoise {
                white: 0.01,
                ..AxisNoise::default()
            }),
            Noise::portable(1),
        );
        let xs: Vec<f64> = (0..120_000)
            .map(|_| imu.read(Vec3::default(), Vec3::default(), dt).0.z)
            .collect();
        let at_1s = allan(&xs, dt, 200);
        assert!(
            (at_1s - 0.01).abs() < 0.001,
            "Allan deviation at 1 s: {at_1s}"
        );
    }

    #[test]
    fn the_bias_walks_with_a_half_slope_at_long_tau() {
        // A pure random walk: sigma(tau) = K sqrt(tau / 3), a slope of +1/2 on log-log.
        let dt = 0.1;
        let mut imu = ImuNoise::new(
            only_gyro(AxisNoise {
                bias_walk: 1e-4,
                ..AxisNoise::default()
            }),
            Noise::portable(3),
        );
        let xs: Vec<f64> = (0..200_000)
            .map(|_| imu.read(Vec3::default(), Vec3::default(), dt).0.x)
            .collect();
        let (short, long) = (allan(&xs, dt, 100), allan(&xs, dt, 1000));
        let slope = (long / short).log10();
        assert!((0.4..=0.6).contains(&slope), "slope {slope}");
    }

    #[test]
    fn the_start_bias_is_drawn_once_and_held() {
        let mut imu = ImuNoise::new(
            only_gyro(AxisNoise {
                bias_start: 0.05,
                ..AxisNoise::default()
            }),
            Noise::portable(4),
        );
        let first = imu.read(Vec3::default(), Vec3::default(), 0.005).0;
        assert!(first.x != 0.0 && first.y != first.x);
        for _ in 0..100 {
            assert_eq!(imu.read(Vec3::default(), Vec3::default(), 0.005).0, first);
        }
    }

    #[test]
    fn no_model_adds_nothing() {
        let mut imu = ImuNoise::new(ImuModel::default(), Noise::portable(5));
        let (w, a) = (Vec3::new(0.1, 0.2, 0.3), Vec3::new(1.0, 2.0, 9.8));
        assert_eq!(imu.read(w, a, 0.005), (w, a));
    }
}
