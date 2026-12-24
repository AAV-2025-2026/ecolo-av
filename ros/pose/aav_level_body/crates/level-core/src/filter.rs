//! One axis's Kalman filter: the angle and the gyro's bias. The gyro predicts, gravity
//! corrects (the design's D1).
//!
//! ```text
//!  state  x = [angle, bias]        predict  angle += (rate − bias) dt
//!  F = [[1, −dt], [0, 1]]                   P = F P Fᵀ + diag(q_angle, q_bias) dt
//!  H = [1, 0]                      correct  K = P Hᵀ / (H P Hᵀ + r)
//! ```

/// One axis: the angle (rad), the gyro's bias (rad/s), their covariance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axis {
    /// rad.
    pub angle: f64,
    /// rad/s: what the gyro reads with the body still.
    pub bias: f64,
    /// The covariance, row by row.
    pub p: [[f64; 2]; 2],
}

/// The filter's noise.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Noise {
    /// rad²/s: the angle's random walk (the gyro's white noise squared).
    pub q_angle: f64,
    /// rad²/s³: the bias's random walk.
    pub q_bias: f64,
    /// rad²: one gravity angle's variance.
    pub r: f64,
}

impl Axis {
    /// Started at `angle` (from gravity), its bias unknown within `bias_sigma`.
    #[must_use]
    pub fn new(angle: f64, angle_sigma: f64, bias_sigma: f64) -> Self {
        Axis {
            angle,
            bias: 0.0,
            p: [
                [angle_sigma * angle_sigma, 0.0],
                [0.0, bias_sigma * bias_sigma],
            ],
        }
    }

    /// The gyro's `rate` (rad/s) for `dt` s.
    pub fn predict(&mut self, rate: f64, dt: f64, noise: &Noise) {
        if dt <= 0.0 || !rate.is_finite() {
            return;
        }
        self.angle += (rate - self.bias) * dt;
        let [[a, b], [c, d]] = self.p;
        // F P Fᵀ with F = [[1, −dt], [0, 1]].
        let a2 = a - dt * (b + c) + dt * dt * d;
        let b2 = b - dt * d;
        let c2 = c - dt * d;
        self.p = [[a2 + noise.q_angle * dt, b2], [c2, d + noise.q_bias * dt]];
    }

    /// Gravity says the angle is `measured` (rad). Returns the innovation.
    pub fn correct(&mut self, measured: f64, noise: &Noise) -> f64 {
        let now = self.angle;
        self.correct_then(measured, now, noise).0
    }

    /// Gravity says the angle *was* `measured` (rad) when the filter's angle was `then`:
    /// a measurement that comes late (low-passed, as the odometry's acceleration is) is
    /// set against the angle of its own time, and the change moves the angle now. Returns
    /// the innovation and the angle's change.
    pub fn correct_then(&mut self, measured: f64, then: f64, noise: &Noise) -> (f64, f64) {
        if !measured.is_finite() || !then.is_finite() {
            return (0.0, 0.0);
        }
        let [[a, b], [c, d]] = self.p;
        let s = a + noise.r;
        if s <= 0.0 {
            return (0.0, 0.0);
        }
        let (k0, k1) = (a / s, c / s);
        let innovation = measured - then;
        self.angle += k0 * innovation;
        self.bias += k1 * innovation;
        // (I − K H) P
        self.p = [[a - k0 * a, b - k0 * b], [c - k1 * a, d - k1 * b]];
        (innovation, k0 * innovation)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOISE: Noise = Noise {
        q_angle: 1e-6,
        q_bias: 1e-8,
        r: 1e-3,
    };

    #[test]
    fn the_gyro_carries_the_angle_and_gravity_pulls_it_home() {
        let mut a = Axis::new(0.0, 0.01, 0.01);
        // A turn of 0.1 rad at 0.5 rad/s, 50 Hz: the gyro alone.
        for _ in 0..10 {
            a.predict(0.5, 0.02, &NOISE);
        }
        assert!((a.angle - 0.1).abs() < 1e-12);
        // Gravity says 0.1 too: it stays.
        a.correct(0.1, &NOISE);
        assert!((a.angle - 0.1).abs() < 1e-6);
    }

    #[test]
    fn a_biased_gyro_is_learnt() {
        let mut a = Axis::new(0.0, 0.01, 0.01);
        // Still, level, the gyro reading 0.005 rad/s: the bias, not a turn.
        for _ in 0..50 * 120 {
            a.predict(0.005, 0.02, &NOISE);
            a.correct(0.0, &NOISE);
        }
        assert!((a.bias - 0.005).abs() < 5e-4, "{}", a.bias);
        assert!(a.angle.abs() < 0.005, "{}", a.angle);
    }

    #[test]
    fn nan_changes_nothing() {
        let mut a = Axis::new(0.02, 0.01, 0.01);
        let before = a;
        a.predict(f64::NAN, 0.02, &NOISE);
        a.correct(f64::NAN, &NOISE);
        assert_eq!(a, before);
    }
}
