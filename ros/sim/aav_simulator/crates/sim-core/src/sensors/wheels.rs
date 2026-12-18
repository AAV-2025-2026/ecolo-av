//! The wheels' measured model (physics and sensor parts, step 3; section 6): an encoder that
//! counts whole edges, and slip that grows with the car's acceleration.
//!
//! ```text
//!  ground speed ──x (1 + slip + slip_per_accel |a|)──▶ the tyre's distance ──▶ whole edges
//!                                                                                  │
//!  speed read = (edges in the last `window` s) × edge length / window  ◀──────────┘
//!               + white noise (per reading, m/s)
//! ```
//!
//! One edge is `2 π r / counts_per_rev` of travel (vehicle.yaml's `encoder_counts_per_rev`,
//! 8 today: 0.14 m a spoke on 0.36 m wheels), so a slow car reads in steps of one edge per
//! window. Every number in `config/sensors/wheel_encoder.yaml` is a GUESS until the real
//! encoder's count and the wheel node's window are known (the hardware lead's).

use std::collections::VecDeque;

use crate::noise::Noise;

/// One encoder's numbers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelModel {
    /// Edges a turn of the wheel (vehicle.yaml's `encoder_counts_per_rev`).
    pub counts_per_rev: u32,
    /// m: the wheel's radius.
    pub wheel_radius: f64,
    /// s: how long the wheel node counts edges for one speed.
    pub window: f64,
    /// m/s: white noise on each speed read.
    pub speed_white: f64,
    /// A fraction: the tyre always reads this much too far (worn, a wrong radius).
    pub slip: f64,
    /// A fraction per m/s²: more slip the harder the car speeds up or brakes.
    pub slip_per_accel: f64,
}

impl Default for WheelModel {
    /// Perfect wheels: a fine encoder, no noise, no slip.
    fn default() -> Self {
        Self {
            counts_per_rev: 1_000_000,
            wheel_radius: 0.18,
            window: 0.02,
            speed_white: 0.0,
            slip: 0.0,
            slip_per_accel: 0.0,
        }
    }
}

impl WheelModel {
    /// m of travel per edge.
    #[must_use]
    pub fn edge(&self) -> f64 {
        std::f64::consts::TAU * self.wheel_radius / f64::from(self.counts_per_rev.max(1))
    }

    /// The share the tyre reads too far at `accel` m/s².
    #[must_use]
    pub fn slip_at(&self, accel: f64) -> f64 {
        self.slip + self.slip_per_accel * accel.abs()
    }
}

/// The wheels' component: its model and its seed (`sensor_noise:=measured`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WheelsComponent {
    /// The encoder.
    pub model: WheelModel,
    /// Its own noise stream's seed.
    pub seed: u64,
}

/// An encoder counting as the car drives.
#[derive(Debug, Clone)]
pub struct WheelEncoder {
    model: WheelModel,
    noise: Noise,
    /// m the tyre has turned through (signed: backwards counts down).
    travel: f64,
    /// The edge count at each step of the last window, oldest first.
    counts: VecDeque<i64>,
}

impl WheelEncoder {
    /// An encoder that has counted nothing yet.
    #[must_use]
    pub fn new(model: WheelModel, noise: Noise) -> Self {
        Self {
            model,
            noise,
            travel: 0.0,
            counts: VecDeque::new(),
        }
    }

    /// Its model.
    #[must_use]
    pub fn model(&self) -> &WheelModel {
        &self.model
    }

    /// One step of `dt` s at ground `speed` (m/s) and `accel` (m/s²): the speed it reads.
    pub fn read(&mut self, speed: f64, accel: f64, dt: f64) -> f64 {
        let m = self.model;
        self.travel += speed * (1.0 + m.slip_at(accel)) * dt;
        let edge = m.edge();
        let count = (self.travel / edge).floor() as i64;
        let steps = ((m.window / dt).round() as usize).max(1);
        self.counts.push_back(count);
        while self.counts.len() > steps + 1 {
            self.counts.pop_front();
        }
        let first = self.counts.front().copied().unwrap_or(count);
        // While the window fills, over the time counted so far.
        let span = (self.counts.len() - 1).max(1) as f64 * dt;
        let read = (count - first) as f64 * edge / span;
        if read != 0.0 && m.speed_white > 0.0 {
            read + self.noise.gauss(m.speed_white)
        } else {
            read
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.001;

    fn eight_spokes() -> WheelModel {
        WheelModel {
            counts_per_rev: 8,
            wheel_radius: 0.18,
            window: 0.5,
            ..WheelModel::default()
        }
    }

    fn reads(model: WheelModel, speed: f64, accel: f64, secs: f64) -> Vec<f64> {
        let mut e = WheelEncoder::new(model, Noise::portable(1));
        (0..(secs / DT).round() as usize)
            .map(|_| e.read(speed, accel, DT))
            .collect()
    }

    #[test]
    fn slow_the_speed_reads_in_steps_of_one_edge() {
        let m = eight_spokes();
        let step = m.edge() / m.window;
        let r = reads(m, 0.1, 0.0, 20.0);
        for v in &r {
            let edges = v / step;
            assert!(
                (edges - edges.round()).abs() < 1e-9,
                "{v} is not whole edges"
            );
        }
        // 0.1 m/s is 0.35 edges a window: it reads 0 or one edge, never 0.1.
        assert!(r.contains(&0.0));
        assert!(r.iter().any(|&v| (v - step).abs() < 1e-9));
        // Over the 20 s the edges add up to the distance, to one edge.
        let mut e = WheelEncoder::new(m, Noise::portable(1));
        for _ in 0..20_000 {
            e.read(0.1, 0.0, DT);
        }
        assert!((e.travel - 2.0).abs() < 1e-9);
    }

    #[test]
    fn slip_grows_with_acceleration() {
        let m = WheelModel {
            slip: 0.01,
            slip_per_accel: 0.02,
            ..WheelModel::default()
        };
        let steady = *reads(m, 2.0, 0.0, 1.0).last().unwrap_or(&0.0);
        let hard = *reads(m, 2.0, 2.0, 1.0).last().unwrap_or(&0.0);
        assert!((steady - 2.02).abs() < 1e-3, "{steady}");
        assert!((hard - 2.10).abs() < 1e-3, "{hard}");
        assert!(m.slip_at(-3.0) > m.slip_at(1.0));
    }

    #[test]
    fn perfect_wheels_read_the_speed_and_stood_still_nothing() {
        let r = reads(WheelModel::default(), 1.5, 0.0, 0.2);
        assert!((r[r.len() - 1] - 1.5).abs() < 1e-3);
        assert!(reads(WheelModel::default(), 0.0, 0.0, 0.2)
            .iter()
            .all(|&v| v == 0.0));
    }

    #[test]
    fn backwards_counts_down() {
        let r = reads(eight_spokes(), -1.0, 0.0, 2.0);
        assert!(r[r.len() - 1] < -0.5);
    }
}
