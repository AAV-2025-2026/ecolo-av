//! Seeded test signals, the same in `gen_vectors.py`: Betsi's `test_allan.py` streams, and
//! `test_fit_springs.py`'s synthetic drive. For tests and tools: no ROS.

use crate::gauss::Gauss;
use crate::springs;

/// Hz: the car's IMU.
pub const RATE: f64 = 200.0;

/// White noise (units/√Hz) plus a random-walk bias (units/s/√Hz), as `test_allan.py`'s.
#[must_use]
pub fn stream(white: f64, walk: f64, seconds: f64, rate: f64, seed: u64) -> Vec<f64> {
    let mut g = Gauss::new(seed);
    let n = (seconds * rate) as usize;
    let dt = 1.0 / rate;
    let noise: Vec<f64> = g.normals(n).iter().map(|v| white / dt.sqrt() * v).collect();
    let mut bias = 0.0;
    let steps = g.normals(n);
    noise
        .iter()
        .zip(steps)
        .map(|(v, s)| {
            bias += walk * dt.sqrt() * s;
            v + bias
        })
        .collect()
}

/// amp sin(2π freq t + phase), n samples at `rate`.
#[must_use]
pub fn sine(amp: f64, freq: f64, n: usize, phase: f64, rate: f64) -> Vec<f64> {
    (0..n)
        .map(|i| amp * (2.0 * std::f64::consts::PI * freq * (i as f64 / rate) + phase).sin())
        .collect()
}

/// a + b, sample by sample.
#[must_use]
pub fn add(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter().zip(b).map(|(x, y)| x + y).collect()
}

/// `test_fit_springs.py`'s drive (40 s: two hard stops from 3 m/s, two step steers at
/// 2 m/s, the IMU on a mast): `[t, gx, gy, speed, yaw_rate]`, its noise from the shared generator.
#[must_use]
pub fn drive(seconds: f64, noise: f64, mast: bool, seed: u64) -> [Vec<f64>; 5] {
    const DT: f64 = 0.005;
    const H: f64 = 0.55;
    let body = [(1.8, 0.4, 0.6), (2.2, 0.3, 0.4)];
    let m = (8.0, 0.08, 0.3);
    let mut g = Gauss::new(seed);
    let n = (seconds / DT).round_ties_even() as usize;
    let t: Vec<f64> = (0..n).map(|i| i as f64 * DT).collect();
    let speed_at = |x: f64| {
        for start in [0.0, 12.0] {
            if start <= x && x < start + 1.0 {
                return 3.0 * (x - start);
            }
            if start + 1.0 <= x && x < start + 8.0 {
                return 3.0;
            }
            if start + 8.0 <= x && x < start + 9.0 {
                return 3.0 - 3.0 * (x - start - 8.0);
            }
        }
        if x >= 25.0 {
            2.0
        } else if x < 24.0 {
            0.0
        } else {
            2.0 * (x - 24.0)
        }
    };
    let yaw_at = |x: f64| {
        if (28.0..32.0).contains(&x) {
            0.6
        } else if (34.0..37.0).contains(&x) {
            -0.6
        } else {
            0.0
        }
    };
    let speed: Vec<f64> = t.iter().map(|x| speed_at(*x)).collect();
    let yaw: Vec<f64> = t.iter().map(|x| yaw_at(*x)).collect();
    let accel = springs::derivative(&t, &speed);
    let mut state = [[0.0f64; 3]; 4];
    let (mut gx, mut gy) = (Vec::new(), Vec::new());
    let m_w = 2.0 * std::f64::consts::PI * m.0;
    let step = |s: &mut [f64; 3], w: f64, z: f64, force: f64, h: f64| {
        for _ in 0..5 {
            s[2] = force - 2.0 * z * w * s[1] - w * w * s[0];
            s[1] += s[2] * h;
            s[0] += s[1] * h;
        }
    };
    for i in 0..n {
        let lat = speed[i] * yaw[i];
        for (k, push) in [(0, -accel[i]), (1, lat)] {
            let (f, z, r) = body[k];
            let w = 2.0 * std::f64::consts::PI * f;
            step(&mut state[k], w, z, H / (r * r) * push, DT / 5.0);
        }
        if mast {
            let p2 = state[0][2];
            let r2 = state[1][2];
            step(&mut state[2], m_w, m.1, -p2 - accel[i] / m.2, DT / 5.0);
            step(&mut state[3], m_w, m.1, -r2 + lat / m.2, DT / 5.0);
        }
        gy.push(state[0][1] + state[2][1] + g.normal() * noise);
        gx.push(state[1][1] + state[3][1] + g.normal() * noise);
    }
    [t, gx, gy, speed, yaw]
}
