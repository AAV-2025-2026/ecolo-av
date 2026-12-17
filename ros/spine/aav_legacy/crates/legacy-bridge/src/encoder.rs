//! The 2025-26 wheel encoder (a Pico 2 with a W5500) over UDP, as a wheel speed: the Rust
//! port of `aav_legacy_py`'s `legacy_protocol.py` encoder parts and `encoder_udp.py`'s
//! covariance (tag `save/legacy-py-2026-12-17`).
//!
//! | Item | Does |
//! |---|---|
//! | [`encoder_counts`] | one packet: a big-endian `i32` spoke count since the last packet |
//! | [`metres_per_count`] | the ground one count covers |
//! | [`EncoderSpeed`] | the speed, averaged over a window; nothing while packets are stale |
//! | [`twist_covariance`] | `/vehicle/odom`'s twist covariance, nearly certain at a standstill |

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::fmt;

/// A packet that isn't 4 bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketError {
    /// The packet's length.
    pub len: usize,
}

impl fmt::Display for PacketError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "expected 4 bytes, got {}", self.len)
    }
}

impl std::error::Error for PacketError {}

/// Decodes one wheel-encoder packet: a big-endian `i32` spoke count, positive forward.
///
/// # Errors
///
/// [`PacketError`] unless the packet is exactly 4 bytes.
pub fn encoder_counts(packet: &[u8]) -> Result<i32, PacketError> {
    <[u8; 4]>::try_from(packet)
        .map(i32::from_be_bytes)
        .map_err(|_| PacketError { len: packet.len() })
}

/// Metres of ground a count covers: the wheel's circumference over the counts a turn.
#[must_use]
pub fn metres_per_count(wheel_diameter: f64, counts_per_rev: u32) -> f64 {
    PI * wheel_diameter / f64::from(counts_per_rev)
}

/// The wheel speed from encoder packets, averaged over `window` seconds.
///
/// [`EncoderSpeed::speed`] gives `None`, not 0 m/s, when packets stop for longer than
/// `timeout`, and until a full window has arrived since they came back. A parked car
/// still sends packets, with a count of 0.
#[derive(Debug, Clone)]
pub struct EncoderSpeed {
    mpc: f64,
    window: f64,
    timeout: f64,
    samples: VecDeque<(f64, i32)>,
    last: Option<f64>,
    since: f64,
}

impl EncoderSpeed {
    /// A new average: metres a count, the window (s) and the timeout (s).
    #[must_use]
    pub fn new(metres_per_count: f64, window: f64, timeout: f64) -> Self {
        Self {
            mpc: metres_per_count,
            window,
            timeout,
            samples: VecDeque::new(),
            last: None,
            since: 0.0,
        }
    }

    /// A packet's counts, arrived at `t` (s).
    pub fn add(&mut self, t: f64, counts: i32) {
        if self.last.is_none_or(|last| t - last > self.timeout) {
            self.samples.clear();
            self.since = t;
        }
        self.last = Some(t);
        self.samples.push_back((t, counts));
    }

    /// The speed at `t` (s), m/s; `None` while the packets are stale or a window isn't in.
    pub fn speed(&mut self, t: f64) -> Option<f64> {
        let last = self.last?;
        if t - last > self.timeout || t - self.since < self.window {
            return None;
        }
        while self
            .samples
            .front()
            .is_some_and(|&(at, _)| at < t - self.window)
        {
            self.samples.pop_front();
        }
        let counts: f64 = self.samples.iter().map(|&(_, c)| f64::from(c)).sum();
        Some(counts * self.mpc / self.window)
    }
}

/// Below this speed (m/s) the wheels read standing still (`aav_description`'s
/// `vehicle.py` `STANDSTILL_SPEED`).
pub const STANDSTILL_SPEED: f64 = 0.01;
/// The variance at a standstill: the zero is known, not guessed (`STANDSTILL_VARIANCE`).
pub const STANDSTILL_VARIANCE: f64 = 1e-6;
/// vx, vy, vyaw on a 6 x 6 twist covariance's diagonal (`TWIST_STILL`).
pub const TWIST_STILL: [usize; 3] = [0, 7, 35];

/// `/vehicle/odom`'s twist covariance: `speed_variance` on vx, 1e-4 on vy (no side
/// slip), the rest unmeasured (1e3). Standing still, vx, vy and the yaw rate are nearly
/// certain (TODO 191, `vehicle.standstill_covariance`).
#[must_use]
pub fn twist_covariance(speed: f64, speed_variance: f64) -> [f64; 36] {
    let mut cov = [0.0; 36];
    cov[0] = speed_variance;
    cov[7] = 1e-4;
    for i in [14, 21, 28, 35] {
        cov[i] = 1e3;
    }
    if speed.is_finite() && speed.abs() < STANDSTILL_SPEED {
        for i in TWIST_STILL {
            cov[i] = STANDSTILL_VARIANCE;
        }
    }
    cov
}

/// `/vehicle/odom`'s pose covariance: nothing measured (1e3 on the diagonal).
#[must_use]
pub fn pose_covariance() -> [f64; 36] {
    std::array::from_fn(|i| if i % 7 == 0 { 1e3 } else { 0.0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One packet every 0.1 s from `start` up to `end`, like the Pico.
    fn feed(enc: &mut EncoderSpeed, start: f64, end: f64, counts: i32) {
        let mut t = start;
        while t < end - 1e-9 {
            enc.add(t, counts);
            t += 0.1;
        }
    }

    fn close(a: Option<f64>, b: f64, rel: f64) -> bool {
        a.is_some_and(|a| (a - b).abs() <= rel * b.abs())
    }

    #[test]
    fn encoder_packet() {
        assert_eq!(encoder_counts(&(-3i32).to_be_bytes()), Ok(-3));
        assert_eq!(encoder_counts(&[0, 1]), Err(PacketError { len: 2 }));
    }

    #[test]
    fn encoder_packet_matches_the_firmware() {
        // The vectors the Pico 2's Rust (crate wheel-encoder) checks too.
        let text = include_str!("../../../../../../firmware/udp/wheel_encoder_vectors.txt");
        let mut n = 0;
        for line in text
            .lines()
            .filter(|l| !l.trim().is_empty() && !l.starts_with('#'))
        {
            let mut words = line.split_whitespace();
            let (Some(spokes), Some(hex)) = (words.next(), words.next()) else {
                panic!("bad line {line:?}");
            };
            let bytes: Vec<u8> = (0..hex.len())
                .step_by(2)
                .filter_map(|i| u8::from_str_radix(&hex[i..i + 2], 16).ok())
                .collect();
            assert_eq!(encoder_counts(&bytes).ok(), spokes.parse::<i32>().ok());
            n += 1;
        }
        assert!(n >= 10);
    }

    #[test]
    fn metres_per_count_is_the_circumference_over_the_counts() {
        assert!((metres_per_count(0.30, 8) - 0.1178).abs() < 1e-4);
    }

    #[test]
    fn speed_from_steady_packets() {
        let mut enc = EncoderSpeed::new(0.1, 0.5, 0.3);
        feed(&mut enc, 0.0, 2.0, 2);
        assert!(close(enc.speed(1.95), 2.0, 0.25)); // 2 counts * 0.1 m / 0.1 s
    }

    #[test]
    fn parked_car_reads_zero() {
        let mut enc = EncoderSpeed::new(0.1, 0.5, 0.3);
        feed(&mut enc, 0.0, 1.0, 0);
        assert_eq!(enc.speed(0.95), Some(0.0));
    }

    #[test]
    fn silent_encoder_reads_nothing() {
        let mut enc = EncoderSpeed::new(0.1, 0.5, 0.3);
        assert_eq!(enc.speed(0.0), None);
        feed(&mut enc, 0.0, 1.0, 2);
        assert_eq!(enc.speed(1.5), None); // 0.6 s since the last packet
        feed(&mut enc, 2.0, 2.3, 2);
        assert_eq!(enc.speed(2.25), None); // back, but not a full window yet
        feed(&mut enc, 2.3, 2.6, 2);
        assert!(close(enc.speed(2.55), 2.0, 0.25));
    }

    #[test]
    fn covariance_as_the_python() {
        let moving = twist_covariance(0.5, 0.05);
        assert_eq!(
            (moving[0], moving[7], moving[14], moving[35]),
            (0.05, 1e-4, 1e3, 1e3)
        );
        let still = twist_covariance(0.0, 0.05);
        assert_eq!(
            (still[0], still[7], still[35], still[14]),
            (1e-6, 1e-6, 1e-6, 1e3)
        );
        assert_eq!(twist_covariance(f64::NAN, 0.05)[0], 0.05);
        let pose = pose_covariance();
        assert_eq!((pose[0], pose[1], pose[35]), (1e3, 0.0, 1e3));
    }
}
