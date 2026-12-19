//! One body's physics (section 5). The owner steps it; nobody else.
//!
//! | Plugin | Moves |
//! |---|---|
//! | [`Walker`] | a person: a scripted path, a speed, a start delay; back, loop or stop at the end |
//! | [`Still`] | a cone, a parked car |
//!
//! Ravensim is a virtual car's physics and the world is the real car's; a drone's plugin
//! comes when a team asks (DQ8). The design's `MapView` argument is left out until a plugin
//! needs the map.

use crate::body::{Seconds, State};

/// One body's physics.
pub trait BodyPhysics {
    /// `dt` later: where the body is, or `None` while it is not in the world (a walker
    /// before its `start_after`).
    fn step(&mut self, dt: Seconds) -> Option<State>;
}

/// What a walker does at its path's end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Then {
    /// Walk the path back, and on, to and fro.
    Back,
    /// Jump to the start and walk it again.
    Loop,
    /// Stand at the end.
    Stop,
}

impl Then {
    /// From a course file's word.
    #[must_use]
    pub fn from_word(word: &str) -> Option<Self> {
        match word {
            "back" => Some(Self::Back),
            "loop" => Some(Self::Loop),
            "stop" => Some(Self::Stop),
            _ => None,
        }
    }
}

/// Why a walker can't be made.
#[derive(Clone, Debug, PartialEq)]
pub enum WalkerError {
    /// A path needs two points.
    ShortPath,
    /// The speed must be over 0 and finite.
    BadSpeed(f64),
    /// The start delay must be 0 or more.
    BadStart(f64),
}

impl std::fmt::Display for WalkerError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::ShortPath => f.write_str("a path needs two points or more"),
            Self::BadSpeed(v) => write!(f, "speed {v}: over 0 m/s"),
            Self::BadStart(s) => write!(f, "start_after {s}: 0 s or more"),
        }
    }
}

impl std::error::Error for WalkerError {}

/// A person on a scripted path, in `map`.
#[derive(Clone, Debug)]
pub struct Walker {
    path: Vec<(f64, f64)>,
    speed: f64,
    start_after: f64,
    then: Then,
    /// Time since the start, s.
    clock: f64,
    /// The path's length, m.
    length: f64,
}

impl Walker {
    /// # Errors
    ///
    /// A path of under two points, a speed not over 0, a negative start delay.
    pub fn new(
        path: Vec<(f64, f64)>,
        speed: f64,
        start_after: Seconds,
        then: Then,
    ) -> Result<Self, WalkerError> {
        if path.len() < 2 {
            return Err(WalkerError::ShortPath);
        }
        if !(speed.is_finite() && speed > 0.0) {
            return Err(WalkerError::BadSpeed(speed));
        }
        if !(start_after.0.is_finite() && start_after.0 >= 0.0) {
            return Err(WalkerError::BadStart(start_after.0));
        }
        let length = path
            .windows(2)
            .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
            .sum();
        Ok(Self {
            path,
            speed,
            start_after: start_after.0,
            then,
            clock: 0.0,
            length,
        })
    }

    /// The point `s` m along the path, and the heading there.
    fn along(&self, s: f64) -> (f64, f64, f64) {
        let mut left = s.clamp(0.0, self.length);
        let mut end = (0.0, 0.0, 0.0);
        for w in self.path.windows(2) {
            let (a, b) = (w[0], w[1]);
            let leg = (b.0 - a.0).hypot(b.1 - a.1);
            let yaw = (b.1 - a.1).atan2(b.0 - a.0);
            if left <= leg && leg > 0.0 {
                let f = left / leg;
                return (a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1), yaw);
            }
            left -= leg;
            end = (b.0, b.1, yaw);
        }
        end
    }

    /// Where it is at `walked` m from its start, which way it walks (+1 forward, -1
    /// back, 0 standing).
    fn place(&self, walked: f64) -> (f64, f64, f64, f64) {
        let len = self.length.max(1e-9);
        let (s, dir) = match self.then {
            Then::Stop if walked >= len => (len, 0.0),
            Then::Stop => (walked, 1.0),
            Then::Loop => (walked.rem_euclid(len), 1.0),
            Then::Back => {
                let lap = walked.rem_euclid(2.0 * len);
                if lap <= len {
                    (lap, 1.0)
                } else {
                    (2.0 * len - lap, -1.0)
                }
            }
        };
        let (x, y, yaw) = self.along(s);
        let yaw = if dir < 0.0 {
            crate::body::wrap(yaw + std::f64::consts::PI)
        } else {
            yaw
        };
        (x, y, yaw, dir)
    }
}

impl BodyPhysics for Walker {
    fn step(&mut self, dt: Seconds) -> Option<State> {
        self.clock += dt.0.max(0.0);
        if self.clock < self.start_after {
            return None;
        }
        let walked = (self.clock - self.start_after) * self.speed;
        let (x, y, yaw, dir) = self.place(walked);
        let v = self.speed * dir.abs();
        Some(State {
            vx: v * yaw.cos(),
            vy: v * yaw.sin(),
            ..State::at(x, y, yaw)
        })
    }
}

/// A thing that stands still: a cone, a parked car.
#[derive(Clone, Copy, Debug)]
pub struct Still(pub State);

impl BodyPhysics for Still {
    fn step(&mut self, _dt: Seconds) -> Option<State> {
        Some(self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(w: &mut Walker, seconds: f64) -> Option<State> {
        let mut last = None;
        for _ in 0..(seconds * 100.0).round() as usize {
            last = w.step(Seconds(0.01));
        }
        last
    }

    #[test]
    fn a_walker_reaches_its_paths_end_at_its_speed() {
        // 16 m at 1.2 m/s after 5 s: at the end at 5 + 13.33 s.
        let mut w = Walker::new(
            vec![(18.0, 4.0), (18.0, 20.0)],
            1.2,
            Seconds(5.0),
            Then::Stop,
        )
        .unwrap();
        assert!(
            run(&mut w, 4.9).is_none(),
            "not in the world before start_after"
        );
        let halfway = run(&mut w, 0.1 + 16.0 / 1.2 / 2.0).unwrap();
        assert!((halfway.y - 12.0).abs() < 0.05, "{halfway:?}");
        assert!((halfway.speed() - 1.2).abs() < 1e-9);
        let end = run(&mut w, 16.0 / 1.2 / 2.0 + 1.0).unwrap();
        assert!((end.y - 20.0).abs() < 1e-9 && end.speed() == 0.0, "{end:?}");
    }

    #[test]
    fn back_and_loop() {
        let path = vec![(0.0, 0.0), (10.0, 0.0)];
        let mut back = Walker::new(path.clone(), 1.0, Seconds(0.0), Then::Back).unwrap();
        let s = run(&mut back, 12.0).unwrap();
        assert!((s.x - 8.0).abs() < 1e-6 && s.vx < 0.0, "{s:?}");
        let mut lap = Walker::new(path, 1.0, Seconds(0.0), Then::Loop).unwrap();
        let s = run(&mut lap, 12.0).unwrap();
        assert!((s.x - 2.0).abs() < 1e-6 && s.vx > 0.0, "{s:?}");
    }

    #[test]
    fn bad_walkers_are_refused() {
        let p = vec![(0.0, 0.0), (1.0, 0.0)];
        assert!(Walker::new(vec![(0.0, 0.0)], 1.0, Seconds(0.0), Then::Stop).is_err());
        assert!(Walker::new(p.clone(), 0.0, Seconds(0.0), Then::Stop).is_err());
        assert!(Walker::new(p, 1.0, Seconds(-1.0), Then::Stop).is_err());
    }
}
