//! Where a car is now: its last two poses, carried on along the arc they make
//! (section 6: "the last two poses, extrapolated to now; under 0.5 m off at 200 ms").
//!
//! The speed and the turn come from the two poses' own stamps (the car's clock); how far
//! ahead to carry them is how long ago, on this computer's clock, the newest arrived. So a
//! car on a slower simulated clock is still placed by its own speed.

/// Never carried on further than this, seconds: older, the car is drawn where it was last
/// heard, and [`Track::is_stale`] says so.
pub const MAX_AHEAD: f64 = 1.0;

/// A pose on the map: metres and radians (REP-103).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

/// One pose heard: its message stamp and when it arrived here, both in seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heard {
    pub pose: Pose,
    /// The message's stamp (the car's clock).
    pub stamp: f64,
    /// When it arrived (this computer's clock).
    pub arrived: f64,
}

/// A car's last two poses.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Track {
    older: Option<Heard>,
    newest: Option<Heard>,
}

impl Track {
    /// A pose heard. One with a stamp no newer than the newest is dropped (a repeat, or
    /// out of order).
    pub fn push(&mut self, heard: Heard) {
        if self.newest.is_some_and(|n| heard.stamp <= n.stamp) {
            return;
        }
        self.older = self.newest.replace(heard);
    }

    /// The newest pose heard, as it was.
    pub fn last(&self) -> Option<Pose> {
        self.newest.map(|n| n.pose)
    }

    /// Whether nothing has arrived for longer than [`MAX_AHEAD`].
    pub fn is_stale(&self, now: f64) -> bool {
        self.newest.is_none_or(|n| now - n.arrived > MAX_AHEAD)
    }

    /// Where the car is at `now` (this computer's clock): the newest pose carried on along
    /// the arc of the last two, for at most [`MAX_AHEAD`]. One pose: that pose.
    pub fn at(&self, now: f64) -> Option<Pose> {
        let newest = self.newest?;
        let Some(older) = self.older else {
            return Some(newest.pose);
        };
        let gap = newest.stamp - older.stamp;
        if gap <= 0.0 {
            return Some(newest.pose);
        }
        let ahead = (now - newest.arrived).clamp(0.0, MAX_AHEAD);
        let turn = wrap(newest.pose.yaw - older.pose.yaw);
        let (dx, dy) = (newest.pose.x - older.pose.x, newest.pose.y - older.pose.y);
        // The chord of an arc turning `turn` is `turn / 2` off the headings at its ends, and
        // shorter than the arc by sinc(turn / 2).
        let chord = dx.hypot(dy);
        let arc = chord / sinc(turn / 2.0);
        let speed = arc / gap;
        // Backwards: the chord points away from the heading.
        let along = (dx * newest.pose.yaw.cos() + dy * newest.pose.yaw.sin()).signum();
        Some(carry(newest.pose, along * speed, turn / gap, ahead))
    }
}

/// `pose` carried on for `t` seconds at `speed` (m/s) and `rate` (rad/s): an arc, or a
/// straight line when it barely turns.
pub fn carry(pose: Pose, speed: f64, rate: f64, t: f64) -> Pose {
    let turn = rate * t;
    let distance = speed * t;
    let middle = pose.yaw + turn / 2.0;
    let chord = distance * sinc(turn / 2.0);
    Pose {
        x: pose.x + chord * middle.cos(),
        y: pose.y + chord * middle.sin(),
        yaw: wrap(pose.yaw + turn),
    }
}

/// sin(x) / x, 1 at 0.
fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-9 {
        1.0
    } else {
        x.sin() / x
    }
}

/// An angle into -pi..pi.
fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    /// A car on a circle of `radius` round the origin at `speed`, `t` seconds in.
    fn on_arc(radius: f64, speed: f64, t: f64) -> Pose {
        let angle = speed / radius * t;
        Pose {
            x: radius * angle.sin(),
            y: radius * (1.0 - angle.cos()),
            yaw: angle,
        }
    }

    fn heard(pose: Pose, t: f64) -> Heard {
        Heard {
            pose,
            stamp: t,
            arrived: t,
        }
    }

    fn off(a: Pose, b: Pose) -> f64 {
        (a.x - b.x).hypot(a.y - b.y)
    }

    /// G1: under 0.5 m off at 200 ms, on a 3 m/s arc (10 Hz poses, as the EKF sends).
    #[test]
    fn a_3_m_s_arc_200_ms_ahead_is_under_half_a_metre_off() {
        for radius in [4.0, 8.0, 20.0, 100.0] {
            let mut track = Track::default();
            track.push(heard(on_arc(radius, 3.0, 1.0), 1.0));
            track.push(heard(on_arc(radius, 3.0, 1.1), 1.1));
            let guess = track.at(1.3).unwrap();
            let truth = on_arc(radius, 3.0, 1.3);
            assert!(off(guess, truth) < 0.5, "radius {radius}: {guess:?}");
            // Carrying the arc on, not a straight line: far better than the limit.
            assert!(off(guess, truth) < 0.01, "radius {radius}: {guess:?}");
        }
    }

    #[test]
    fn a_straight_line_and_backwards() {
        let mut track = Track::default();
        let at = |x| Pose {
            x,
            y: 0.0,
            yaw: 0.0,
        };
        track.push(heard(at(0.0), 0.0));
        track.push(heard(at(-0.2), 0.1));
        let guess = track.at(0.3).unwrap();
        assert!((guess.x + 0.6).abs() < 1e-9, "{guess:?}");
    }

    #[test]
    fn one_pose_is_where_it_is_and_old_news_stops() {
        let mut track = Track::default();
        assert_eq!(track.at(0.0), None);
        assert!(track.is_stale(0.0));
        let still = on_arc(10.0, 3.0, 0.0);
        track.push(heard(still, 0.0));
        assert_eq!(track.at(0.5), Some(still));
        track.push(heard(on_arc(10.0, 3.0, 0.1), 0.1));
        // Ten seconds of silence: carried on for MAX_AHEAD only.
        let far = track.at(10.0).unwrap();
        assert!(off(far, on_arc(10.0, 3.0, 0.1 + MAX_AHEAD)) < 0.01);
        assert!(track.is_stale(10.0));
        assert!(!track.is_stale(0.5));
    }

    #[test]
    fn a_repeat_or_late_pose_is_dropped() {
        let mut track = Track::default();
        track.push(heard(on_arc(10.0, 3.0, 1.0), 1.0));
        track.push(heard(on_arc(10.0, 3.0, 0.5), 0.5));
        assert_eq!(track.last(), Some(on_arc(10.0, 3.0, 1.0)));
    }

    #[test]
    fn turning_through_pi_wraps() {
        let mut track = Track::default();
        let pose = |yaw| Pose {
            x: 0.0,
            y: 0.0,
            yaw,
        };
        track.push(heard(pose(PI - 0.05), 0.0));
        track.push(heard(pose(-PI + 0.05), 0.1));
        let yaw = track.at(0.2).unwrap().yaw;
        assert!((wrap(yaw - (-PI + 0.15))).abs() < 1e-9, "{yaw}");
    }
}
