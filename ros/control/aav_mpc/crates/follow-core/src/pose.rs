//! Where the car is, and angles kept in range.

/// Where the car is: base_link in the odom frame (m, m, rad; REP-103).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pose {
    /// m, forward at yaw 0.
    pub x: f64,
    /// m, left at yaw 0.
    pub y: f64,
    /// rad, + anticlockwise.
    pub yaw: f64,
}

impl Pose {
    /// A pose at (x, y), heading `yaw`.
    #[must_use]
    pub const fn new(x: f64, y: f64, yaw: f64) -> Self {
        Self { x, y, yaw }
    }

    /// The straight-line distance to `other` (m).
    #[must_use]
    pub fn distance(&self, other: &Pose) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }
}

/// Wrap an angle into [-pi, pi).
#[must_use]
pub fn wrap(angle: f64) -> f64 {
    let a = (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU);
    a - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrap_stays_in_range() {
        assert!((wrap(3.0 * std::f64::consts::PI).abs() - std::f64::consts::PI).abs() < 1e-9);
        assert!((wrap(-0.5) + 0.5).abs() < 1e-12);
        assert!((wrap(7.0) - (7.0 - std::f64::consts::TAU)).abs() < 1e-12);
    }
}
