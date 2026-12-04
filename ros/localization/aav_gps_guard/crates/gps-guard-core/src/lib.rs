//! Which of navsat_transform's GPS positions reach the global EKF (4 Dec), without ROS.
//!
//! robot_localization's navsat_transform (3.8, Jazzy) turns each fix into the car's place
//! on the map. To take the antenna's offset off it looks up `map -> base_link`; when that
//! isn't in TF yet (the EKFs still starting, a busy computer), it logs "Could not obtain
//! map -> base_link transform" and publishes the **identity**: the car at the map's origin,
//! the datum, with the fix's own small spread (`getRobotOriginWorldPose` starts from
//! `setIdentity()` and keeps it when either lookup fails).
//!
//! ```text
//!   fix at (49.2, -70.8) ─▶ navsat_transform ─┬─ TF found:   (49.2, -70.8)  ─▶ passed on
//!                                             └─ TF missing: (0, 0) exactly ─▶ held back
//! ```
//!
//! The global EKF starts 100 m unsure, so the first position it gets is taken whole: a
//! placeholder first put the car at the datum, 86 m from where it stood, sure of it, and
//! every true fix after was refused as a 10-sigma jump. The planner then found the car
//! off the road ("the car doesn't fit at the start", error 205): 7 of the 30 virtual cars
//! in the 4 Dec two-car runs. A real fix exactly on the datum, to the nanometre, doesn't
//! happen.

/// What to do with one GPS position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// A place on the map: on to the EKF.
    Pass,
    /// navsat_transform's identity, put out when it couldn't find the car in TF: held back.
    Placeholder,
}

/// The verdict on a position `(x, y)`, m in the map frame, and its orientation `(x, y, z,
/// w)` (navsat_transform always gives the identity there).
#[must_use]
pub fn check(position: (f64, f64), orientation: (f64, f64, f64, f64)) -> Verdict {
    let identity = orientation == (0.0, 0.0, 0.0, 1.0);
    if identity && position == (0.0, 0.0) {
        Verdict::Placeholder
    } else {
        Verdict::Pass
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEVEL: (f64, f64, f64, f64) = (0.0, 0.0, 0.0, 1.0);

    #[test]
    fn the_identity_navsat_puts_out_without_tf_is_held_back() {
        // Two-car runs, 4 Dec: the bad cars' first GPS position, exactly the map's origin.
        assert_eq!(check((0.0, 0.0), LEVEL), Verdict::Placeholder);
        assert_eq!(check((-0.0, 0.0), LEVEL), Verdict::Placeholder);
    }

    #[test]
    fn real_places_pass_even_next_to_the_datum() {
        assert_eq!(check((49.22, -70.79), LEVEL), Verdict::Pass);
        assert_eq!(check((1e-9, 0.0), LEVEL), Verdict::Pass);
        assert_eq!(check((0.0, -0.003), LEVEL), Verdict::Pass);
        // Not navsat's identity: someone else's message, passed as it is.
        assert_eq!(check((0.0, 0.0), (0.0, 0.0, 0.6, 0.8)), Verdict::Pass);
    }
}
