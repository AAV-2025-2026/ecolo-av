//! What the car's GPS receiver says, from Ravensim's fix and truth.
//!
//! A u-blox receiver reports the antenna's velocity east, north and up (`ublox_gps`'s
//! `fix_velocity`), from the satellites' Doppler shift: good to about 0.05 m/s. `sim_gps`
//! works it out from the car's true motion, with the receiver's noise on top.

/// `NavSatFix`'s covariance type UNKNOWN.
pub const COVARIANCE_TYPE_UNKNOWN: u8 = 0;
/// `NavSatStatus`'s FIX.
pub const STATUS_FIX: i8 = 0;

/// The antenna's (east, north) velocity, m/s.
///
/// `yaw`: the car's heading (rad, from east); `speed`: `base_link`'s forward speed (m/s);
/// `turn`: the turn rate (rad/s); `antenna`: (x, y) from `base_link` (m). In a turn an
/// antenna ahead of the rear axle swings outwards: w x r.
#[must_use]
pub fn antenna_velocity(yaw: f64, speed: f64, turn: f64, antenna: (f64, f64)) -> (f64, f64) {
    let (x_a, y_a) = antenna;
    let (fwd, left) = (speed - turn * y_a, turn * x_a);
    let (s, c) = yaw.sin_cos();
    (c * fwd - s * left, s * fwd + c * left)
}

/// Whether Ravensim's fix carries its own status and covariance (pass them on).
///
/// `sensor_noise:=measured` sets a known covariance and a status (FIX, or NO_FIX under
/// deep cover). Plain, and the stands model, leave it UNKNOWN: `sim_gps` then says FIX with
/// its own `gps_stddev`.
#[must_use]
pub fn simulator_says(covariance_type: u8) -> bool {
    covariance_type != COVARIANCE_TYPE_UNKNOWN
}

/// Whether a `NavSatStatus` code is a fix (no fix: no Doppler velocity either).
#[must_use]
pub fn has_fix(status: i8) -> bool {
    status >= STATUS_FIX
}

/// `sim_gps`'s own covariance for a fix with `stddev` m: east and north, twice it up.
#[must_use]
pub fn position_covariance(stddev: f64) -> [f64; 9] {
    let v = stddev * stddev;
    [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, 4.0 * v]
}

/// The yaw (rad) of a quaternion (x, y, z, w).
#[must_use]
pub fn yaw_of(x: f64, y: f64, z: f64, w: f64) -> f64 {
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn over_the_rear_axle_the_velocity_points_along_the_car() {
        for yaw in [0.0, 1.0, -2.5] {
            let (e, n) = antenna_velocity(yaw, 0.5, 0.3, (0.0, 0.0));
            assert!(near(n.atan2(e), yaw));
            assert!(near(e.hypot(n), 0.5));
        }
    }

    #[test]
    fn reversing_points_the_other_way() {
        let (e, n) = antenna_velocity(0.0, -0.5, 0.0, (0.0, 0.0));
        assert!(near(e, -0.5) && near(n, 0.0));
    }

    #[test]
    fn an_antenna_ahead_swings_out_in_a_left_turn() {
        let (e, n) = antenna_velocity(0.0, 1.0, 0.5, (0.8, 0.0));
        assert!(near(e, 1.0) && near(n, 0.4));
    }

    #[test]
    fn only_a_measured_fix_keeps_its_own_status_and_covariance() {
        assert!(!simulator_says(0));
        assert!(simulator_says(1) && simulator_says(2) && simulator_says(3));
    }

    #[test]
    fn no_fix_sends_no_velocity() {
        assert!(has_fix(0) && has_fix(1) && has_fix(2));
        assert!(!has_fix(-1) && !has_fix(-2));
    }

    #[test]
    fn the_covariance_is_the_pythons() {
        assert_eq!(
            position_covariance(0.5),
            [0.25, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 1.0]
        );
        assert!(near(yaw_of(0.0, 0.0, 0.5f64.sin(), 0.5f64.cos()), 1.0));
    }
}
