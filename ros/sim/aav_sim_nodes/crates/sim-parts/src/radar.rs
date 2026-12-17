//! Ravensim's radar stand-in, made to look like the TI radar.
//!
//! The stand-in (a lidar shaped like the radar) sends a point for every ray: where a ray
//! hit nothing the point is endless (inf, or NaN where inf meets 0). The TI driver
//! (`aav_radar_ti`) sends only what it saw, with x, y, z, intensity and velocity (the
//! radial speed). These turn the first into the second, so the radar's readers see the
//! same cloud in Ravensim as on the car.

/// The TI driver's fields, in its order, all float32.
pub const FIELDS: [&str; 5] = ["x", "y", "z", "intensity", "velocity"];

/// Whether a ray hit something: finite, no farther than `max_range` (m).
#[must_use]
pub fn hit(xyz: [f32; 3], max_range: f64) -> bool {
    xyz.iter().all(|v| v.is_finite()) && f64::from(norm(xyz)) <= max_range
}

fn norm([x, y, z]: [f32; 3]) -> f32 {
    (x * x + y * y + z * z).sqrt()
}

/// One point as the TI driver's x, y, z, intensity and velocity.
///
/// Its radial speed is the car's own (`speed`, m/s) seen along the line from the radar:
/// negative while the car closes on it; plus `own`, the point's own speed along that line
/// (+ away), where it moves (a person walking, TODO 194). The car's turning is left out.
#[must_use]
pub fn ti_point(xyz: [f32; 3], speed: f64, intensity: f32, own: f32) -> [f32; 5] {
    let distance = norm(xyz);
    let along = if distance > 0.0 {
        xyz[0] / distance
    } else {
        0.0
    };
    // f32 throughout, as the Python's numpy arrays.
    let radial = -(speed as f32) * along + own;
    [xyz[0], xyz[1], xyz[2], intensity, radial]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_only_the_rays_that_hit_something() {
        let inf = f32::INFINITY;
        assert!(hit([2.0, 0.0, 0.1], 8.4));
        assert!(!hit([inf, inf, -inf], 8.4));
        assert!(!hit([inf, f32::NAN, inf], 8.4));
        assert!(!hit([9.0, 0.0, 0.0], 8.4));
        assert!(hit([8.4, 0.0, 0.0], 8.4));
    }

    #[test]
    fn radial_speed_is_the_cars_own_along_the_line_of_sight() {
        let speeds: Vec<f32> = [[4.0, 0.0, 0.0], [3.0, 4.0, 0.0], [0.0, 2.0, 0.0]]
            .into_iter()
            .map(|p| ti_point(p, 1.0, 1.0, 0.0)[4])
            .collect();
        for (got, want) in speeds.iter().zip([-1.0, -0.6, 0.0]) {
            assert!((got - want).abs() < 1e-6, "{got} != {want}");
        }
        assert_eq!(
            ti_point([3.0, 4.0, 0.0], 1.0, 1.0, 0.0)[..4],
            [3.0, 4.0, 0.0, 1.0]
        );
    }

    #[test]
    fn a_point_at_the_radar_itself_has_no_speed() {
        assert_eq!(ti_point([0.0; 3], 2.0, 1.0, 0.0)[4], 0.0);
    }

    #[test]
    fn a_moving_point_adds_its_own_speed() {
        assert!((ti_point([4.0, 0.0, 0.0], 1.0, 1.0, -0.5)[4] + 1.5).abs() < 1e-6);
        assert!((ti_point([3.0, 4.0, 0.0], 1.0, 1.0, 0.0)[4] + 0.6).abs() < 1e-6);
    }
}
