//! A route's points, cut into GPS waypoints: `route.py`'s rules, rule for rule.
//!
//! Positions are (lat, lon) in degrees. Headings are yaw in the map frame (REP-103, ENU):
//! 0 = east, pi/2 = north. Distances are metres on a sphere: close enough over a few km.

/// The Earth's mean radius, m.
pub const EARTH_RADIUS: f64 = 6_371_008.8;

/// A position: latitude and longitude, degrees.
pub type LatLon = (f64, f64);

/// One waypoint for the navigator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint {
    /// Degrees.
    pub lat: f64,
    /// Degrees.
    pub lon: f64,
    /// The direction to face, rad: 0 = east, pi/2 = north.
    pub yaw: f64,
}

/// Metres between two points (haversine).
#[must_use]
pub fn distance(a: LatLon, b: LatLon) -> f64 {
    let (lat1, lon1) = (a.0.to_radians(), a.1.to_radians());
    let (lat2, lon2) = (b.0.to_radians(), b.1.to_radians());
    let h = ((lat2 - lat1) / 2.0).sin().powi(2)
        + lat1.cos() * lat2.cos() * ((lon2 - lon1) / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS * h.min(1.0).sqrt().asin()
}

/// Metres east and north of `origin`: a flat map, fine over a few km.
#[must_use]
pub fn east_north(origin: LatLon, p: LatLon) -> (f64, f64) {
    let dlon = (p.1 - origin.1 + 540.0).rem_euclid(360.0) - 180.0;
    let mean_lat = ((p.0 + origin.0) / 2.0).to_radians();
    (
        EARTH_RADIUS * dlon.to_radians() * mean_lat.cos(),
        EARTH_RADIUS * (p.0 - origin.0).to_radians(),
    )
}

/// Yaw (ENU) of the direction from a to b.
#[must_use]
pub fn bearing(a: LatLon, b: LatLon) -> f64 {
    let (east, north) = east_north(a, b);
    north.atan2(east)
}

/// Metres from p to the segment a-b, all (east, north).
fn off_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

/// Keeps the points where the route bends by more than `tolerance` metres
/// (Douglas-Peucker).
#[must_use]
pub fn simplify(points: &[LatLon], tolerance: f64) -> Vec<LatLon> {
    if points.len() < 3 || tolerance <= 0.0 {
        return points.to_vec();
    }
    let xy: Vec<_> = points.iter().map(|&p| east_north(points[0], p)).collect();
    let mut keep = vec![false; points.len()];
    keep[0] = true;
    keep[points.len() - 1] = true;
    let mut spans = vec![(0, points.len() - 1)];
    while let Some((first, last)) = spans.pop() {
        let mut worst = (0.0, None);
        for k in first + 1..last {
            let off = off_segment(xy[k], xy[first], xy[last]);
            if off > worst.0 {
                worst = (off, Some(k));
            }
        }
        if let (off, Some(index)) = worst {
            if off > tolerance {
                keep[index] = true;
                spans.push((first, index));
                spans.push((index, last));
            }
        }
    }
    points
        .iter()
        .zip(keep)
        .filter_map(|(&p, kept)| kept.then_some(p))
        .collect()
}

/// Drops points closer than `min_spacing` metres to the last point kept. The first and
/// the last stay: the start and the destination (which replaces a point too close to it).
#[must_use]
pub fn space_out(points: &[LatLon], min_spacing: f64) -> Vec<LatLon> {
    let (Some(&first), Some(&end)) = (points.first(), points.last()) else {
        return Vec::new();
    };
    if points.len() < 2 {
        return points.to_vec();
    }
    let mut kept = vec![first];
    for &p in &points[1..points.len() - 1] {
        let gap = distance(kept[kept.len() - 1], p);
        if gap >= min_spacing && gap > 0.0 {
            kept.push(p);
        }
    }
    let last = kept[kept.len() - 1];
    if kept.len() > 1 && distance(last, end) < min_spacing {
        let n = kept.len();
        kept[n - 1] = end;
    } else if distance(last, end) > 0.0 || kept.len() == 1 {
        kept.push(end);
    }
    kept
}

/// The yaw to face at each point: the mean of the directions in and out. The first faces
/// out, the last in; at a U-turn, out; a single point, east (0).
#[must_use]
pub fn headings(points: &[LatLon]) -> Vec<f64> {
    (0..points.len())
        .map(|i| {
            let out = points.get(i + 1).map(|&n| bearing(points[i], n));
            let into = i.checked_sub(1).map(|b| bearing(points[b], points[i]));
            match (out, into) {
                (Some(out), Some(into)) => {
                    let (x, y) = (out.cos() + into.cos(), out.sin() + into.sin());
                    if x.hypot(y) > 1e-6 {
                        y.atan2(x)
                    } else {
                        out
                    }
                }
                (Some(out), None) => out,
                (None, Some(into)) => into,
                (None, None) => 0.0,
            }
        })
        .collect()
}

/// (x, y, z, w) of a turn by `yaw` about z.
#[must_use]
pub fn quaternion(yaw: f64) -> [f64; 4] {
    [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()]
}
