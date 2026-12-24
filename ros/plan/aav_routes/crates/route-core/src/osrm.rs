//! A router's answer as GPS waypoints spaced for the navigator: `osrm_route.py`'s rules.
//!
//! The router answers in OSRM's JSON (OSRM itself does; Valhalla does when asked,
//! `"format": "osrm"`), so one parser takes either. The geometry is a GeoJSON LineString
//! or an encoded polyline (Google's, 5 or 6 decimal places).

use serde_json::{json, Value};

use crate::geo::{self, LatLon, Waypoint};
use crate::{py_float, RouteError};

/// Decimal places of the encoded polyline we ask for (polyline6).
pub const PRECISION: u32 = 6;

/// Which street router answers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Router {
    /// Valhalla (ours: `pixi run -e routes router`).
    Valhalla,
    /// An OSRM server.
    Osrm,
}

impl Router {
    /// `valhalla` or `osrm`.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "valhalla" => Some(Self::Valhalla),
            "osrm" => Some(Self::Osrm),
            _ => None,
        }
    }
}

/// A route along the streets.
#[derive(Debug, Clone, PartialEq)]
pub struct StreetRoute {
    /// Start to destination.
    pub points: Vec<LatLon>,
    /// m, the router's own sum.
    pub length: f64,
    /// s, the router's guess for a normal car (the campus graph: this car's).
    pub duration: f64,
}

/// What to send the router.
#[derive(Debug, Clone, PartialEq)]
pub struct Request {
    /// The whole URL.
    pub url: String,
    /// JSON to POST; `None` for a GET.
    pub body: Option<Value>,
}

fn lat_lon(p: LatLon) -> Result<LatLon, RouteError> {
    let (lat, lon) = p;
    if !(lat.is_finite() && lon.is_finite()) || lat.abs() > 90.0 || lon.abs() > 180.0 {
        return Err(RouteError(format!(
            "not on the globe: lat {}, lon {}",
            py_float(lat),
            py_float(lon)
        )));
    }
    Ok(p)
}

/// The request for a route from `start` to `end`.
///
/// # Errors
///
/// [`RouteError`] for a point that isn't on the globe.
pub fn request(
    router: Router,
    base_url: &str,
    start: LatLon,
    end: LatLon,
    costing: &str,
) -> Result<Request, RouteError> {
    let ((lat0, lon0), (lat1, lon1)) = (lat_lon(start)?, lat_lon(end)?);
    let base = base_url.trim_end_matches('/');
    Ok(match router {
        Router::Valhalla => Request {
            url: format!("{base}/route"),
            body: Some(json!({
                "locations": [{"lat": lat0, "lon": lon0}, {"lat": lat1, "lon": lon1}],
                "costing": costing,
                "format": "osrm",
                "shape_format": format!("polyline{PRECISION}"),
                "directions_type": "none",
            })),
        },
        Router::Osrm => Request {
            url: format!(
                "{base}/route/v1/driving/{lon0:.7},{lat0:.7};{lon1:.7},{lat1:.7}\
                 ?overview=full&geometries=polyline{PRECISION}&steps=false"
            ),
            body: None,
        },
    })
}

/// Decodes an encoded polyline into points: each number a difference from the one
/// before, times 10^precision, zig-zag signed, in 5-bit chunks offset by 63.
///
/// # Errors
///
/// [`RouteError`] for a character outside the code, or a polyline that stops part way.
pub fn decode_polyline(text: &str, precision: u32) -> Result<Vec<LatLon>, RouteError> {
    let scale = 10f64.powi(i32::try_from(precision).unwrap_or(6));
    let mut numbers = Vec::new();
    let (mut value, mut shift) = (0i64, 0u32);
    for ch in text.chars() {
        let chunk = i64::from(u32::from(ch)) - 63;
        if !(0..64).contains(&chunk) {
            return Err(RouteError(format!(
                "not an encoded polyline: {}",
                crate::py_repr(&ch.to_string())
            )));
        }
        if shift > 60 {
            return Err(RouteError("the encoded polyline stops part way".into()));
        }
        value |= (chunk & 0x1F) << shift;
        shift += 5;
        if chunk < 0x20 {
            numbers.push(if value & 1 == 1 {
                !(value >> 1)
            } else {
                value >> 1
            });
            (value, shift) = (0, 0);
        }
    }
    if shift != 0 || numbers.len() % 2 == 1 {
        return Err(RouteError("the encoded polyline stops part way".into()));
    }
    let (mut lat, mut lon) = (0i64, 0i64);
    Ok(numbers
        .as_chunks::<2>()
        .0
        .iter()
        .map(|[d_lat, d_lon]| {
            lat += d_lat;
            lon += d_lon;
            (lat as f64 / scale, lon as f64 / scale)
        })
        .collect())
}

fn geometry(geometry: &Value, precision: u32) -> Result<Vec<LatLon>, RouteError> {
    if let Some(text) = geometry.as_str() {
        return decode_polyline(text, precision);
    }
    let bad = || RouteError("the geometry is neither GeoJSON nor a polyline".into());
    geometry
        .get("coordinates")
        .and_then(Value::as_array)
        .ok_or_else(bad)?
        .iter()
        .map(|c| {
            match (
                c.get(1).and_then(Value::as_f64),
                c.get(0).and_then(Value::as_f64),
            ) {
                (Some(lat), Some(lon)) => Ok((lat, lon)),
                _ => Err(bad()),
            }
        })
        .collect()
}

/// Reads the router's answer (parsed JSON) as a [`StreetRoute`].
///
/// # Errors
///
/// [`RouteError`] when the router found no route, or its answer isn't one.
pub fn parse_response(data: &Value, precision: u32) -> Result<StreetRoute, RouteError> {
    let Some(map) = data.as_object() else {
        return Err(RouteError("not a router answer".into()));
    };
    let code = map
        .get("code")
        .map_or_else(|| "Ok".to_owned(), crate::py_str);
    if code != "Ok" {
        let message = map
            .get("message")
            .map_or_else(|| "no route".to_owned(), crate::py_str);
        return Err(RouteError(format!("{code}: {message}")));
    }
    let none = || RouteError("no route in the answer".into());
    let best = map.get("routes").and_then(|r| r.get(0)).ok_or_else(none)?;
    let points = geometry(best.get("geometry").ok_or_else(none)?, precision)?
        .into_iter()
        .map(lat_lon)
        .collect::<Result<Vec<_>, _>>()?;
    let number = |key: &str| best.get(key).and_then(Value::as_f64).ok_or_else(none);
    let (length, duration) = (number("distance")?, number("duration")?);
    if points.len() < 2 {
        return Err(RouteError("the route has fewer than two points".into()));
    }
    Ok(StreetRoute {
        points,
        length,
        duration,
    })
}

/// Adds points along each straight stretch longer than `max_spacing` metres.
#[must_use]
pub fn fill_in(points: &[LatLon], max_spacing: f64) -> Vec<LatLon> {
    let Some(&first) = points.first() else {
        return Vec::new();
    };
    if max_spacing <= 0.0 {
        return points.to_vec();
    }
    let mut out = vec![first];
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let pieces = (geo::distance(a, b) / max_spacing).ceil().max(0.0) as u32;
        out.extend((1..pieces).map(|k| {
            let f = f64::from(k) / f64::from(pieces);
            (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f)
        }));
        out.push(b);
    }
    out
}

/// A route's points as waypoints, each with a heading: neighbours between `min_spacing`
/// and `max_spacing` metres apart, the start (where the car is) left out.
///
/// # Errors
///
/// [`RouteError`] when `min_spacing` is more than `max_spacing`.
pub fn waypoints(
    points: &[LatLon],
    tolerance: f64,
    min_spacing: f64,
    max_spacing: f64,
) -> Result<Vec<Waypoint>, RouteError> {
    if min_spacing > max_spacing && max_spacing > 0.0 {
        return Err(RouteError("min_spacing is more than max_spacing".into()));
    }
    let kept = fill_in(
        &geo::space_out(&geo::simplify(points, tolerance), min_spacing),
        max_spacing,
    );
    let out: Vec<Waypoint> = kept
        .iter()
        .zip(geo::headings(&kept))
        .map(|(&(lat, lon), yaw)| Waypoint { lat, lon, yaw })
        .collect();
    Ok(if out.len() > 1 {
        out[1..].to_vec()
    } else {
        out
    })
}

/// One line for people: the length, the time (for `who`), the waypoints.
#[must_use]
pub fn summary(route: &StreetRoute, count: usize, who: &str) -> String {
    format!(
        "route: {:.2} km, about {:.0} min for {who}, {count} waypoints",
        route.length / 1000.0,
        route.duration / 60.0
    )
}
