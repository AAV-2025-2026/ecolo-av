//! Street routes as GPS waypoints, with no ROS: the logic of `street_router` (`aav_routes`).
//!
//! The Rust port of the Python modules beside it (`route.py`, `osrm_route.py`,
//! `campus_graph.py`), which stay: the tools use them, and `gen_vectors.py` runs them to
//! write `tests/vectors.json`, the answers this crate must give.
//!
//! | Module | Holds | From |
//! |---|---|---|
//! | [`geo`] | distance, bearing, simplify, space out, headings | `route.py` |
//! | [`osrm`] | the router's request and answer, polylines, waypoints, the summary | `osrm_route.py` |
//! | [`campus`] | the campus's road graph, snapping, Dijkstra, its places, the site file | `campus_graph.py` |
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

pub mod campus;
pub mod geo;
pub mod osrm;

use std::fmt;

/// No route, and why, in words for the status line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RouteError(pub String);

impl fmt::Display for RouteError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for RouteError {}

/// A number as Python's `str(float)` writes it, for messages: `100.0`, not `100`.
#[must_use]
pub fn py_float(x: f64) -> String {
    if x.is_finite() && x.fract() == 0.0 && x.abs() < 1e16 {
        format!("{x:.1}")
    } else if x.is_nan() {
        "nan".into()
    } else if x.is_infinite() {
        if x > 0.0 { "inf" } else { "-inf" }.into()
    } else {
        format!("{x}")
    }
}

/// A string as Python's `repr` writes it (simple cases): in single quotes, or double if
/// it holds a single one.
#[must_use]
pub fn py_repr(text: &str) -> String {
    if text.contains('\'') && !text.contains('"') {
        format!("\"{text}\"")
    } else {
        format!("'{}'", text.replace('\\', "\\\\").replace('\'', "\\'"))
    }
}

/// A JSON value as Python's `str` of it (a string without quotes).
#[must_use]
pub fn py_str(v: &serde_json::Value) -> String {
    match v {
        serde_json::Value::String(s) => s.clone(),
        serde_json::Value::Number(n) => n.to_string(),
        other => other.to_string(),
    }
}

/// A number as Python's `format(x, 'g')` writes it (six significant digits, no trailing
/// zeros): `1`, `2.5`.
#[must_use]
pub fn py_g(x: f64) -> String {
    if !x.is_finite() {
        return py_float(x);
    }
    let text = format!("{x:.6}");
    let digits = (x.abs().log10().floor() as i32 + 1).clamp(1, 6);
    let decimals = usize::try_from(6 - digits).unwrap_or(0);
    let text = if x.abs() < 1e-4 && x != 0.0 {
        text
    } else {
        format!("{x:.decimals$}")
    };
    if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.').to_owned()
    } else {
        text
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_as_python_writes_them() {
        assert_eq!(py_g(1.0), "1");
        assert_eq!(py_g(2.5), "2.5");
        assert_eq!(py_g(0.25), "0.25");
        assert_eq!(py_g(12.3456789), "12.3457");
        assert_eq!(py_float(100.0), "100.0");
        assert_eq!(py_float(91.5), "91.5");
        assert_eq!(py_repr("Tory"), "'Tory'");
        assert_eq!(py_repr("O'Neil"), "\"O'Neil\"");
    }
}
