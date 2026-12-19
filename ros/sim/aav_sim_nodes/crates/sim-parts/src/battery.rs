//! The bench's battery (`mock_battery`): a steady drain from full to empty.

/// The pack's voltage after `hours_driven`: a steady drain from `full` to `empty` over
/// `hours` of driving, never below empty.
#[must_use]
pub fn voltage(hours_driven: f64, full: f64, empty: f64, hours: f64) -> f64 {
    let left = (1.0 - hours_driven / hours).max(0.0);
    empty + (full - empty) * left
}

/// The charge left, 0..1, from the voltage.
#[must_use]
pub fn percentage(voltage: f64, full: f64, empty: f64) -> f64 {
    (voltage - empty) / (full - empty)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drains_and_stops_at_empty() {
        assert_eq!(voltage(0.0, 50.9, 46.0, 2.0), 50.9);
        assert!((voltage(1.0, 50.9, 46.0, 2.0) - 48.45).abs() < 1e-9);
        assert_eq!(voltage(9.0, 50.9, 46.0, 2.0), 46.0);
        assert!((percentage(48.45, 50.9, 46.0) - 0.5).abs() < 1e-9);
    }
}
