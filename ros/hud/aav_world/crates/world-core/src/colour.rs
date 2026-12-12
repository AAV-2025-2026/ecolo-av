//! A car's colour: `#rrggbb` in its car file and its `/system/car`.

/// Red, green and blue, 0-255.
pub type Rgb = [u8; 3];

/// Grey: a car whose colour can't be read is still drawn.
pub const UNREADABLE: Rgb = [160, 160, 160];

/// `#e6194b` as `[230, 25, 75]`; `None` unless it is `#` and six hex digits.
pub fn parse(text: &str) -> Option<Rgb> {
    let hex = text.strip_prefix('#')?;
    if hex.len() != 6 || !hex.chars().all(|c| c.is_ascii_hexdigit()) {
        return None;
    }
    let byte = |i: usize| u8::from_str_radix(&hex[i..i + 2], 16).ok();
    Some([byte(0)?, byte(2)?, byte(4)?])
}

/// The colour to draw: the car's own, or [`UNREADABLE`].
pub fn or_grey(text: &str) -> Rgb {
    parse(text).unwrap_or(UNREADABLE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_a_car_files_colour() {
        assert_eq!(parse("#e6194b"), Some([230, 25, 75]));
        assert_eq!(parse("#FFFFFF"), Some([255, 255, 255]));
    }

    #[test]
    fn refuses_anything_else() {
        for bad in ["", "e6194b", "#e6194", "#e6194bb", "#gg194b", "#é6194"] {
            assert_eq!(parse(bad), None, "{bad}");
        }
        assert_eq!(or_grey("red"), UNREADABLE);
    }
}
