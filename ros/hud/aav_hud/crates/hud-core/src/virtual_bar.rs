//! The purple VIRTUAL bar (the peer-to-peer world, step 5): while virtual things may add
//! caution, every screen says so. It reads `/system/virtual_things`'s line ("VIRTUAL: off",
//! "VIRTUAL: 2 people, 1 car", "VIRTUAL: link lost").

use crate::theme::Rgba;

/// The bar's purple: virtual, not the real world.
pub const PURPLE: Rgba = Rgba::hex(0x7b2cbf);
/// Its colour while the world link is lost: the virtual things are silent, the car holds.
pub const AMBER: Rgba = Rgba::hex(0xe69500);

/// The words and the colour of the bar, or None when virtual things are off (or unheard).
#[must_use]
pub fn bar(line: Option<&str>) -> Option<(String, Rgba)> {
    let line = line?.trim();
    let rest = line.strip_prefix("VIRTUAL:")?.trim();
    if rest.eq_ignore_ascii_case("off") {
        None
    } else if rest.contains("link lost") {
        Some((line.to_owned(), AMBER))
    } else {
        Some((line.to_owned(), PURPLE))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn off_or_unheard_draws_nothing() {
        assert_eq!(bar(None), None);
        assert_eq!(bar(Some("VIRTUAL: off")), None);
        assert_eq!(bar(Some("something else")), None);
    }

    #[test]
    fn on_is_purple_and_link_lost_amber() {
        assert_eq!(bar(Some("VIRTUAL: 1 person")).map(|b| b.1), Some(PURPLE));
        assert_eq!(bar(Some("VIRTUAL: link lost")).map(|b| b.1), Some(AMBER));
    }
}
