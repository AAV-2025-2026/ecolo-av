//! Whether two peers' maps agree (DQ5): the same **datum** is a must; another map hash
//! (`chunks.yaml`'s, or the world file's) is only a yellow warning (someone edited a cone).
//!
//! The launch works the map id out (`aav_description` `world_map.py`: the world's name and
//! the first 8 hex of a sha256), so this side only compares.

use std::fmt;

/// Two datums closer than this (degrees, about 1 cm) are the same.
pub const DATUM_SLACK_DEG: f64 = 1e-7;

/// Where `map` (0, 0) is on the Earth: navsat.yaml's datum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Datum {
    pub lat: f64,
    pub lon: f64,
}

impl Datum {
    #[must_use]
    pub fn same(&self, other: &Self) -> bool {
        (self.lat - other.lat).abs() < DATUM_SLACK_DEG
            && (self.lon - other.lon).abs() < DATUM_SLACK_DEG
    }
}

/// `campus@3f9a1c2e`: the map's name and its hash.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MapId {
    pub name: String,
    pub hash: String,
}

impl MapId {
    /// From `name@hash`; a text with no `@` is a name with no hash.
    #[must_use]
    pub fn parse(text: &str) -> Self {
        match text.split_once('@') {
            Some((name, hash)) => Self {
                name: name.to_owned(),
                hash: hash.to_owned(),
            },
            None => Self {
                name: text.to_owned(),
                hash: String::new(),
            },
        }
    }
}

impl fmt::Display for MapId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}@{}", self.name, self.hash)
    }
}

/// How another peer's map compares with ours.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MapCheck {
    Same,
    /// The same datum, another map hash or name: a warning.
    OtherHash {
        theirs: String,
    },
    /// Another datum: its bodies are never placed (CUJ 5).
    OtherDatum,
}

/// Ours against theirs.
#[must_use]
pub fn compare(ours: (&Datum, &MapId), theirs: (&Datum, &MapId)) -> MapCheck {
    if !ours.0.same(theirs.0) {
        MapCheck::OtherDatum
    } else if ours.1 == theirs.1 {
        MapCheck::Same
    } else {
        MapCheck::OtherHash {
            theirs: theirs.1.to_string(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_datum_must_match_the_hash_only_warns() {
        let d = Datum {
            lat: 45.386,
            lon: -75.696,
        };
        let id = MapId::parse("campus@3f9a1c2e");
        assert_eq!(id.to_string(), "campus@3f9a1c2e");
        assert_eq!(compare((&d, &id), (&d, &id)), MapCheck::Same);
        let edited = MapId::parse("campus@00000000");
        assert!(matches!(
            compare((&d, &id), (&d, &edited)),
            MapCheck::OtherHash { .. }
        ));
        let elsewhere = Datum {
            lat: 45.0,
            lon: -75.696,
        };
        assert_eq!(compare((&d, &id), (&elsewhere, &id)), MapCheck::OtherDatum);
    }
}
