//! The campus's water (the Rideau River and the Rideau Canal), with no engine: which shape
//! is water, and its map (`textures/water_map.png`, from `tools/campus_world.py`).
//!
//! The map is a picture over the water and the land round it, north up:
//!
//! | Channel | Says |
//! |---|---|
//! | red | how far from the nearest bank, [`MAP_FAR`] metres at 255 |
//! | green | what the water is ([`WaterKind`]): river, canal or pond |
//!
//! Where its bottom-left corner is, and its metres per pixel, are in a PNG text chunk
//! (`aav-water`: "west south cell"), read by [`MapPlace::from_png`]. The pretty pictures
//! freeze each kind its own way (`world-look`'s water); the simple ones never read it.

use std::path::PathBuf;

use crate::world::Shape;

/// The map's file, beside the water's own picture.
pub const MAP_FILE: &str = "water_map.png";

/// The farthest from a bank the map tells, m (red 255).
pub const MAP_FAR: f32 = 127.5;

/// The PNG text chunk's keyword that says where the map is.
const KEYWORD: &str = "aav-water";

/// What a stretch of water is: each freezes its own way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WaterKind {
    /// Flowing (the Rideau River): ice along its banks, open water in the middle.
    River,
    /// Still and shallow (the Rideau Canal, Dow's Lake): frozen across, a skating surface.
    Canal,
    /// A pond: frozen under snow.
    Pond,
}

impl WaterKind {
    /// The map's green for each kind (`campus_world.WATER_KINDS`).
    #[must_use]
    pub fn green(self) -> u8 {
        match self {
            Self::River => 85,
            Self::Canal => 170,
            Self::Pond => 255,
        }
    }

    /// The kind a green says (the nearest), or `None` on land (0).
    #[must_use]
    pub fn from_green(green: u8) -> Option<Self> {
        match green {
            0..=42 => None,
            43..=127 => Some(Self::River),
            128..=212 => Some(Self::Canal),
            _ => Some(Self::Pond),
        }
    }
}

/// Whether a shape is the water (by its own name, the last part of it).
#[must_use]
pub fn is_water(name: &str) -> bool {
    crate::winter::own_name(name) == "water"
}

/// The water map's path for a shape: beside its picture, if it is the water and has one.
/// An older world has none: the water is then drawn without it.
#[must_use]
pub fn map_path(shape: &Shape) -> Option<PathBuf> {
    if !is_water(&shape.name) {
        return None;
    }
    let picture = shape.look.texture.as_ref()?;
    Some(picture.with_file_name(MAP_FILE))
}

/// Where the map lies: its bottom-left corner (m, map frame) and metres per pixel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapPlace {
    /// The west edge, m.
    pub west: f32,
    /// The south edge, m.
    pub south: f32,
    /// Metres per pixel.
    pub cell: f32,
}

impl MapPlace {
    /// Reads the place from a PNG's `aav-water` text chunk; `None` if it has none, or the
    /// bytes aren't a PNG.
    #[must_use]
    pub fn from_png(png: &[u8]) -> Option<Self> {
        let mut rest = png.strip_prefix(b"\x89PNG\r\n\x1a\n")?;
        while rest.len() >= 12 {
            let length = u32::from_be_bytes(rest[..4].try_into().ok()?) as usize;
            let kind = &rest[4..8];
            let data = rest.get(8..8 + length)?;
            if kind == b"tEXt" {
                if let Some(place) = Self::from_text(data) {
                    return Some(place);
                }
            }
            if kind == b"IEND" {
                return None;
            }
            rest = rest.get(12 + length..)?;
        }
        None
    }

    /// A tEXt chunk's data: the keyword, a zero, the text.
    fn from_text(data: &[u8]) -> Option<Self> {
        let split = data.iter().position(|b| *b == 0)?;
        if &data[..split] != KEYWORD.as_bytes() {
            return None;
        }
        let text = std::str::from_utf8(&data[split + 1..]).ok()?;
        let mut numbers = text.split_whitespace().map(str::parse::<f32>);
        let (west, south, cell) = (
            numbers.next()?.ok()?,
            numbers.next()?.ok()?,
            numbers.next()?.ok()?,
        );
        (cell > 0.0).then_some(Self { west, south, cell })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::{Geometry, Look};
    use crate::Pose;

    fn chunk(kind: &[u8], data: &[u8]) -> Vec<u8> {
        let mut out = (data.len() as u32).to_be_bytes().to_vec();
        out.extend_from_slice(kind);
        out.extend_from_slice(data);
        out.extend_from_slice(&[0, 0, 0, 0]); // the CRC: not checked
        out
    }

    fn png(chunks: &[Vec<u8>]) -> Vec<u8> {
        let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
        for c in chunks {
            out.extend_from_slice(c);
        }
        out
    }

    #[test]
    fn the_place_comes_from_its_text_chunk() {
        let bytes = png(&[
            chunk(b"IHDR", &[0; 13]),
            chunk(b"tEXt", b"Software\0something"),
            chunk(b"tEXt", b"aav-water\0-1700.000 -1700.000 2.000"),
            chunk(b"IEND", &[]),
        ]);
        assert_eq!(
            MapPlace::from_png(&bytes),
            Some(MapPlace {
                west: -1700.0,
                south: -1700.0,
                cell: 2.0
            })
        );
    }

    #[test]
    fn no_place_without_the_chunk_or_a_png() {
        let bytes = png(&[chunk(b"IHDR", &[0; 13]), chunk(b"IEND", &[])]);
        assert_eq!(MapPlace::from_png(&bytes), None);
        assert_eq!(MapPlace::from_png(b"not a png"), None);
        let zero = png(&[chunk(b"tEXt", b"aav-water\x000 0 0"), chunk(b"IEND", &[])]);
        assert_eq!(MapPlace::from_png(&zero), None, "a cell of 0 m is no map");
    }

    #[test]
    fn each_kind_comes_back_from_its_green() {
        for kind in [WaterKind::River, WaterKind::Canal, WaterKind::Pond] {
            assert_eq!(WaterKind::from_green(kind.green()), Some(kind));
        }
        assert_eq!(WaterKind::from_green(0), None);
    }

    #[test]
    fn only_the_water_has_a_map_beside_its_picture() {
        let shape = |name: &str| Shape {
            name: name.to_owned(),
            geometry: Geometry::Plane { x: 1.0, y: 1.0 },
            pose: Pose::IDENTITY,
            look: Look {
                texture: Some(PathBuf::from("campus/textures/water.png")),
                ..Look::colour(0.2, 0.3, 0.4)
            },
        };
        assert_eq!(
            map_path(&shape("campus/link/water")),
            Some(PathBuf::from("campus/textures/water_map.png"))
        );
        assert_eq!(map_path(&shape("campus/link/grass")), None);
        let mut plain = shape("campus/link/water");
        plain.look.texture = None;
        assert_eq!(map_path(&plain), None);
    }
}
