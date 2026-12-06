//! One chunk of the world's meshes: RavenTiles' `scene` layer (`scene/<i>_<j>.bin`,
//! `docs/map-tiles.md`), as bytes and back. No files and no other crate: the browser's
//! build (wasm32) reads it straight into its meshes. `map-tiles` cuts a world into them.
//!
//! ```text
//!   scene/<i>_<j>.bin        little-endian; no file = no triangles there
//!   offset  size  field
//!   0       4     magic "AAVS"
//!   4       2     version = 1 (a reader refuses any other, and says so)
//!   6       2     material count M
//!   8       4     i (i32)
//!   12      4     j (i32)
//!   16      8     origin x (f64, m): the chunk's lower-left corner in map
//!   24      8     origin y (f64, m)
//!   32      ...   M materials: u8 name length, name (UTF-8), u8 r, g, b, a (sRGB),
//!                 f32 roughness, f32 metallic, u8 flags (1: picture coordinates,
//!                 2: corner colours)
//!   then, per material in the same order:
//!                 u32 vertex count V, u32 index count I,
//!                 V × f32 x, y, z (m from the origin, z up), V × f32 nx, ny, nz (unit),
//!                 with flag 1: V × f32 u, v (OBJ's: v grows upwards),
//!                 with flag 2: V × u8 r, g, b, a (linear, as the OBJ's corner colours),
//!                 I × u32 index (triangles, counter-clockwise seen from outside)
//! ```
//!
//! A material's name is the world's shape it came from (`campus.sdf`'s visual): a reader
//! with the world draws it with that shape's look (its pictures); one without has the
//! colour, roughness and metal here.

use std::fmt;

use crate::{ChunkKey, Point};

/// The file's first four bytes.
pub const MAGIC: [u8; 4] = *b"AAVS";
/// The layout this reads and writes.
pub const VERSION: u16 = 1;

/// Flag: the part has picture coordinates.
const HAS_UVS: u8 = 1;
/// Flag: the part has corner colours.
const HAS_COLOURS: u8 = 2;

/// How a part looks without the world's own look.
#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    /// The world's shape it came from (at most 255 bytes).
    pub name: String,
    /// sRGB colour and alpha.
    pub rgba: [u8; 4],
    /// 0 (mirror) to 1 (matte).
    pub roughness: f32,
    /// 0 (not metal) to 1.
    pub metallic: f32,
}

/// One material's triangles in a chunk.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    /// Its look.
    pub material: Material,
    /// m from the chunk's origin, z up.
    pub positions: Vec<[f32; 3]>,
    /// Unit normals, one a vertex.
    pub normals: Vec<[f32; 3]>,
    /// Picture coordinates, one a vertex (OBJ's: v grows upwards), if any.
    pub uvs: Option<Vec<[f32; 2]>>,
    /// Linear corner colours, one a vertex, if any.
    pub colours: Option<Vec<[u8; 4]>>,
    /// Three a triangle, counter-clockwise seen from outside.
    pub indices: Vec<u32>,
}

impl Part {
    /// How many triangles.
    #[must_use]
    pub fn triangles(&self) -> usize {
        self.indices.len() / 3
    }
}

/// One chunk of the world's meshes.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneChunk {
    /// Which chunk.
    pub key: ChunkKey,
    /// Its lower-left corner (m, map): every position is from here.
    pub origin: Point,
    /// One part a material.
    pub parts: Vec<Part>,
}

/// Why a scene file couldn't be read or written.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SceneError {
    /// Not a scene file: another magic.
    Magic([u8; 4]),
    /// A layout this doesn't read.
    Version(u16),
    /// The file ends before this field.
    Short(&'static str),
    /// A field that can't be right.
    Bad(String),
}

impl fmt::Display for SceneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Magic(m) => write!(f, "not a scene chunk (magic {m:?}, not \"AAVS\")"),
            Self::Version(v) => write!(f, "scene layout version {v}: this reads {VERSION}"),
            Self::Short(what) => write!(f, "a scene chunk cut short at its {what}"),
            Self::Bad(why) => write!(f, "a bad scene chunk: {why}"),
        }
    }
}

impl std::error::Error for SceneError {}

impl SceneChunk {
    /// Every part's triangles.
    #[must_use]
    pub fn triangles(&self) -> usize {
        self.parts.iter().map(Part::triangles).sum()
    }

    /// The file's bytes.
    ///
    /// # Errors
    ///
    /// [`SceneError::Bad`]: more than 65,535 materials, a name over 255 bytes, a list of
    /// normals, picture coordinates or colours not one a vertex, or an index past the
    /// vertices.
    pub fn to_bytes(&self) -> Result<Vec<u8>, SceneError> {
        let count = u16::try_from(self.parts.len())
            .map_err(|_| SceneError::Bad(format!("{} materials", self.parts.len())))?;
        let mut out = Vec::new();
        out.extend_from_slice(&MAGIC);
        out.extend_from_slice(&VERSION.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&self.key.i.to_le_bytes());
        out.extend_from_slice(&self.key.j.to_le_bytes());
        out.extend_from_slice(&self.origin.x.to_le_bytes());
        out.extend_from_slice(&self.origin.y.to_le_bytes());
        for part in &self.parts {
            part.check()?;
            let m = &part.material;
            let name = u8::try_from(m.name.len())
                .map_err(|_| SceneError::Bad(format!("a name of {} bytes", m.name.len())))?;
            out.push(name);
            out.extend_from_slice(m.name.as_bytes());
            out.extend_from_slice(&m.rgba);
            out.extend_from_slice(&m.roughness.to_le_bytes());
            out.extend_from_slice(&m.metallic.to_le_bytes());
            let mut flags = 0;
            if part.uvs.is_some() {
                flags |= HAS_UVS;
            }
            if part.colours.is_some() {
                flags |= HAS_COLOURS;
            }
            out.push(flags);
        }
        for part in &self.parts {
            let count =
                |n: usize| u32::try_from(n).map_err(|_| SceneError::Bad(format!("{n} vertices")));
            out.extend_from_slice(&count(part.positions.len())?.to_le_bytes());
            out.extend_from_slice(&count(part.indices.len())?.to_le_bytes());
            for v in part.positions.iter().chain(&part.normals) {
                v.iter()
                    .for_each(|f| out.extend_from_slice(&f.to_le_bytes()));
            }
            for uv in part.uvs.iter().flatten() {
                uv.iter()
                    .for_each(|f| out.extend_from_slice(&f.to_le_bytes()));
            }
            for c in part.colours.iter().flatten() {
                out.extend_from_slice(c);
            }
            for i in &part.indices {
                out.extend_from_slice(&i.to_le_bytes());
            }
        }
        Ok(out)
    }

    /// A file's bytes, read.
    ///
    /// # Errors
    ///
    /// [`SceneError`]: another magic or version, a file cut short, or a field that can't be
    /// right (an index past the vertices, a name that isn't UTF-8).
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, SceneError> {
        let mut r = Reader { bytes, at: 0 };
        let magic: [u8; 4] = r.array("magic")?;
        if magic != MAGIC {
            return Err(SceneError::Magic(magic));
        }
        let version = u16::from_le_bytes(r.array("version")?);
        if version != VERSION {
            return Err(SceneError::Version(version));
        }
        let count = u16::from_le_bytes(r.array("material count")?);
        let key = ChunkKey::new(
            i32::from_le_bytes(r.array("i")?),
            i32::from_le_bytes(r.array("j")?),
        );
        let origin = Point::new(
            f64::from_le_bytes(r.array("origin")?),
            f64::from_le_bytes(r.array("origin")?),
        );
        let mut heads = Vec::with_capacity(usize::from(count));
        for _ in 0..count {
            let len = r.array::<1>("name")?[0];
            let name = std::str::from_utf8(r.take(usize::from(len), "name")?)
                .map_err(|e| SceneError::Bad(format!("a name: {e}")))?
                .to_owned();
            let rgba = r.array("colour")?;
            let roughness = f32::from_le_bytes(r.array("roughness")?);
            let metallic = f32::from_le_bytes(r.array("metallic")?);
            let flags = r.array::<1>("flags")?[0];
            heads.push((
                Material {
                    name,
                    rgba,
                    roughness,
                    metallic,
                },
                flags,
            ));
        }
        let mut parts = Vec::with_capacity(heads.len());
        for (material, flags) in heads {
            let v = u32::from_le_bytes(r.array("vertex count")?) as usize;
            let i = u32::from_le_bytes(r.array("index count")?) as usize;
            // Each count is checked against what is left before anything is kept.
            let positions = r.floats::<3>(v, "positions")?;
            let normals = r.floats::<3>(v, "normals")?;
            let uvs = if flags & HAS_UVS != 0 {
                Some(r.floats::<2>(v, "picture coordinates")?)
            } else {
                None
            };
            let colours = if flags & HAS_COLOURS != 0 {
                let raw = r.take(v.saturating_mul(4), "colours")?;
                Some(raw.as_chunks::<4>().0.to_vec())
            } else {
                None
            };
            let raw = r.take(i.saturating_mul(4), "indices")?;
            let indices = raw
                .as_chunks::<4>()
                .0
                .iter()
                .map(|c| u32::from_le_bytes(*c))
                .collect();
            let part = Part {
                material,
                positions,
                normals,
                uvs,
                colours,
                indices,
            };
            part.check()?;
            parts.push(part);
        }
        if r.at != bytes.len() {
            return Err(SceneError::Bad(format!(
                "{} bytes after the last part",
                bytes.len() - r.at
            )));
        }
        Ok(Self { key, origin, parts })
    }
}

impl Part {
    /// Every list one a vertex, whole triangles, every index a vertex.
    fn check(&self) -> Result<(), SceneError> {
        let v = self.positions.len();
        let name = &self.material.name;
        let same = self.normals.len() == v
            && self.uvs.as_ref().is_none_or(|u| u.len() == v)
            && self.colours.as_ref().is_none_or(|c| c.len() == v);
        if !same {
            return Err(SceneError::Bad(format!("{name}: a list not one a vertex")));
        }
        if !self.indices.len().is_multiple_of(3) {
            return Err(SceneError::Bad(format!("{name}: a triangle not whole")));
        }
        if let Some(i) = self.indices.iter().find(|&&i| i as usize >= v) {
            return Err(SceneError::Bad(format!(
                "{name}: index {i} past {v} vertices"
            )));
        }
        Ok(())
    }
}

/// The bytes read so far.
struct Reader<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize, what: &'static str) -> Result<&'a [u8], SceneError> {
        let end = self.at.checked_add(n).ok_or(SceneError::Short(what))?;
        let out = self
            .bytes
            .get(self.at..end)
            .ok_or(SceneError::Short(what))?;
        self.at = end;
        Ok(out)
    }

    fn array<const N: usize>(&mut self, what: &'static str) -> Result<[u8; N], SceneError> {
        let mut out = [0; N];
        out.copy_from_slice(self.take(N, what)?);
        Ok(out)
    }

    fn floats<const N: usize>(
        &mut self,
        count: usize,
        what: &'static str,
    ) -> Result<Vec<[f32; N]>, SceneError> {
        let raw = self.take(count.saturating_mul(4 * N), what)?;
        // `take` gave exactly count × N floats, so `next` never runs out.
        let mut floats = raw
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f32::from_le_bytes(*b));
        Ok((0..count)
            .map(|_| std::array::from_fn(|_| floats.next().unwrap_or(0.0)))
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chunk() -> SceneChunk {
        let tri = Part {
            material: Material {
                name: "road".into(),
                rgba: [60, 60, 64, 255],
                roughness: 0.9,
                metallic: 0.0,
            },
            positions: vec![[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [0.0, 4.0, 0.1]],
            normals: vec![[0.0, 0.0, 1.0]; 3],
            uvs: Some(vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]),
            colours: None,
            indices: vec![0, 1, 2],
        };
        let walls = Part {
            material: Material {
                name: "brick".into(),
                rgba: [180, 90, 70, 255],
                roughness: 0.7,
                metallic: 0.1,
            },
            uvs: None,
            colours: Some(vec![[255, 200, 180, 255]; 3]),
            ..tri.clone()
        };
        SceneChunk {
            key: ChunkKey::new(14, -3),
            origin: Point::new(-4.0, -1092.0),
            parts: vec![tri, walls],
        }
    }

    #[test]
    fn a_chunk_reads_back_as_written() {
        let c = chunk();
        let bytes = c.to_bytes().unwrap();
        assert_eq!(&bytes[..4], b"AAVS");
        assert_eq!(SceneChunk::from_bytes(&bytes).unwrap(), c);
        assert_eq!(c.triangles(), 2);
    }

    #[test]
    fn another_magic_or_version_is_refused_and_says_so() {
        let mut bytes = chunk().to_bytes().unwrap();
        bytes[4] = 2;
        let e = SceneChunk::from_bytes(&bytes).unwrap_err();
        assert_eq!(e, SceneError::Version(2));
        assert!(e.to_string().contains("version 2"));
        bytes[0] = b'X';
        assert!(matches!(
            SceneChunk::from_bytes(&bytes),
            Err(SceneError::Magic(_))
        ));
    }

    #[test]
    fn a_short_or_bad_file_is_refused() {
        let bytes = chunk().to_bytes().unwrap();
        for cut in [3, 20, 40, bytes.len() - 1] {
            assert!(
                SceneChunk::from_bytes(&bytes[..cut]).is_err(),
                "cut at {cut}"
            );
        }
        let mut longer = bytes.clone();
        longer.push(0);
        assert!(SceneChunk::from_bytes(&longer).is_err());
        let mut c = chunk();
        c.parts[0].indices[2] = 9;
        assert!(matches!(c.to_bytes(), Err(SceneError::Bad(_))));
    }

    #[test]
    fn a_huge_count_is_short_not_a_crash() {
        let mut bytes = chunk().to_bytes().unwrap();
        // The first part's vertex count, right after the two material records.
        let at = bytes.len() - chunk().parts.iter().map(part_len).sum::<usize>();
        bytes[at..at + 4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(matches!(
            SceneChunk::from_bytes(&bytes),
            Err(SceneError::Short(_))
        ));
    }

    fn part_len(p: &Part) -> usize {
        let v = p.positions.len();
        8 + v * 24
            + p.uvs.as_ref().map_or(0, |_| v * 8)
            + p.colours.as_ref().map_or(0, |_| v * 4)
            + p.indices.len() * 4
    }
}
