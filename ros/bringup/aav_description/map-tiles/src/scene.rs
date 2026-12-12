//! The scene layer: a world's meshes cut into chunks (`scene/<i>_<j>.bin`, the layout in
//! [`map_chunks::scene`]), so a screen loads only the world round what it looks at (the
//! screens in the browser, section 9).
//!
//! ```text
//!   world.sdf ─▶ soups_from_world ─▶ [Soup] (each shape's triangles, in map)
//!                                      │ cut: split any triangle longer than 32 m,
//!                                      │      each piece into its centroid's chunk
//!                                      ▼
//!                       { chunk: SceneChunk } ─▶ write_layers ─▶ scene/i_j.bin
//! ```
//!
//! **Edge rule:** a triangle belongs to the one chunk that holds its centroid; it is not
//! cut. First any triangle with an edge over [`MAX_EDGE`] is split in two at that edge's
//! middle, again until none is, so none sticks out of its chunk by more than that.

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::io;
use std::path::Path;

use map_chunks::scene::{Material, Part, SceneChunk};
use map_chunks::{ChunkKey, Grid, Point};

use crate::{Layer, TileError};

/// The longest edge a triangle keeps (m): longer ones are split.
pub const MAX_EDGE: f64 = 32.0;

/// One shape's triangles in map (m, z up): three corners each.
#[derive(Debug, Clone, PartialEq)]
pub struct Soup {
    /// Its look without the world's (the name is the world's shape).
    pub material: Material,
    /// Three corners a triangle.
    pub positions: Vec<[f64; 3]>,
    /// One unit normal a corner.
    pub normals: Vec<[f32; 3]>,
    /// One picture coordinate a corner, if any.
    pub uvs: Option<Vec<[f32; 2]>>,
    /// One linear colour a corner, if any.
    pub colours: Option<Vec<[u8; 4]>>,
}

/// One corner, everything it carries.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Corner {
    at: [f64; 3],
    normal: [f32; 3],
    uv: [f32; 2],
    colour: [u8; 4],
}

impl Corner {
    /// Half way to `other`.
    fn middle(&self, other: &Self) -> Self {
        let mid = |a: f64, b: f64| (a + b) / 2.0;
        let midf = |a: f32, b: f32| (a + b) / 2.0;
        let n = [0, 1, 2].map(|k| midf(self.normal[k], other.normal[k]));
        let len = n.iter().map(|v| v * v).sum::<f32>().sqrt();
        Self {
            at: [0, 1, 2].map(|k| mid(self.at[k], other.at[k])),
            normal: if len > 1e-6 {
                n.map(|v| v / len)
            } else {
                self.normal
            },
            uv: [0, 1].map(|k| midf(self.uv[k], other.uv[k])),
            colour: [0, 1, 2, 3].map(|k| {
                u8::try_from((u16::from(self.colour[k]) + u16::from(other.colour[k])) / 2)
                    .unwrap_or(u8::MAX)
            }),
        }
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// A triangle split at its longest edge's middle until no edge is over [`MAX_EDGE`].
fn split(tri: [Corner; 3], out: &mut Vec<[Corner; 3]>) {
    let mut todo = vec![tri];
    while let Some(t) = todo.pop() {
        let edges = [(0, 1), (1, 2), (2, 0)].map(|(a, b)| distance(t[a].at, t[b].at));
        let (longest, &length) = edges
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .unwrap_or((0, &0.0));
        if length <= MAX_EDGE || !length.is_finite() {
            out.push(t);
            continue;
        }
        // The edge from corner `a` to `b`, the third corner `c` across it.
        let (a, b, c) = [(0, 1, 2), (1, 2, 0), (2, 0, 1)][longest];
        let m = t[a].middle(&t[b]);
        todo.push([t[a], m, t[c]]);
        todo.push([m, t[b], t[c]]);
    }
}

/// One chunk's part for one material, as it fills: each corner once.
#[derive(Default)]
struct Filling {
    part_index: BTreeMap<usize, usize>,
    parts: Vec<Part>,
    seen: Vec<HashMap<[u32; 12], u32>>,
}

/// Every soup cut into chunks by the edge rule; a chunk with no triangle has no entry.
/// Positions in each chunk are from its corner, as `f32`.
#[must_use]
pub fn cut(grid: &Grid, soups: &[Soup]) -> BTreeMap<ChunkKey, SceneChunk> {
    let mut chunks: BTreeMap<ChunkKey, Filling> = BTreeMap::new();
    let mut pieces = Vec::new();
    for (s, soup) in soups.iter().enumerate() {
        let corner = |k: usize| Corner {
            at: soup.positions[k],
            normal: soup.normals.get(k).copied().unwrap_or([0.0, 0.0, 1.0]),
            uv: soup
                .uvs
                .as_ref()
                .and_then(|u| u.get(k).copied())
                .unwrap_or_default(),
            colour: soup
                .colours
                .as_ref()
                .and_then(|c| c.get(k).copied())
                .unwrap_or([255; 4]),
        };
        for t in 0..soup.positions.len() / 3 {
            pieces.clear();
            split(
                [corner(3 * t), corner(3 * t + 1), corner(3 * t + 2)],
                &mut pieces,
            );
            for piece in &pieces {
                let centroid = Point::new(
                    piece.iter().map(|c| c.at[0]).sum::<f64>() / 3.0,
                    piece.iter().map(|c| c.at[1]).sum::<f64>() / 3.0,
                );
                let key = grid.key_at(centroid);
                let origin = grid.corner(key);
                let filling = chunks.entry(key).or_default();
                let p = *filling.part_index.entry(s).or_insert_with(|| {
                    filling.parts.push(Part {
                        material: soup.material.clone(),
                        positions: Vec::new(),
                        normals: Vec::new(),
                        uvs: soup.uvs.as_ref().map(|_| Vec::new()),
                        colours: soup.colours.as_ref().map(|_| Vec::new()),
                        indices: Vec::new(),
                    });
                    filling.seen.push(HashMap::new());
                    filling.parts.len() - 1
                });
                let part = &mut filling.parts[p];
                let seen = &mut filling.seen[p];
                for c in piece {
                    let at = [
                        (c.at[0] - origin.x) as f32,
                        (c.at[1] - origin.y) as f32,
                        c.at[2] as f32,
                    ];
                    let bits = [
                        at[0].to_bits(),
                        at[1].to_bits(),
                        at[2].to_bits(),
                        c.normal[0].to_bits(),
                        c.normal[1].to_bits(),
                        c.normal[2].to_bits(),
                        c.uv[0].to_bits(),
                        c.uv[1].to_bits(),
                        u32::from(c.colour[0]),
                        u32::from(c.colour[1]),
                        u32::from(c.colour[2]),
                        u32::from(c.colour[3]),
                    ];
                    let index = *seen.entry(bits).or_insert_with(|| {
                        part.positions.push(at);
                        part.normals.push(c.normal);
                        if let Some(uvs) = &mut part.uvs {
                            uvs.push(c.uv);
                        }
                        if let Some(colours) = &mut part.colours {
                            colours.push(c.colour);
                        }
                        u32::try_from(part.positions.len() - 1).unwrap_or(u32::MAX)
                    });
                    part.indices.push(index);
                }
            }
        }
    }
    chunks
        .into_iter()
        .map(|(key, filling)| {
            (
                key,
                SceneChunk {
                    key,
                    origin: grid.corner(key),
                    parts: filling.parts,
                },
            )
        })
        .collect()
}

/// One chunk's scene file, read; `None` when it has none (no triangles there).
///
/// # Errors
///
/// [`TileError`]: the file is there but can't be read, or isn't a scene chunk (another
/// magic or layout version: it says which).
pub fn read(dir: &Path, key: ChunkKey) -> Result<Option<SceneChunk>, TileError> {
    let path = Layer::Scene.path(dir, key);
    match fs::read(&path) {
        Ok(bytes) => SceneChunk::from_bytes(&bytes)
            .map(Some)
            .map_err(|e| TileError::Bad(path, e.to_string())),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(TileError::Io(path, e)),
    }
}

/// A world's mesh shapes as soups in map (feature `sdf`: `camera-core` reads the SDF and
/// its OBJ files, as Ravensim does). Shapes that aren't meshes (the ground plane, boxes)
/// stay in the world file: they cost no files; so does the water (one sheet, two
/// triangles, under the whole map).
///
/// # Errors
///
/// [`TileError`]: the world or a mesh can't be read.
#[cfg(feature = "sdf")]
pub fn soups_from_world(world_file: &Path) -> Result<Vec<Soup>, TileError> {
    use camera_core::{Geometry, SimWorld, TriMesh, Vec3};
    let text =
        fs::read_to_string(world_file).map_err(|e| TileError::Io(world_file.to_path_buf(), e))?;
    let world =
        SimWorld::drawn_from_sdf(&text).map_err(|e| TileError::Bad(world_file.to_path_buf(), e))?;
    let folder = world_file.parent().unwrap_or_else(|| Path::new("."));
    let mut soups = Vec::new();
    for shape in &world.shapes {
        let Geometry::Mesh { ref file, scale } = shape.geometry else {
            continue;
        };
        // The water is one sheet under all the land, kilometres wide and two triangles:
        // cut, it would be thousands of chunks of water. It stays whole in the world file.
        if camera_core::water::is_water(&shape.name) {
            continue;
        }
        let path = folder.join(file);
        let obj = fs::read_to_string(&path).map_err(|e| TileError::Io(path.clone(), e))?;
        let mesh = TriMesh::from_obj(&obj)
            .map_err(|e| TileError::Bad(path.clone(), e.to_string()))?
            .scaled(scale.map(|s| s as f32));
        let to_map = |p: &[f32; 3]| {
            let w = shape
                .pose
                .apply(Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2])));
            [w.x, w.y, w.z]
        };
        let turn = |n: &[f32; 3]| {
            let w = shape.pose.rotation.apply(Vec3::new(
                f64::from(n[0]),
                f64::from(n[1]),
                f64::from(n[2]),
            ));
            let w = w.normalized().unwrap_or(Vec3::new(0.0, 0.0, 1.0));
            [w.x as f32, w.y as f32, w.z as f32]
        };
        let [r, g, b] = shape.look.colour.to_srgb8();
        let linear = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
        soups.push(Soup {
            material: Material {
                name: shape.name.clone(),
                rgba: [r, g, b, 255],
                roughness: 0.8,
                metallic: 0.0,
            },
            positions: mesh.positions.iter().map(to_map).collect(),
            normals: mesh.normals.iter().map(turn).collect(),
            uvs: (shape.look.texture.is_some() || shape.look.normal_map.is_some())
                .then(|| mesh.uvs.clone()),
            colours: (!mesh.colours.is_empty()).then(|| {
                mesh.colours
                    .iter()
                    .map(|c| [linear(c[0]), linear(c[1]), linear(c[2]), 255])
                    .collect()
            }),
        });
    }
    Ok(soups)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid() -> Grid {
        Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid")
    }

    fn soup(name: &str, positions: Vec<[f64; 3]>) -> Soup {
        let n = positions.len();
        Soup {
            material: Material {
                name: name.into(),
                rgba: [200, 200, 200, 255],
                roughness: 0.8,
                metallic: 0.0,
            },
            positions,
            normals: vec![[0.0, 0.0, 1.0]; n],
            uvs: Some(vec![[0.5, 0.5]; n]),
            colours: None,
        }
    }

    /// The area of every triangle in a chunk, in map.
    fn area(chunks: &BTreeMap<ChunkKey, SceneChunk>) -> f64 {
        chunks
            .values()
            .flat_map(|c| &c.parts)
            .flat_map(|p| {
                p.indices.chunks(3).map(|t| {
                    let [a, b, c] = [0, 1, 2].map(|k| p.positions[t[k] as usize]);
                    let u = [b[0] - a[0], b[1] - a[1]];
                    let v = [c[0] - a[0], c[1] - a[1]];
                    f64::from((u[0] * v[1] - u[1] * v[0]).abs()) / 2.0
                })
            })
            .sum()
    }

    #[test]
    fn a_triangle_goes_whole_to_its_centroids_chunk() {
        // Corners in chunks (0, 0) and (1, 0); the centroid at x = 60 is in (0, 0).
        let t = soup(
            "road",
            vec![[50.0, 10.0, 0.0], [70.0, 10.0, 0.0], [60.0, 20.0, 0.0]],
        );
        let chunks = cut(&grid(), &[t]);
        assert_eq!(chunks.len(), 1);
        let c = &chunks[&ChunkKey::new(0, 0)];
        assert_eq!(c.triangles(), 1);
        // Not cut: the corner past the edge is kept, 6 m out.
        assert_eq!(c.parts[0].positions[1], [70.0, 10.0, 0.0]);
    }

    #[test]
    fn no_triangle_is_lost_or_doubled() {
        // A 200 m square of road, two triangles, over many chunks: split, then cut.
        let square = soup(
            "road",
            vec![
                [10.0, 10.0, 0.0],
                [210.0, 10.0, 0.0],
                [210.0, 210.0, 0.0],
                [10.0, 10.0, 0.0],
                [210.0, 210.0, 0.0],
                [10.0, 210.0, 0.0],
            ],
        );
        let chunks = cut(&grid(), &[square]);
        assert!(chunks.len() >= 9, "{} chunks", chunks.len());
        assert!((area(&chunks) - 40_000.0).abs() < 1.0, "{}", area(&chunks));
        for c in chunks.values() {
            for p in &c.parts {
                for &[x, y, _] in &p.positions {
                    // Nothing sticks out of its chunk by more than the longest edge.
                    let out = MAX_EDGE as f32;
                    assert!((-out..64.0 + out).contains(&x), "x {x}");
                    assert!((-out..64.0 + out).contains(&y), "y {y}");
                }
            }
        }
    }

    #[test]
    fn long_triangles_are_split_and_corners_shared() {
        let mut out = Vec::new();
        let c = |x: f64, y: f64| Corner {
            at: [x, y, 0.0],
            normal: [0.0, 0.0, 1.0],
            uv: [0.0, 0.0],
            colour: [255; 4],
        };
        split([c(0.0, 0.0), c(100.0, 0.0), c(0.0, 10.0)], &mut out);
        assert!(out.len() >= 4, "{}", out.len());
        assert!(out.iter().all(|t| {
            [(0, 1), (1, 2), (2, 0)]
                .iter()
                .all(|&(a, b)| distance(t[a].at, t[b].at) <= MAX_EDGE)
        }));
        // Two triangles sharing an edge in one chunk share its corners.
        let quad = soup(
            "lot",
            vec![
                [1.0, 1.0, 0.0],
                [5.0, 1.0, 0.0],
                [5.0, 5.0, 0.0],
                [1.0, 1.0, 0.0],
                [5.0, 5.0, 0.0],
                [1.0, 5.0, 0.0],
            ],
        );
        let chunks = cut(&grid(), &[quad]);
        let part = &chunks[&ChunkKey::new(0, 0)].parts[0];
        assert_eq!((part.positions.len(), part.indices.len()), (4, 6));
    }

    #[test]
    fn each_shape_is_its_own_part_and_reads_back() {
        let a = soup(
            "road",
            vec![[1.0, 1.0, 0.0], [5.0, 1.0, 0.0], [5.0, 5.0, 0.0]],
        );
        let b = soup(
            "kerb",
            vec![[2.0, 1.0, 0.0], [6.0, 1.0, 0.0], [6.0, 5.0, 0.1]],
        );
        let chunks = cut(&grid(), &[a, b]);
        let c = &chunks[&ChunkKey::new(0, 0)];
        let names: Vec<_> = c.parts.iter().map(|p| p.material.name.as_str()).collect();
        assert_eq!(names, ["road", "kerb"]);
        let bytes = c.to_bytes().expect("bytes");
        assert_eq!(&SceneChunk::from_bytes(&bytes).expect("reads"), c);
    }

    #[test]
    fn a_file_of_another_version_is_refused_with_its_path() {
        let dir = std::env::temp_dir().join(format!("map-tiles-scene-{}", std::process::id()));
        fs::create_dir_all(dir.join("scene")).expect("a folder");
        assert!(read(&dir, ChunkKey::new(0, 0)).expect("no file").is_none());
        let a = soup(
            "road",
            vec![[1.0, 1.0, 0.0], [5.0, 1.0, 0.0], [5.0, 5.0, 0.0]],
        );
        let mut bytes = cut(&grid(), &[a])[&ChunkKey::new(0, 0)]
            .to_bytes()
            .expect("bytes");
        bytes[4] = 9;
        fs::write(dir.join("scene/0_0.bin"), bytes).expect("written");
        let e = read(&dir, ChunkKey::new(0, 0)).expect_err("refused");
        assert!(e.to_string().contains("version 9"), "{e}");
        assert!(e.to_string().contains("0_0.bin"), "{e}");
        let _ = fs::remove_dir_all(dir);
    }
}
