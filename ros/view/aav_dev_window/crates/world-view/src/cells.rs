//! The map's static cells (RavenTiles' `cells/` layer, `tools/map_cells.py`): the 1 m
//! cubes that hold anything that never moves, NDT's map and the stop signs' bodies. Ben, 5
//! Dec: "The map should know about the ndt cubes ... show blue cubes for ndt and orange
//! wireframe cubes for dynamic objects". No Bevy, no files: the views fetch the chunks, the
//! developer window reads them, and both draw what this says.
//!
//! | Item | What |
//! |---|---|
//! | [`read`] | one chunk's file into its cells (map-wide cell numbers) |
//! | [`StaticCells`] | every cell held, by chunk: insert, let go, [`StaticCells::explains`] |
//! | [`faces`] | one chunk's cubes as triangles: only the faces no neighbour hides, each coloured by its height (dark blue low, light high) and its side |
//! | [`dynamic`] | the lidar's cubes the map doesn't explain: the orange ones |
//! | [`wire_cubes`] | cubes as line pieces (a wireframe) |
//! | [`lod_shell`] | the voxel map's cubes (`/perception/voxel_map/lod`), each its own size, see-through with an outline, coloured by its height above the road ([`voxel_colour`]); the road's own fainter, or left out |
//!
//! A lidar cube is the map's when a static cell is within one cell of it, any way: the
//! guessed map is a third of a metre coarse and the lidar's cubes are a quarter of one.

use std::collections::{BTreeMap, HashSet};

/// A chunk's cells file, as `tools/map_cells.py` writes it.
#[must_use]
pub fn file((i, j): (i32, i32)) -> String {
    format!("chunks/cells/{i}_{j}.bin")
}

/// The file's first bytes.
const MAGIC: &[u8; 4] = b"AAVC";
/// The heights the colours span, m: the ground's darkest blue to the lightest.
const LOW: f32 = 0.0;
const HIGH: f32 = 14.0;
/// A cell's cube is drawn this share of its side, so neighbours show as separate cubes.
pub const FILL: f32 = 0.9;

/// One chunk's cells: the side (m) and each cell's map-wide number (x, y from the grid's
/// origin; z from 0).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CellChunk {
    pub side: f32,
    pub cells: Vec<[i32; 3]>,
}

/// One chunk's file: `key` is its (i, j), `chunk_size` the grid's chunk side (m).
///
/// # Errors
///
/// Not a cells file, a newer version, or cut short.
pub fn read(bytes: &[u8], key: (i32, i32), chunk_size: f64) -> Result<CellChunk, String> {
    if bytes.len() < 16 || &bytes[..4] != MAGIC {
        return Err("not a cells file".to_owned());
    }
    if bytes[4] != 1 {
        return Err(format!("cells version {}: this reads 1", bytes[4]));
    }
    let word = |at: usize| [bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]];
    let side = f32::from_le_bytes(word(8));
    let count = u32::from_le_bytes(word(12)) as usize;
    if side.is_nan() || side <= 0.0 {
        return Err(format!("a cell of {side} m"));
    }
    let rows = &bytes[16..];
    if rows.len() < count * 4 {
        return Err(format!("{count} cells said, {} there", rows.len() / 4));
    }
    let per = (chunk_size / f64::from(side)).round() as i32;
    let cells = rows
        .as_chunks::<4>()
        .0
        .iter()
        .take(count)
        .map(|r| {
            [
                key.0 * per + i32::from(r[0]),
                key.1 * per + i32::from(r[1]),
                i32::from(i16::from_le_bytes([r[2], r[3]])),
            ]
        })
        .collect();
    Ok(CellChunk { side, cells })
}

/// Every static cell held, by chunk.
#[derive(Clone, Debug, Default)]
pub struct StaticCells {
    /// The grid's origin (m, map frame): cell (0, 0)'s south-west corner.
    pub origin: [f64; 2],
    /// A cell's side, m (1 until a chunk says).
    pub side: f32,
    chunks: BTreeMap<(i32, i32), CellChunk>,
    all: HashSet<[i32; 3]>,
}

impl StaticCells {
    /// Empty, for a grid whose origin is `origin`.
    #[must_use]
    pub fn new(origin: [f64; 2]) -> Self {
        Self {
            origin,
            side: 1.0,
            ..Self::default()
        }
    }

    /// A chunk's cells in.
    pub fn insert(&mut self, key: (i32, i32), chunk: CellChunk) {
        self.let_go(key);
        self.side = chunk.side;
        self.all.extend(chunk.cells.iter().copied());
        self.chunks.insert(key, chunk);
    }

    /// A chunk's cells out (gone from every ring). Whether it was held.
    pub fn let_go(&mut self, key: (i32, i32)) -> bool {
        let Some(old) = self.chunks.remove(&key) else {
            return false;
        };
        for c in &old.cells {
            self.all.remove(c);
        }
        true
    }

    /// The chunks held.
    pub fn keys(&self) -> impl Iterator<Item = (i32, i32)> + '_ {
        self.chunks.keys().copied()
    }

    /// A chunk held.
    #[must_use]
    pub fn chunk(&self, key: (i32, i32)) -> Option<&CellChunk> {
        self.chunks.get(&key)
    }

    /// How many cells are held.
    #[must_use]
    pub fn len(&self) -> usize {
        self.all.len()
    }

    /// Nothing held.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.all.is_empty()
    }

    /// A cell's number for a point (m, map frame).
    #[must_use]
    pub fn cell_of(&self, p: [f32; 3]) -> [i32; 3] {
        let side = f64::from(self.side);
        [
            ((f64::from(p[0]) - self.origin[0]) / side).floor() as i32,
            ((f64::from(p[1]) - self.origin[1]) / side).floor() as i32,
            (f64::from(p[2]) / side).floor() as i32,
        ]
    }

    /// A cell's centre (m, map frame).
    #[must_use]
    pub fn centre(&self, c: [i32; 3]) -> [f32; 3] {
        let side = f64::from(self.side);
        [
            (self.origin[0] + (f64::from(c[0]) + 0.5) * side) as f32,
            (self.origin[1] + (f64::from(c[1]) + 0.5) * side) as f32,
            ((f64::from(c[2]) + 0.5) * side) as f32,
        ]
    }

    /// Whether the map holds something at `p` or within one cell of it: the lidar's cube
    /// there is the map's, not a moving thing's.
    #[must_use]
    pub fn explains(&self, p: [f32; 3]) -> bool {
        let [x, y, z] = self.cell_of(p);
        (-1..=1).any(|dx| {
            (-1..=1).any(|dy| (-1..=1).any(|dz| self.all.contains(&[x + dx, y + dy, z + dz])))
        })
    }

    /// Whether a cell is held.
    #[must_use]
    pub fn has(&self, c: [i32; 3]) -> bool {
        self.all.contains(&c)
    }
}

/// A height's colour (linear RGB): dark blue on the ground to a pale blue high up (Ben:
/// "blue cubes ... with lighter colours being higher").
#[must_use]
pub fn height_colour(z: f32) -> [f32; 3] {
    let t = ((z - LOW) / (HIGH - LOW)).clamp(0.0, 1.0);
    let low = [0.02, 0.10, 0.36];
    let high = [0.55, 0.80, 1.0];
    [0, 1, 2].map(|k| low[k] + (high[k] - low[k]) * t)
}

/// A mesh's corners: positions, normals and colours (linear RGBA), three a triangle.
pub type Faces = (Vec<[f32; 3]>, Vec<[f32; 3]>, Vec<[f32; 4]>);

/// The triangles of one chunk's cubes: positions (m, map frame), normals, colours (linear
/// RGBA). A face another cell of the map hides is left out; each face is shaded by its
/// side (the top brightest), each cube coloured by its height.
#[must_use]
pub fn faces(cells: &StaticCells, chunk: &CellChunk) -> Faces {
    const SIDES: [([i32; 3], f32); 6] = [
        ([0, 0, 1], 1.0),
        ([0, 0, -1], 0.45),
        ([1, 0, 0], 0.8),
        ([-1, 0, 0], 0.7),
        ([0, 1, 0], 0.75),
        ([0, -1, 0], 0.65),
    ];
    let (mut p, mut n, mut c) = (Vec::new(), Vec::new(), Vec::new());
    let half = cells.side * FILL / 2.0;
    for &cell in &chunk.cells {
        let at = cells.centre(cell);
        let colour = height_colour(at[2]);
        for (normal, shade) in SIDES {
            let next = [
                cell[0] + normal[0],
                cell[1] + normal[1],
                cell[2] + normal[2],
            ];
            if cells.has(next) {
                continue;
            }
            let nf = normal.map(|v| v as f32);
            for corner in face_corners(nf) {
                p.push([0, 1, 2].map(|k| at[k] + corner[k] * half));
                n.push(nf);
                c.push([colour[0] * shade, colour[1] * shade, colour[2] * shade, 1.0]);
            }
        }
    }
    (p, n, c)
}

/// The voxel map's heights above the road its colours span, m: the darkest at the road,
/// the palest from here up.
pub const VOXEL_HIGH: f32 = 4.0;
/// A voxel-map cube's look: its fill's and its edges' opacity. The fill is faint so the
/// cubes behind show through; the edges make a wall of same-coloured cubes read as cubes.
pub const VOXEL_FILL: f32 = 0.15;
pub const VOXEL_EDGE: f32 = 0.9;
/// The road's own cubes (the node's `ground` field): the same look, fainter.
pub const GROUND_FILL: f32 = 0.05;
pub const GROUND_EDGE: f32 = 0.3;

/// A voxel-map cube's colour (linear RGB) by its height above the road: the map's cells'
/// blues (Ben, 5 Dec: "blue cubes ... with lighter colours being higher"), over 0 to
/// [`VOXEL_HIGH`] m instead of the map's 14, and from a quarter up that ramp, so a cube on
/// the road still shows over the view's dark ground.
#[must_use]
pub fn voxel_colour(height: f32) -> [f32; 3] {
    let t = 0.25 + 0.75 * (height / VOXEL_HIGH).clamp(0.0, 1.0);
    height_colour(LOW + t * (HIGH - LOW))
}

/// One cube of the voxel map to draw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LodCube {
    /// Its centre (m, map frame; z its height above the road).
    pub at: [f32; 3],
    /// Its edge, m.
    pub size: f32,
    /// The road itself, not a thing on it.
    pub ground: bool,
    /// Not on the baked map (`/perception/voxel_map/new`): orange, [`NEW_COLOUR`].
    pub new: bool,
}

/// A new cube's colour (linear RGB): the lidar's orange (sRGB 1.0, 0.55, 0.1), as the
/// cubes the map doesn't explain.
pub const NEW_COLOUR: [f32; 3] = [1.0, 0.262, 0.010];

/// The voxel map as two meshes: see-through faces and their outlines.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shell {
    /// The faces (triangles): positions, normals, colours (linear RGBA, [`VOXEL_FILL`]).
    pub fill: Faces,
    /// The edges (line pieces, two corners each) and each corner's colour.
    pub edges: Vec<[f32; 3]>,
    pub edge_colours: Vec<[f32; 4]>,
    /// Cubes drawn: things on the road, and the road's own; of the things, those not on the
    /// baked map (orange).
    pub things: usize,
    pub new: usize,
    pub ground: usize,
    /// The road's cubes left out (SHOW GROUND off).
    pub ground_hidden: usize,
}

/// The voxel map's cubes (`/perception/voxel_map/lod`) as a [`Shell`]: each cube its own
/// size (a little smaller, [`FILL`], so neighbours show apart), coloured by its height
/// above the road ([`voxel_colour`]), or orange when new ([`NEW_COLOUR`]: not on the baked
/// map; the road is never new); a faint fill shaded by its side and a firmer outline, the
/// road's cubes fainter still, or left out with `show_ground` off.
#[must_use]
pub fn lod_shell(cubes: impl IntoIterator<Item = LodCube>, show_ground: bool) -> Shell {
    const SIDES: [([f32; 3], f32); 6] = [
        ([0.0, 0.0, 1.0], 1.0),
        ([0.0, 0.0, -1.0], 0.45),
        ([1.0, 0.0, 0.0], 0.8),
        ([-1.0, 0.0, 0.0], 0.7),
        ([0.0, 1.0, 0.0], 0.75),
        ([0.0, -1.0, 0.0], 0.65),
    ];
    let mut shell = Shell::default();
    for cube in cubes {
        if cube.ground && !show_ground {
            shell.ground_hidden += 1;
            continue;
        }
        let (fill, edge) = if cube.ground {
            shell.ground += 1;
            (GROUND_FILL, GROUND_EDGE)
        } else {
            shell.things += 1;
            (VOXEL_FILL, VOXEL_EDGE)
        };
        let colour = if cube.new && !cube.ground {
            shell.new += 1;
            NEW_COLOUR
        } else {
            voxel_colour(cube.at[2])
        };
        let half = cube.size * FILL / 2.0;
        let (p, n, c) = &mut shell.fill;
        for (normal, shade) in SIDES {
            for corner in face_corners(normal) {
                p.push([0, 1, 2].map(|k| cube.at[k] + corner[k] * half));
                n.push(normal);
                c.push([
                    colour[0] * shade,
                    colour[1] * shade,
                    colour[2] * shade,
                    fill,
                ]);
            }
        }
        // The outline a little paler than the fill, so it reads over its own faces.
        let line = colour.map(|v| v + (1.0 - v) * 0.3);
        let edges = wire_cubes([cube.at], cube.size * FILL);
        shell.edge_colours.extend(std::iter::repeat_n(
            [line[0], line[1], line[2], edge],
            edges.len(),
        ));
        shell.edges.extend(edges);
    }
    shell
}

/// A unit cube's face facing `normal`: two triangles, counter-clockwise seen from outside.
fn face_corners(normal: [f32; 3]) -> [[f32; 3]; 6] {
    // Two axes across the face, so that u x v = normal.
    let (u, v) = match normal {
        [0.0, 0.0, z] => ([z, 0.0, 0.0], [0.0, 1.0, 0.0]),
        [0.0, y, 0.0] => ([0.0, 0.0, y], [1.0, 0.0, 0.0]),
        [x, _, _] => ([0.0, x, 0.0], [0.0, 0.0, 1.0]),
    };
    let corner = |a: f32, b: f32| [0, 1, 2].map(|k| normal[k] + a * u[k] + b * v[k]);
    let (q0, q1, q2, q3) = (
        corner(-1.0, -1.0),
        corner(1.0, -1.0),
        corner(1.0, 1.0),
        corner(-1.0, 1.0),
    );
    [q0, q1, q2, q0, q2, q3]
}

/// Cubes lower than this (m over the ground) may be flat raised ground, and how near (m,
/// seen from above) a taller cube makes one stand: `debug_core::flat`'s rule, which the
/// developer window uses (0.45 m: over the campus's 0.30 m grass and kerb).
pub const FLAT_TOP: f32 = 0.45;
pub const FLAT_REACH: f32 = 0.5;

/// The lidar's cubes (centres, m, map frame) the map doesn't explain: what moved, or is
/// new since the map was made. Not the lidar's rings on the raised grass (Ben, 17 Nov and
/// 5 Dec: "No need for lidar rings"): a cube under [`FLAT_TOP`] with no taller cube within
/// [`FLAT_REACH`] is ground, as `debug_core::flat` says; a person's feet stand by their
/// legs.
pub fn dynamic(
    cells: &StaticCells,
    cubes: impl IntoIterator<Item = [f32; 3]>,
) -> impl Iterator<Item = [f32; 3]> {
    let cubes: Vec<[f32; 3]> = cubes.into_iter().collect();
    let square = |x: f32, y: f32| {
        (
            (x / FLAT_REACH).floor() as i32,
            (y / FLAT_REACH).floor() as i32,
        )
    };
    let mut tall: BTreeMap<(i32, i32), Vec<[f32; 2]>> = BTreeMap::new();
    for c in cubes.iter().filter(|c| c[2] >= FLAT_TOP) {
        tall.entry(square(c[0], c[1]))
            .or_default()
            .push([c[0], c[1]]);
    }
    let stands = move |c: &[f32; 3]| {
        if c[2] >= FLAT_TOP {
            return true;
        }
        let (i, j) = square(c[0], c[1]);
        (-1..=1)
            .flat_map(|di| (-1..=1).map(move |dj| (i + di, j + dj)))
            .filter_map(|k| tall.get(&k))
            .flatten()
            .any(|q| (q[0] - c[0]).hypot(q[1] - c[1]) <= FLAT_REACH)
    };
    let moving: Vec<[f32; 3]> = cubes
        .into_iter()
        .filter(|c| stands(c) && !cells.explains(*c))
        .collect();
    moving.into_iter()
}

/// Cubes of side `side` round each centre, as line pieces: 12 edges, 24 points a cube.
#[must_use]
pub fn wire_cubes(centres: impl IntoIterator<Item = [f32; 3]>, side: f32) -> Vec<[f32; 3]> {
    let h = side / 2.0;
    let mut out = Vec::new();
    for c in centres {
        let at = |x: f32, y: f32, z: f32| [c[0] + x * h, c[1] + y * h, c[2] + z * h];
        for s in [-1.0, 1.0] {
            for t in [-1.0, 1.0] {
                out.extend([at(-1.0, s, t), at(1.0, s, t)]);
                out.extend([at(s, -1.0, t), at(s, 1.0, t)]);
                out.extend([at(s, t, -1.0), at(s, t, 1.0)]);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn file_of(cells: &[[u8; 2]], zs: &[i16]) -> Vec<u8> {
        let mut out = b"AAVC\x01\0\0\0".to_vec();
        out.extend(1.0_f32.to_le_bytes());
        out.extend((cells.len() as u32).to_le_bytes());
        for (xy, z) in cells.iter().zip(zs) {
            out.extend([xy[0], xy[1]]);
            out.extend(z.to_le_bytes());
        }
        out
    }

    #[test]
    fn a_file_reads_into_map_wide_cells() {
        let bytes = file_of(&[[0, 0], [63, 5]], &[0, -2]);
        let chunk = read(&bytes, (2, -1), 64.0).unwrap();
        assert_eq!(chunk.side, 1.0);
        assert_eq!(chunk.cells, vec![[128, -64, 0], [191, -59, -2]]);
        assert!(read(b"nope", (0, 0), 64.0).is_err());
        let mut newer = bytes.clone();
        newer[4] = 2;
        assert!(read(&newer, (0, 0), 64.0)
            .unwrap_err()
            .contains("version 2"));
        assert!(read(&bytes[..20], (0, 0), 64.0).is_err(), "cut short");
    }

    fn held() -> StaticCells {
        let mut cells = StaticCells::new([-900.0, -900.0]);
        let bytes = file_of(&[[10, 10], [10, 11], [10, 12]], &[2, 2, 2]);
        cells.insert((14, 14), read(&bytes, (14, 14), 64.0).unwrap());
        cells
    }

    #[test]
    fn a_cube_by_a_wall_is_the_maps_and_one_further_out_is_not() {
        let cells = held();
        // Chunk (14, 14) starts at -900 + 14 * 64 = -4 m: cell 10 is -4 + 906..: x 6 to 7.
        let wall = cells.centre([14 * 64 + 10, 14 * 64 + 11, 2]);
        assert_eq!(wall, [6.5, 7.5, 2.5]);
        assert!(cells.explains(wall));
        assert!(cells.explains([7.9, 7.5, 2.4]), "one cell beside it");
        assert!(!cells.explains([9.2, 7.5, 2.4]), "two cells off");
        assert!(!cells.explains([6.5, 7.5, 0.2]), "under it, by the ground");
        let moved: Vec<[f32; 3]> = dynamic(&cells, [wall, [20.0, 0.0, 0.5]]).collect();
        assert_eq!(moved, vec![[20.0, 0.0, 0.5]]);
    }

    #[test]
    fn a_chunk_let_go_explains_nothing() {
        let mut cells = held();
        assert_eq!(cells.len(), 3);
        assert!(cells.let_go((14, 14)));
        assert!(!cells.let_go((14, 14)));
        assert!(cells.is_empty() && !cells.explains([6.5, 7.5, 2.5]));
    }

    #[test]
    fn hidden_faces_are_left_out_and_higher_is_lighter() {
        let cells = held();
        let chunk = cells.chunk((14, 14)).unwrap().clone();
        let (p, n, c) = faces(&cells, &chunk);
        // Three cubes in a row: 18 faces, 4 hidden between them: 14 faces of 6 corners.
        assert_eq!(p.len(), 14 * 6);
        assert_eq!((n.len(), c.len()), (p.len(), p.len()));
        let low = height_colour(0.5);
        let high = height_colour(10.0);
        assert!(high.iter().sum::<f32>() > low.iter().sum::<f32>());
        assert!(low[2] > low[0] && high[2] >= high[0], "blue");
    }

    #[test]
    fn each_face_turns_outwards() {
        for normal in [
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.0],
        ] {
            let t = face_corners(normal);
            let (a, b, c) = (t[0], t[1], t[2]);
            let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let cross = [
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0],
            ];
            let dot: f32 = (0..3).map(|k| cross[k] * normal[k]).sum();
            assert!(dot > 0.0, "{normal:?}");
        }
    }

    #[test]
    fn a_wire_cube_has_twelve_edges() {
        let lines = wire_cubes([[0.0, 0.0, 0.0]], 0.5);
        assert_eq!(lines.len(), 24);
        assert!(lines.iter().all(|p| p.iter().all(|v| v.abs() == 0.25)));
    }

    #[test]
    fn the_lidars_rings_on_raised_grass_are_not_moving_things() {
        let cells = StaticCells::new([0.0, 0.0]);
        // A ring on the 0.3 m grass, far from anything taller: ground.
        let ring: Vec<[f32; 3]> = (0..36)
            .map(|k| {
                let a = k as f32 * 10f32.to_radians();
                [8.0 * a.cos(), 8.0 * a.sin(), 0.375]
            })
            .collect();
        assert_eq!(dynamic(&cells, ring.clone()).count(), 0);
        // A person beside it: the legs stand, and so do the feet beside them.
        let person = [[8.0, 0.0, 0.375], [8.0, 0.0, 0.875], [8.0, 0.0, 1.375]];
        let seen: Vec<[f32; 3]> = dynamic(&cells, ring.into_iter().chain(person)).collect();
        assert_eq!(
            seen.len(),
            4,
            "the person's three, the ring's cube at their feet: {seen:?}"
        );
    }

    #[test]
    fn the_voxel_maps_cubes_are_whole_their_own_size_outlined_and_see_through() {
        let big = LodCube {
            at: [0.0, 0.0, 1.0],
            size: 2.0,
            ground: false,
            new: false,
        };
        let small = LodCube {
            at: [5.0, 0.0, 0.0],
            size: 0.25,
            ground: false,
            new: false,
        };
        let shell = lod_shell([big, small], true);
        let (p, n, c) = &shell.fill;
        assert_eq!(p.len(), 2 * 36, "six faces of two triangles each");
        assert_eq!(n.len(), p.len());
        let reach = p[..36].iter().map(|q| q[0].abs()).fold(0.0f32, f32::max);
        assert!((reach - 0.9).abs() < 1e-6, "2 m with FILL: {reach}");
        let top = p[..36].iter().map(|q| q[2]).fold(f32::MIN, f32::max);
        assert!((top - 1.9).abs() < 1e-6);
        let small_reach = p[36..]
            .iter()
            .map(|q| (q[0] - 5.0).abs())
            .fold(0.0f32, f32::max);
        assert!((small_reach - 0.1125).abs() < 1e-6);
        // The top face unshaded: the height's colour, see-through.
        let [r, g, b] = voxel_colour(1.0);
        assert_eq!(c[0], [r, g, b, VOXEL_FILL]);
        // Twelve edges a cube, two corners each, firm.
        assert_eq!(shell.edges.len(), 2 * 24);
        assert_eq!(shell.edge_colours.len(), shell.edges.len());
        assert!(shell.edge_colours.iter().all(|c| c[3] == VOXEL_EDGE));
        assert_eq!((shell.things, shell.ground, shell.ground_hidden), (2, 0, 0));
    }

    #[test]
    fn the_voxel_maps_colour_is_blue_and_lighter_the_higher() {
        let ramp: Vec<[f32; 3]> = [0.0, 0.5, 1.0, 2.0, 4.0]
            .into_iter()
            .map(voxel_colour)
            .collect();
        for pair in ramp.windows(2) {
            assert!(
                pair[1].iter().sum::<f32>() > pair[0].iter().sum::<f32>(),
                "lighter higher: {pair:?}"
            );
        }
        assert!(
            ramp.iter().all(|[r, g, b]| b >= g && g >= r),
            "blue: {ramp:?}"
        );
        assert_eq!(
            voxel_colour(-1.0),
            voxel_colour(0.0),
            "under the road: the road's"
        );
        assert_eq!(voxel_colour(9.0), voxel_colour(VOXEL_HIGH));
        // The road's colour still shows over the dark ground, the high end is the map's.
        assert!(voxel_colour(0.0)[2] > height_colour(0.0)[2]);
        assert_eq!(voxel_colour(VOXEL_HIGH), height_colour(HIGH));
    }

    #[test]
    fn a_cube_not_on_the_baked_map_is_orange_and_the_road_never_is() {
        let post = LodCube {
            at: [2.0, 0.0, 0.625],
            size: 0.25,
            ground: false,
            new: true,
        };
        let road = LodCube {
            at: [1.0, 0.0, 0.125],
            ground: true,
            ..post
        };
        let shell = lod_shell([post, road], true);
        assert_eq!((shell.things, shell.new, shell.ground), (1, 1, 1));
        let [r, g, b] = NEW_COLOUR;
        assert_eq!(
            shell.fill.2[0],
            [r, g, b, VOXEL_FILL],
            "the top face, orange"
        );
        let old = lod_shell([LodCube { new: false, ..post }], true);
        assert_eq!(old.new, 0);
        assert_ne!(old.fill.2[0][..3], NEW_COLOUR);
        // The road's faces after the post's 36: blue, though marked new.
        assert_ne!(shell.fill.2[36][..3], NEW_COLOUR);
    }

    #[test]
    fn the_road_is_fainter_and_show_ground_leaves_it_out() {
        let road = LodCube {
            at: [1.0, 0.0, 0.125],
            size: 0.25,
            ground: true,
            new: false,
        };
        let post = LodCube {
            at: [2.0, 0.0, 0.625],
            size: 0.25,
            ground: false,
            new: false,
        };
        let shown = lod_shell([road, post], true);
        assert_eq!((shown.things, shown.ground, shown.ground_hidden), (1, 1, 0));
        assert_eq!(shown.fill.2[0][3], GROUND_FILL);
        assert_eq!(shown.edge_colours[0][3], GROUND_EDGE);
        const { assert!(GROUND_FILL < VOXEL_FILL && GROUND_EDGE < VOXEL_EDGE) };
        let hidden = lod_shell([road, post], false);
        assert_eq!(
            (hidden.things, hidden.ground, hidden.ground_hidden),
            (1, 0, 1)
        );
        assert_eq!(hidden.fill.0.len(), 36, "the post only");
        assert!(hidden.edge_colours.iter().all(|c| c[3] == VOXEL_EDGE));
    }
}
