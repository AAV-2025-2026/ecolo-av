//! How a map view looks (Ben, 5 Dec: "we should identify what way is north on the map";
//! "a 2.5D map for the screen"): flat and north up (the default), or tilted with the
//! buildings as low blocks; north up or the car's way up. No Bevy, no egui, tested; the
//! browser's MAP view and the developer window's map both draw from it.
//!
//! | Part | What |
//! |---|---|
//! | [`MapLook`] | 2D or 2.5D, north up or car up; from the page's `#map=2.5d&map-up=car` |
//! | [`Tilt`] | the map onto the screen: an orthographic camera tilted [`TILT_DEG`] from straight down. A ground point and a roof point both land by one affine map, so every flat layer keeps its shape |
//! | [`Building`], [`buildings_from_yaml`] | the buildings' footprints and heights, from RavenTiles' `objects/<i>_<j>.yaml` |
//! | [`back_to_front`], [`faces`] | Ben's painter's order: each building by its nearest base point to the viewer, far first; in each, its walls that face the viewer, then its roof |
//! | [`hides_car`] | a building in front of the car that covers the circle round it: drawn see-through, so the car and its lane always show |
//! | [`block_mesh`], [`triangulate`] | the blocks as one mesh, for a GPU with a depth buffer (the browser) |
//! | [`scale_bar`] | a 1-2-5 bar's length |
//!
//! The map frame is ENU at the campus's datum (`tools/campus_world.py` projects with
//! `geodetic_to_enu`): +y is true north there, and the meridians turn less than 0.01
//! degrees across the 1.6 km campus. So north is the map's +y; no grid convergence.

use serde::Deserialize;

/// How far the 2.5D camera tilts from straight down, degrees.
pub const TILT_DEG: f64 = 50.0;
/// The see-through circle round the car, screen pixels (Ben: "a circle around it").
pub const SEE_THROUGH_PX: f64 = 40.0;
/// The blocks are this share of a building's real height: low, so they never hide a
/// whole street, tall enough to read as buildings.
pub const BLOCK_SHARE: f64 = 0.5;
/// The lowest block, m.
pub const BLOCK_LEAST: f64 = 3.0;
/// A building of unknown height is taken as this tall, m (two storeys).
pub const UNKNOWN_HEIGHT: f64 = 7.0;

/// Flat or tilted.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    /// Straight down (the default).
    #[default]
    TopDown,
    /// Tilted [`TILT_DEG`]: the buildings as blocks.
    Tilted,
}

/// What points up the screen.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Up {
    /// North (the default).
    #[default]
    North,
    /// The car's way.
    Car,
}

/// How a map view looks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MapLook {
    pub mode: Mode,
    pub up: Up,
}

impl MapLook {
    /// From the page's `map=` (`2d` or `2.5d`) and `map-up=` (`north` or `car`); anything
    /// else leaves the default.
    #[must_use]
    pub fn from_page(map: Option<&str>, up: Option<&str>) -> Self {
        let mode = match map.map(str::to_ascii_lowercase).as_deref() {
            Some("2.5d" | "25d" | "tilted" | "3d") => Mode::Tilted,
            _ => Mode::TopDown,
        };
        let up = match up.map(str::to_ascii_lowercase).as_deref() {
            Some("car" | "heading") => Up::Car,
            _ => Up::North,
        };
        Self { mode, up }
    }

    /// The tilt from straight down, radians.
    #[must_use]
    pub fn tilt(self) -> f64 {
        match self.mode {
            Mode::TopDown => 0.0,
            Mode::Tilted => TILT_DEG.to_radians(),
        }
    }

    /// The map direction (radians from east) that points up the screen.
    #[must_use]
    pub fn up_angle(self, car_yaw: f64) -> f64 {
        match self.up {
            Up::North => std::f64::consts::FRAC_PI_2,
            Up::Car => car_yaw,
        }
    }

    /// The tilted camera for this look: `centre` (map, m) at `screen_centre` (pixels, y
    /// down), `px_per_m` across the screen.
    #[must_use]
    pub fn camera(
        self,
        centre: [f64; 2],
        car_yaw: f64,
        px_per_m: f64,
        screen_centre: [f64; 2],
    ) -> Tilt {
        Tilt {
            centre,
            up: self.up_angle(car_yaw),
            tilt: self.tilt(),
            px_per_m,
            screen_centre,
        }
    }
}

/// An orthographic camera over the map, tilted `tilt` from straight down, `up` (a map
/// direction, radians from east) pointing up the screen. Screen pixels, y down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tilt {
    /// The map point at `screen_centre`, m.
    pub centre: [f64; 2],
    /// The map direction up the screen, radians from east.
    pub up: f64,
    /// From straight down, radians.
    pub tilt: f64,
    /// Pixels per metre, across the screen.
    pub px_per_m: f64,
    /// Where `centre` is drawn.
    pub screen_centre: [f64; 2],
}

impl Tilt {
    /// The map's directions to the screen's right and up (unit, map frame).
    fn axes(&self) -> ([f64; 2], [f64; 2]) {
        let (s, c) = self.up.sin_cos();
        ([s, -c], [c, s])
    }

    /// A map point `z` m up, on the screen.
    #[must_use]
    pub fn project(&self, p: [f64; 2], z: f64) -> [f64; 2] {
        let (right, fwd) = self.axes();
        let d = [p[0] - self.centre[0], p[1] - self.centre[1]];
        let k = self.px_per_m;
        let across = (d[0] * right[0] + d[1] * right[1]) * k;
        let along = (d[0] * fwd[0] + d[1] * fwd[1]) * k * self.tilt.cos() + z * k * self.tilt.sin();
        [
            self.screen_centre[0] + across,
            self.screen_centre[1] - along,
        ]
    }

    /// The ground point under a screen point (the opposite of [`Tilt::project`] at z 0).
    #[must_use]
    pub fn ground(&self, s: [f64; 2]) -> [f64; 2] {
        let d = self.ground_delta([s[0] - self.screen_centre[0], s[1] - self.screen_centre[1]]);
        [self.centre[0] + d[0], self.centre[1] + d[1]]
    }

    /// How far the ground moves (map, m) for a move of `ds` pixels on the screen.
    #[must_use]
    pub fn ground_delta(&self, ds: [f64; 2]) -> [f64; 2] {
        let (right, fwd) = self.axes();
        let k = self.px_per_m.max(1e-9);
        let across = ds[0] / k;
        let along = -ds[1] / (k * self.tilt.cos().max(1e-3));
        [
            across * right[0] + along * fwd[0],
            across * right[1] + along * fwd[1],
        ]
    }

    /// How far a ground point is from the viewer, along the view (m; larger is farther).
    #[must_use]
    pub fn depth(&self, p: [f64; 2]) -> f64 {
        let (_, fwd) = self.axes();
        (p[0] - self.centre[0]) * fwd[0] + (p[1] - self.centre[1]) * fwd[1]
    }

    /// North (the map's +y) on the screen: a unit direction, y down.
    #[must_use]
    pub fn north(&self) -> [f64; 2] {
        let a = self.project(self.centre, 0.0);
        let b = self.project([self.centre[0], self.centre[1] + 1.0], 0.0);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let n = dx.hypot(dy).max(1e-12);
        [dx / n, dy / n]
    }

    /// Whether the camera looks straight down (no walls show).
    #[must_use]
    pub fn flat(&self) -> bool {
        self.tilt.abs() < 1e-3
    }
}

/// A building: its footprint (open, anticlockwise) and its real height.
#[derive(Clone, Debug, PartialEq)]
pub struct Building {
    /// The same building in two chunks has one id.
    pub id: u64,
    /// Its outline, m, map frame: open (the first point not repeated), anticlockwise.
    pub ring: Vec<[f64; 2]>,
    /// How tall, m.
    pub height: f64,
}

impl Building {
    /// A building from a ring (closed or open, either way round).
    #[must_use]
    pub fn new(id: u64, ring: &[[f64; 2]], height: Option<f64>) -> Option<Self> {
        let mut ring = ring.to_vec();
        if ring.len() > 1 && ring.first() == ring.last() {
            ring.pop();
        }
        ring.dedup();
        if ring.len() < 3 {
            return None;
        }
        if signed_area(&ring) < 0.0 {
            ring.reverse();
        }
        Some(Self {
            id,
            ring,
            height: height
                .filter(|h| h.is_finite() && *h > 0.0)
                .unwrap_or(UNKNOWN_HEIGHT),
        })
    }

    /// Its block's height: [`BLOCK_SHARE`] of the real one, at least [`BLOCK_LEAST`].
    #[must_use]
    pub fn block(&self) -> f64 {
        (self.height * BLOCK_SHARE).max(BLOCK_LEAST)
    }

    /// Its nearest base point's depth (Ben's painter's key).
    #[must_use]
    pub fn nearest(&self, tilt: &Tilt) -> f64 {
        self.ring
            .iter()
            .map(|p| tilt.depth(*p))
            .fold(f64::INFINITY, f64::min)
    }
}

/// The ring's area, positive anticlockwise.
#[must_use]
pub fn signed_area(ring: &[[f64; 2]]) -> f64 {
    let n = ring.len();
    (0..n)
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        / 2.0
}

#[derive(Deserialize)]
struct ObjectsFile {
    #[serde(default)]
    objects: Vec<ObjectRow>,
}

#[derive(Deserialize)]
struct ObjectRow {
    id: u64,
    class: String,
    ring: Vec<[f64; 2]>,
    #[serde(default)]
    height_m: Option<f64>,
}

/// The buildings in one RavenTiles objects file (`chunks/objects/<i>_<j>.yaml`); trees,
/// fences and the rest left out.
///
/// # Errors
///
/// Why, in words, when the text is not an objects file.
pub fn buildings_from_yaml(text: &str) -> Result<Vec<Building>, String> {
    let file: ObjectsFile = serde_saphyr::from_str(text).map_err(|e| e.to_string())?;
    Ok(file
        .objects
        .into_iter()
        .filter(|o| o.class == "building")
        .filter_map(|o| Building::new(o.id, &o.ring, o.height_m))
        .collect())
}

/// The buildings' indices in Ben's painter's order: by each one's nearest base point to
/// the viewer, the farthest first.
#[must_use]
pub fn back_to_front(buildings: &[&Building], tilt: &Tilt) -> Vec<usize> {
    let mut keyed: Vec<(f64, usize)> = buildings
        .iter()
        .enumerate()
        .map(|(i, b)| (b.nearest(tilt), i))
        .collect();
    keyed.sort_by(|a, b| b.0.total_cmp(&a.0));
    keyed.into_iter().map(|(_, i)| i).collect()
}

/// One face of a block on the screen.
#[derive(Clone, Debug, PartialEq)]
pub struct Face {
    /// Its corners on the screen, pixels.
    pub points: Vec<[f64; 2]>,
    /// The roof (its triangles in `roof`), or a wall.
    pub roof: Option<Vec<[usize; 3]>>,
    /// How lit, 0 to 1: walls by the way they face, the roof 1.
    pub light: f64,
}

/// Where the light comes from on the walls (map frame, unit): the north-west, as on maps.
const LIGHT_FROM: [f64; 2] = [-0.6, 0.8];

/// A wall's light, by the way it faces (its outward normal).
fn wall_light(normal: [f64; 2]) -> f64 {
    let d = normal[0] * LIGHT_FROM[0] + normal[1] * LIGHT_FROM[1];
    0.55 + 0.3 * d.max(0.0)
}

/// A block's faces, in the order to paint them: the walls that face the viewer (far
/// first), then the roof. Looking straight down, only the roof.
#[must_use]
pub fn faces(b: &Building, tilt: &Tilt) -> Vec<Face> {
    let h = b.block();
    let n = b.ring.len();
    let mut walls: Vec<(f64, Face)> = Vec::new();
    if !tilt.flat() {
        let (_, fwd) = tilt.axes();
        for i in 0..n {
            let (a, c) = (b.ring[i], b.ring[(i + 1) % n]);
            // Anticlockwise: the outside is on the right of a -> c.
            let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
            let len = dx.hypot(dy);
            if len < 1e-6 {
                continue;
            }
            let normal = [dy / len, -dx / len];
            // It faces the viewer if it faces back along the view (edge on: no).
            if normal[0] * fwd[0] + normal[1] * fwd[1] > -1e-9 {
                continue;
            }
            let mid = [(a[0] + c[0]) / 2.0, (a[1] + c[1]) / 2.0];
            walls.push((
                tilt.depth(mid),
                Face {
                    points: vec![
                        tilt.project(a, 0.0),
                        tilt.project(c, 0.0),
                        tilt.project(c, h),
                        tilt.project(a, h),
                    ],
                    roof: None,
                    light: wall_light(normal),
                },
            ));
        }
    }
    walls.sort_by(|x, y| y.0.total_cmp(&x.0));
    let mut out: Vec<Face> = walls.into_iter().map(|(_, f)| f).collect();
    out.push(Face {
        points: b.ring.iter().map(|p| tilt.project(*p, h)).collect(),
        roof: Some(triangulate(&b.ring)),
        light: 1.0,
    });
    out
}

/// Whether a block covers the circle of `radius` pixels round the car on the screen and
/// stands in front of it: drawn see-through then (Ben's circle).
#[must_use]
pub fn hides_car(b: &Building, tilt: &Tilt, car: [f64; 2], radius: f64) -> bool {
    if b.nearest(tilt) >= tilt.depth(car) {
        return false;
    }
    let at = tilt.project(car, 0.0);
    let h = b.block();
    let base: Vec<[f64; 2]> = b.ring.iter().map(|p| tilt.project(*p, 0.0)).collect();
    let top: Vec<[f64; 2]> = b.ring.iter().map(|p| tilt.project(*p, h)).collect();
    if inside(&base, at) || inside(&top, at) {
        return true;
    }
    let n = base.len();
    (0..n).any(|i| {
        let j = (i + 1) % n;
        // The block's outline: base, top, and each corner's upright.
        [(base[i], base[j]), (top[i], top[j]), (base[i], top[i])]
            .iter()
            .any(|&(p, q)| to_segment(at, p, q) <= radius)
            || inside(&[base[i], base[j], top[j], top[i]], at)
    })
}

/// Whether a point is inside a polygon (even-odd).
#[must_use]
pub fn inside(poly: &[[f64; 2]], p: [f64; 2]) -> bool {
    let n = poly.len();
    let mut odd = false;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + n - 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if p[0] < x {
                odd = !odd;
            }
        }
    }
    odd
}

/// The distance from `p` to the segment `a`-`b`.
fn to_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
}

/// A simple polygon (anticlockwise, open) cut into triangles by ear clipping: indices
/// into the ring, each triangle anticlockwise. A ring that won't cut (it crosses itself)
/// falls back to a fan.
#[must_use]
pub fn triangulate(ring: &[[f64; 2]]) -> Vec<[usize; 3]> {
    let n = ring.len();
    if n < 3 {
        return Vec::new();
    }
    let mut left: Vec<usize> = (0..n).collect();
    let mut out = Vec::with_capacity(n - 2);
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut guard = 0;
    while left.len() > 3 && guard < n * n {
        guard += 1;
        let m = left.len();
        let ear = (0..m).find(|&i| {
            let (a, b, c) = (
                ring[left[(i + m - 1) % m]],
                ring[left[i]],
                ring[left[(i + 1) % m]],
            );
            if cross(a, b, c) <= 1e-12 {
                return false;
            }
            !left.iter().any(|&k| {
                let p = ring[k];
                p != a
                    && p != b
                    && p != c
                    && cross(a, b, p) >= 0.0
                    && cross(b, c, p) >= 0.0
                    && cross(c, a, p) >= 0.0
            })
        });
        match ear {
            Some(i) => {
                out.push([left[(i + m - 1) % m], left[i], left[(i + 1) % m]]);
                left.remove(i);
            }
            None => break,
        }
    }
    if left.len() == 3 {
        out.push([left[0], left[1], left[2]]);
    } else {
        // Crossed or degenerate: a fan over what is left.
        out.extend((1..left.len() - 1).map(|i| [left[0], left[i], left[i + 1]]));
    }
    out
}

/// The blocks as one mesh (map frame, z up): positions, colours (linear RGBA) and
/// triangle indices. The walls are lit by the way they face; the depth buffer orders them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BlockMesh {
    pub positions: Vec<[f32; 3]>,
    pub colours: Vec<[f32; 4]>,
    pub indices: Vec<u32>,
}

/// The roofs' colour (sRGB 0-1): a warm grey that reads over the map's dark roads.
pub const ROOF_RGB: [f64; 3] = [0.62, 0.59, 0.54];

/// A wall's colour at `light`.
#[must_use]
pub fn shade(light: f64) -> [f64; 3] {
    ROOF_RGB.map(|c| c * light)
}

/// Every building's block in one mesh.
#[must_use]
pub fn block_mesh<'a>(buildings: impl IntoIterator<Item = &'a Building>) -> BlockMesh {
    let mut m = BlockMesh::default();
    let srgb_to_linear = |c: f64| {
        if c <= 0.04045 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    };
    let colour = |rgb: [f64; 3]| {
        let [r, g, b] = rgb.map(srgb_to_linear);
        [r as f32, g as f32, b as f32, 1.0]
    };
    for b in buildings {
        let h = b.block() as f32;
        let n = b.ring.len();
        for i in 0..n {
            let (a, c) = (b.ring[i], b.ring[(i + 1) % n]);
            let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
            let len = dx.hypot(dy);
            if len < 1e-6 {
                continue;
            }
            let rgb = colour(shade(wall_light([dy / len, -dx / len])));
            let at = m.positions.len() as u32;
            let (a, c) = ([a[0] as f32, a[1] as f32], [c[0] as f32, c[1] as f32]);
            m.positions.extend([
                [a[0], a[1], 0.0],
                [c[0], c[1], 0.0],
                [c[0], c[1], h],
                [a[0], a[1], h],
            ]);
            m.colours.extend([rgb; 4]);
            m.indices.extend([at, at + 1, at + 2, at, at + 2, at + 3]);
        }
        let at = m.positions.len() as u32;
        let rgb = colour(ROOF_RGB);
        m.positions
            .extend(b.ring.iter().map(|p| [p[0] as f32, p[1] as f32, h]));
        m.colours.extend(std::iter::repeat_n(rgb, n));
        for [i, j, k] in triangulate(&b.ring) {
            m.indices
                .extend([at + i as u32, at + j as u32, at + k as u32]);
        }
    }
    m
}

/// A scale bar at most `most_px` long: its metres (1, 2 or 5 times a power of ten) and
/// its pixels. `None` if not even a centimetre fits.
#[must_use]
pub fn scale_bar(px_per_m: f64, most_px: f64) -> Option<(f64, f64)> {
    if !(px_per_m > 0.0 && most_px > 0.0) {
        return None;
    }
    let limit = most_px / px_per_m;
    let power = 10f64.powf(limit.log10().floor());
    let metres = [5.0, 2.0, 1.0]
        .into_iter()
        .map(|f| f * power)
        .find(|m| *m <= limit)?;
    (metres >= 0.01).then_some((metres, metres * px_per_m))
}

/// A scale bar's words: "50 m", "2 km", "20 cm".
#[must_use]
pub fn length_words(metres: f64) -> String {
    if metres >= 1000.0 {
        format!("{} km", metres / 1000.0)
    } else if metres >= 1.0 {
        format!("{metres} m")
    } else {
        format!("{:.0} cm", metres * 100.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn flat() -> Tilt {
        MapLook::default().camera([10.0, 20.0], 0.0, 2.0, [100.0, 50.0])
    }

    fn tilted() -> Tilt {
        MapLook {
            mode: Mode::Tilted,
            up: Up::North,
        }
        .camera([0.0, 0.0], 0.0, 2.0, [100.0, 100.0])
    }

    fn close(a: [f64; 2], b: [f64; 2]) -> bool {
        (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9
    }

    #[test]
    fn the_page_picks_the_look() {
        assert_eq!(MapLook::from_page(None, None), MapLook::default());
        let l = MapLook::from_page(Some("2.5d"), Some("car"));
        assert_eq!((l.mode, l.up), (Mode::Tilted, Up::Car));
        assert_eq!(
            MapLook::from_page(Some("2D"), Some("x")).mode,
            Mode::TopDown
        );
    }

    #[test]
    fn flat_and_north_up_is_the_plain_map() {
        let t = flat();
        // As map-core's View: x right, north up, k pixels a metre.
        assert!(close(t.project([10.0, 20.0], 0.0), [100.0, 50.0]));
        assert!(close(t.project([13.0, 21.0], 0.0), [106.0, 48.0]));
        // Height doesn't show looking straight down.
        assert!(close(t.project([13.0, 21.0], 30.0), [106.0, 48.0]));
        assert!(close(t.north(), [0.0, -1.0]));
        assert!(t.flat());
    }

    #[test]
    fn ground_undoes_project() {
        for look in [
            MapLook::default(),
            MapLook {
                mode: Mode::Tilted,
                up: Up::Car,
            },
        ] {
            let t = look.camera([5.0, -3.0], 0.7, 3.0, [200.0, 150.0]);
            let p = [17.0, 4.5];
            assert!(close(t.ground(t.project(p, 0.0)), p));
        }
    }

    #[test]
    fn tilted_squashes_the_ground_and_lifts_the_roofs() {
        let t = tilted();
        let c = TILT_DEG.to_radians().cos();
        let s = TILT_DEG.to_radians().sin();
        // 10 m north: 20 px * cos(tilt) up; across is unchanged.
        assert!(close(
            t.project([0.0, 10.0], 0.0),
            [100.0, 100.0 - 20.0 * c]
        ));
        assert!(close(t.project([10.0, 0.0], 0.0), [120.0, 100.0]));
        // 10 m up: 20 px * sin(tilt) up.
        assert!(close(
            t.project([0.0, 0.0], 10.0),
            [100.0, 100.0 - 20.0 * s]
        ));
        // North still straight up the screen.
        assert!(close(t.north(), [0.0, -1.0]));
    }

    #[test]
    fn car_up_turns_north_with_the_car() {
        // The car heading east: east is up the screen, so north points left.
        let t = MapLook {
            mode: Mode::TopDown,
            up: Up::Car,
        }
        .camera([0.0, 0.0], 0.0, 1.0, [0.0, 0.0]);
        assert!(close(t.north(), [-1.0, 0.0]));
        // Heading north: north up again.
        let t = MapLook {
            mode: Mode::Tilted,
            up: Up::Car,
        }
        .camera([0.0, 0.0], FRAC_PI_2, 1.0, [0.0, 0.0]);
        assert!(close(t.north(), [0.0, -1.0]));
    }

    #[test]
    fn rings_are_tidied_anticlockwise() {
        let cw = [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
        let b = Building::new(1, &cw, Some(10.0)).unwrap();
        assert_eq!(b.ring.len(), 4);
        assert!(signed_area(&b.ring) > 0.0);
        assert_eq!(b.block(), 5.0);
        assert_eq!(Building::new(2, &cw, None).unwrap().height, UNKNOWN_HEIGHT);
        assert!(Building::new(3, &[[0.0, 0.0], [1.0, 1.0]], None).is_none());
        // Low ones still show as blocks.
        assert_eq!(
            Building::new(4, &cw, Some(1.5)).unwrap().block(),
            BLOCK_LEAST
        );
    }

    #[test]
    fn only_the_buildings_are_read() {
        let text = "version: 1\nobjects:\n- id: 7\n  class: building\n  ring:\n  - [0, 0]\n  - [4, 0]\n  - [4, 3]\n  - [0, 0]\n  height_m: 14.4\n  source: map\n- id: 8\n  class: tree\n  ring:\n  - [0, 0]\n  - [1, 0]\n  - [1, 1]\n";
        let b = buildings_from_yaml(text).unwrap();
        assert_eq!(b.len(), 1);
        assert_eq!((b[0].id, b[0].height), (7, 14.4));
        assert!(buildings_from_yaml("objects: 3").is_err());
        assert!(buildings_from_yaml("version: 1\n").unwrap().is_empty());
    }

    fn square(id: u64, x: f64, y: f64) -> Building {
        Building::new(
            id,
            &[[x, y], [x + 10.0, y], [x + 10.0, y + 10.0], [x, y + 10.0]],
            Some(14.0),
        )
        .unwrap()
    }

    #[test]
    fn far_buildings_are_painted_first() {
        // North up and tilted: the viewer is to the south, so north is far.
        let t = tilted();
        let (near, far, middle) = (
            square(1, 0.0, -50.0),
            square(2, 0.0, 50.0),
            square(3, 30.0, 0.0),
        );
        let order = back_to_front(&[&near, &far, &middle], &t);
        assert_eq!(order, vec![1, 2, 0]);
        // Car up, heading south: the viewer is to the north, so it turns round.
        let t = MapLook {
            mode: Mode::Tilted,
            up: Up::Car,
        }
        .camera([0.0, 0.0], -FRAC_PI_2, 2.0, [0.0, 0.0]);
        assert_eq!(back_to_front(&[&near, &far, &middle], &t), vec![0, 2, 1]);
    }

    #[test]
    fn a_block_shows_its_near_walls_then_its_roof() {
        let t = tilted();
        let f = faces(&square(1, 0.0, 0.0), &t);
        // Looking north: only the south wall faces the viewer, then the roof.
        assert_eq!(f.len(), 2);
        assert!(f[0].roof.is_none());
        assert_eq!(f[1].roof.as_ref().map(Vec::len), Some(2));
        // The south wall: its foot at y 0, its top lifted.
        assert!(close(f[0].points[0], t.project([0.0, 0.0], 0.0)));
        // Looking straight down: the roof only.
        assert_eq!(faces(&square(1, 0.0, 0.0), &flat()).len(), 1);
    }

    #[test]
    fn a_block_in_front_of_the_car_goes_see_through() {
        let t = tilted();
        // Looking north; the car 2 m north of a block: the block's front hides it.
        let block = square(1, -5.0, -12.0);
        assert!(hides_car(&block, &t, [0.0, 0.0], SEE_THROUGH_PX));
        // The same block behind the car (north of it) never hides it.
        let behind = square(2, -5.0, 6.0);
        assert!(!hides_car(&behind, &t, [0.0, 0.0], SEE_THROUGH_PX));
        // Far to the side: no.
        let aside = square(3, 200.0, -12.0);
        assert!(!hides_car(&aside, &t, [0.0, 0.0], SEE_THROUGH_PX));
    }

    #[test]
    fn concave_rings_are_cut_into_triangles() {
        // An L: six corners, four triangles, the area kept.
        let l = [
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 1.0],
            [1.0, 1.0],
            [1.0, 3.0],
            [0.0, 3.0],
        ];
        let tris = triangulate(&l);
        assert_eq!(tris.len(), 4);
        let area: f64 = tris
            .iter()
            .map(|&[a, b, c]| signed_area(&[l[a], l[b], l[c]]))
            .sum();
        assert!((area - signed_area(&l)).abs() < 1e-9);
        assert!(tris
            .iter()
            .all(|&[a, b, c]| signed_area(&[l[a], l[b], l[c]]) > 0.0));
    }

    #[test]
    fn the_mesh_has_walls_and_a_roof_for_each() {
        let m = block_mesh([&square(1, 0.0, 0.0), &square(2, 20.0, 0.0)]);
        // Each: 4 walls of 4 corners and a roof of 4.
        assert_eq!(m.positions.len(), 2 * (16 + 4));
        assert_eq!(m.colours.len(), m.positions.len());
        assert_eq!(m.indices.len(), 2 * (4 * 6 + 2 * 3));
        assert!(m.positions.iter().all(|p| p[2] == 0.0 || p[2] == 7.0));
    }

    #[test]
    fn the_scale_bar_is_one_two_or_five() {
        assert_eq!(scale_bar(1.0, 120.0), Some((100.0, 100.0)));
        assert_eq!(scale_bar(2.0, 120.0), Some((50.0, 100.0)));
        assert_eq!(scale_bar(0.5, 120.0), Some((200.0, 100.0)));
        assert_eq!(scale_bar(0.0, 120.0), None);
        assert_eq!(length_words(50.0), "50 m");
        assert_eq!(length_words(2000.0), "2 km");
        assert_eq!(length_words(0.2), "20 cm");
    }
}
