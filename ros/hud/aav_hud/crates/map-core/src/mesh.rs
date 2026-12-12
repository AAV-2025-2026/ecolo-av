//! The illustrated map's shapes, ready for the graphics card: one tile's ground, roads,
//! buildings as solids, and trees, as triangles made once and drawn every frame.
//!
//! Nothing here knows the view. Each corner says where it is on the ground and how high;
//! what must stay readable at any zoom (a road's least width, a building's outline) is
//! left to the card, which gets the direction to push a corner and how far:
//!
//! | Batch | A corner's `push` | Its `extra` |
//! |---|---|---|
//! | `areas`, `shadows`, `tree_shadows` | not used | not used |
//! | `thin`, `roads` | across the line (a unit step on the ground), and the scale it shows from | half the width in metres, and the least in pixels |
//! | `solids` | not used | along the wall and up it, in windows and storeys; below 0: no windows |
//! | `ink` | the edge's own direction, up included | which side of it (-1, 1), and which end |
//! | `trees` | on the screen, right and up, metres | not used |
//!
//! map-app's `card` module holds the small programs (shaders) that read them.

use hud_core::theme::{Illustrated, Rgba};

use crate::{
    campus::{Campus, Lot, Road, Ways, Windows, STOREY_M},
    geom::Point,
    raven::Field,
    streets::{Area, LineKind, RoadClass, Solid, TileShapes},
    view::Tilt,
};

/// A building nobody gives a height for: a two-storey house.
pub const DEFAULT_HEIGHT_M: f32 = 2.0 * STOREY_M;

/// A shadow's end, per metre of height: across the screen and down it, when raised.
const SHADOW: [f64; 2] = [0.45, 0.12];
/// No shadow is longer than a building this tall would throw.
const SHADOW_TOP_M: f32 = 22.0;
/// A corner flatter than this gets no line up the wall (the cosine of 14 degrees).
const FLAT_CORNER: f32 = 0.97;
/// A window's width, with its share of the wall.
const WINDOW_M: f32 = 3.2;
/// A tree's crown: its radius, and its middle above the ground in radiuses.
const CROWN_M: f32 = 3.0;
const CROWN_UP: f32 = 1.4;
/// How many flat sides its shadow has.
const SHADOW_SIDES: usize = 6;
/// How many flat sides a crown has.
const CROWN_SIDES: usize = 14;
/// A railway's sleepers: how far apart, half their length and half their width.
const SLEEPER_M: [f32; 3] = [2.4, 1.6, 0.35];

/// Triangles' corners, three by three, as the graphics card takes them.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Batch {
    /// Map metres: east, north, up.
    pub at: Vec<[f32; 3]>,
    /// See the module's table.
    pub push: Vec<[f32; 3]>,
    /// See the module's table.
    pub extra: Vec<[f32; 2]>,
    /// Red, green, blue, alpha.
    pub colour: Vec<[u8; 4]>,
}

impl Batch {
    fn add(&mut self, at: [f32; 3], push: [f32; 3], extra: [f32; 2], colour: Rgba) {
        self.at.push(at);
        self.push.push(push);
        self.extra.push(extra);
        self.colour.push([colour.r, colour.g, colour.b, colour.a]);
    }

    /// Triangles with nothing but a place and a colour.
    fn fill(&mut self, triangles: &[[f32; 2]], height: f32, colour: Rgba) {
        for p in triangles {
            self.add([p[0], p[1], height], [0.0; 3], [-1.0; 2], colour);
        }
    }

    /// How many triangles.
    #[must_use]
    pub fn triangles(&self) -> usize {
        self.at.len() / 3
    }

    /// Whether there is nothing to draw.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.at.is_empty()
    }
}

/// One tile, in the order it is drawn.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TileMesh {
    /// Woods, grass, water, parking lots.
    pub areas: Batch,
    /// Shorelines, paths, the railway.
    pub thin: Batch,
    /// The roads, the small ones first. Drawn twice: a little wider for the edges, then
    /// themselves.
    pub roads: Batch,
    /// What the buildings throw on the ground.
    pub shadows: Batch,
    /// The buildings' walls and roofs.
    pub solids: Batch,
    /// The buildings' outlines.
    pub ink: Batch,
    /// The trees, in a shuffled order: the first few of them are an even thinning.
    pub trees: Batch,
    /// What each tree throws on the ground, in the trees' order.
    pub tree_shadows: Batch,
    /// How tall each of the tile's `solids` is drawn, metres, in their order.
    pub heights: Vec<f32>,
    /// How many of them nobody gives a height for ([`DEFAULT_HEIGHT_M`]).
    pub guessed: usize,
}

/// How close the map is looked at: how small a bend in a road still gets its own corner.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Detail {
    /// The map window: a bend too small to see there stays open.
    #[default]
    Map,
    /// The HUD, a few metres off: there it would be a crack across the road.
    CloseUp,
}

impl Detail {
    /// The smallest bend that gets a corner, rad.
    fn least_bend(self) -> f32 {
        match self {
            Self::Map => 0.05,
            Self::CloseUp => 0.002,
        }
    }
}

/// How a line is drawn at every zoom.
#[derive(Debug, Clone, Copy)]
struct Ribbon {
    half_m: f32,
    least_half_px: f32,
    /// The scale it starts to show at, pixels per metre; 0: always.
    from: f32,
    colour: Rgba,
    detail: Detail,
}

/// One tile's shapes in an illustrated map's colours. The buildings' colours and heights
/// come from `campus`, for those it knows.
#[must_use]
pub fn tile(shapes: &TileShapes, look: &Illustrated, campus: &Campus, detail: Detail) -> TileMesh {
    let mut mesh = TileMesh::default();
    for (area, colour) in [
        (Area::Green, look.green),
        (Area::Wood, look.wood),
        (Area::Pitch, look.pitch),
        (Area::Water, look.water),
    ] {
        mesh.areas.fill(shapes.triangles(area), 0.0, colour);
    }
    // Far out the tiles only hold blocks of houses: flat, and faint.
    if shapes.solids.is_empty() {
        let blocks = shapes.triangles(Area::Building);
        mesh.areas.fill(blocks, 0.0, look.house);
    }
    for (area, line) in &shapes.outlines {
        let (least_px, colour) = match area {
            Area::Water => (2.4, look.water_edge),
            Area::Pitch => (1.2, look.pitch_line),
            _ => continue,
        };
        let ribbon = Ribbon {
            half_m: 0.3,
            least_half_px: least_px / 2.0,
            from: if *area == Area::Pitch { 0.6 } else { 0.0 },
            colour,
            detail: Detail::Map,
        };
        stretch(&mut mesh.thin, line, ribbon);
    }
    for line in &shapes.lines {
        match line.kind {
            LineKind::Waterway => stretch(
                &mut mesh.thin,
                &line.points,
                Ribbon {
                    half_m: 0.8,
                    least_half_px: 0.8,
                    from: 0.0,
                    colour: look.water,
                    detail: Detail::Map,
                },
            ),
            LineKind::Road(class @ (RoadClass::Path | RoadClass::Rail)) => {
                track(&mut mesh, class, &line.points, look);
            }
            LineKind::Road(class) => {
                let narrow = if line.one_way {
                    RoadClass::ONE_WAY
                } else {
                    1.0
                };
                let width = class.width_m() as f32 * narrow;
                // On campus the lane map's own roads are drawn instead ([`campus`]).
                match &campus.lanes {
                    Some(lanes) => {
                        for part in lanes.outside(&line.points) {
                            road(&mut mesh, (class, width), &part, look.road, detail);
                        }
                    }
                    None => road(&mut mesh, (class, width), &line.points, look.road, detail),
                }
            }
        }
    }
    for solid in &shapes.solids {
        raise(&mut mesh, solid, look, campus);
    }
    let mut trees: Vec<[f32; 2]> = shapes.trees.clone();
    trees.sort_by_key(|t| shuffled(*t));
    for at in trees {
        tree(&mut mesh, at, look);
    }
    mesh
}

/// What is known of the campus alone, as one more tile: its parking lots, and the lane
/// map's roads at their real width.
#[must_use]
pub fn campus(campus: &Campus, look: &Illustrated, detail: Detail) -> TileMesh {
    let mut mesh = TileMesh::default();
    lots(&mut mesh, &campus.lots, look);
    for raven in campus.fields.iter().map(Field::raven) {
        mesh.areas.fill(&raven.paint, 0.0, look.pitch_line);
        mesh.areas.fill(&raven.turf, 0.0, look.pitch);
    }
    for Road {
        class,
        width_m,
        ways,
        points,
        ..
    } in campus.lanes.iter().flat_map(|l| &l.roads)
    {
        let colour = match ways {
            Ways::One => look.one_way,
            Ways::Both | Ways::Half => look.road,
        };
        road(&mut mesh, (*class, *width_m), points, colour, detail);
    }
    mesh
}

fn lots(mesh: &mut TileMesh, lots: &[Lot], look: &Illustrated) {
    let mut earcut = earcut::Earcut::new();
    let mut corners: Vec<u32> = Vec::new();
    for lot in lots {
        earcut.earcut(lot.ring.iter().copied(), &[], &mut corners);
        let triangles: Vec<[f32; 2]> = corners.iter().map(|&i| lot.ring[i as usize]).collect();
        mesh.areas.fill(&triangles, 0.0, look.lot);
        let closed: Vec<[f32; 2]> = lot.ring.iter().chain(lot.ring.first()).copied().collect();
        let edge = Ribbon {
            half_m: 0.3,
            least_half_px: 0.9,
            from: 0.0,
            colour: look.edge,
            detail: Detail::Map,
        };
        stretch(&mut mesh.thin, &closed, edge);
    }
}

fn road(
    mesh: &mut TileMesh,
    (class, width_m): (RoadClass, f32),
    points: &[[f32; 2]],
    colour: Rgba,
    detail: Detail,
) {
    let ribbon = Ribbon {
        half_m: width_m / 2.0,
        least_half_px: class.least_px() / 2.0,
        from: class.shows_from(),
        colour,
        detail,
    };
    stretch(&mut mesh.roads, points, ribbon);
}

/// A footpath or a railway.
fn track(mesh: &mut TileMesh, class: RoadClass, points: &[[f32; 2]], look: &Illustrated) {
    let half_m = class.width_m() as f32 / 2.0;
    let from = class.shows_from();
    match class {
        RoadClass::Rail => {
            let rails = Ribbon {
                half_m: half_m * 0.6,
                least_half_px: 0.6,
                from,
                colour: look.rail,
                detail: Detail::Map,
            };
            stretch(&mut mesh.thin, points, rails);
            sleepers(&mut mesh.thin, points, look.rail);
        }
        _ => stretch(
            &mut mesh.thin,
            points,
            Ribbon {
                half_m: half_m * 0.5,
                least_half_px: 0.6,
                from,
                colour: look.path,
                detail: Detail::Map,
            },
        ),
    }
}

/// A line as a ribbon: a rectangle for each stretch, a fan at each bend and each end.
fn stretch(out: &mut Batch, points: &[[f32; 2]], r: Ribbon) {
    use std::f32::consts::{FRAC_PI_2, PI, TAU};
    let extra = [r.half_m, r.least_half_px];
    let mut corner = |p: [f32; 2], way: [f32; 2]| {
        let push = [way[0], way[1], r.from];
        out.add([p[0], p[1], 0.0], push, extra, r.colour);
    };
    // A slice of pie round `p`, from one direction through `sweep`.
    let fan = |corner: &mut dyn FnMut([f32; 2], [f32; 2]), p, from: f32, sweep: f32| {
        let n = (sweep.abs() / 0.6).ceil().max(1.0);
        let edge = |i: f32| {
            let (s, c) = (from + sweep * i / n).sin_cos();
            [c, s]
        };
        for i in 0..n as u32 {
            corner(p, [0.0, 0.0]);
            corner(p, edge(i as f32));
            corner(p, edge(i as f32 + 1.0));
        }
    };
    let mut last: Option<([f32; 2], f32)> = None;
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy);
        if length <= f32::EPSILON {
            continue;
        }
        let (left, right) = ([-dy / length, dx / length], [dy / length, -dx / length]);
        for (p, way) in [
            (a, left),
            (a, right),
            (b, right),
            (a, left),
            (b, right),
            (b, left),
        ] {
            corner(p, way);
        }
        let heading = dy.atan2(dx);
        match last {
            None => fan(&mut corner, a, heading + FRAC_PI_2, PI),
            Some((_, old)) => {
                let turn = (heading - old + PI).rem_euclid(TAU) - PI;
                if turn.abs() > r.detail.least_bend() {
                    let side = if turn > 0.0 { -FRAC_PI_2 } else { FRAC_PI_2 };
                    fan(&mut corner, a, old + side, turn);
                }
            }
        }
        last = Some((b, heading));
    }
    if let Some((end, heading)) = last {
        fan(&mut corner, end, heading - FRAC_PI_2, PI);
    }
}

/// A railway's sleepers, across the line every few metres.
fn sleepers(out: &mut Batch, points: &[[f32; 2]], colour: Rgba) {
    let [apart, half_long, half_wide] = SLEEPER_M;
    for (p, way) in along(points, apart) {
        let across = [-way[1], way[0]];
        let end = |by: f32| [p[0] + across[0] * by, p[1] + across[1] * by];
        let (a, b) = (end(-half_long), end(half_long));
        let push = |side: f32| [way[0] * side, way[1] * side, 0.8];
        for (q, side) in [
            (a, 1.0),
            (a, -1.0),
            (b, -1.0),
            (a, 1.0),
            (b, -1.0),
            (b, 1.0),
        ] {
            out.add([q[0], q[1], 0.0], push(side), [half_wide, 0.3], colour);
        }
    }
}

/// Points along a line, `apart` metres from each other, and the way it goes there.
pub fn along(points: &[[f32; 2]], apart: f32) -> impl Iterator<Item = ([f32; 2], [f32; 2])> + '_ {
    let mut to_go = apart / 2.0;
    points.windows(2).flat_map(move |w| {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy);
        let first = to_go;
        let n = if length > first {
            ((length - first) / apart).floor() as usize + 1
        } else {
            0
        };
        to_go = first + n as f32 * apart - length;
        (0..n).map(move |i| {
            let t = (first + i as f32 * apart) / length;
            ([a[0] + dx * t, a[1] + dy * t], [dx / length, dy / length])
        })
    })
}

/// Where a height throws its shadow: the way on the ground, per metre up.
fn shadow_way() -> [f32; 2] {
    let d = Tilt::RAISED.unproject(crate::view::ScreenPoint::new(SHADOW[0], SHADOW[1]));
    [d.x as f32, d.y as f32]
}

/// A building: its shadow, its walls, its roof and its outline.
fn raise(mesh: &mut TileMesh, solid: &Solid, look: &Illustrated, campus: &Campus) {
    let known = solid.way.and_then(|w| campus.building(w));
    let height = campus.height_m(solid.way, solid.height_m);
    mesh.guessed += usize::from(height.is_none());
    let height = height.unwrap_or(DEFAULT_HEIGHT_M);
    mesh.heights.push(height);
    let wall = known.map_or(look.house, |b| look.lit(b.wall));
    let windows = known.map_or(Windows::Blank, |b| b.windows);

    let way = shadow_way();
    let long = height.min(SHADOW_TOP_M);
    let thrown = |p: [f32; 2]| [p[0] + way[0] * long, p[1] + way[1] * long];
    for walls in &solid.walls {
        for w in walls.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (c, d) = (thrown(b), thrown(a));
            mesh.shadows.fill(&[a, b, c, a, c, d], 0.0, look.shadow);
        }
    }
    let roof: Vec<[f32; 2]> = solid.roof.iter().copied().map(thrown).collect();
    mesh.shadows.fill(&roof, 0.0, look.shadow);

    for walls in &solid.walls {
        side(mesh, walls, height, wall, windows, look);
    }
    mesh.solids.fill(&solid.roof, height, look.roof(wall));
}

/// One run of walls.
fn side(
    mesh: &mut TileMesh,
    walls: &[[f32; 2]],
    height: f32,
    colour: Rgba,
    windows: Windows,
    look: &Illustrated,
) {
    let mut last: Option<[f32; 2]> = None;
    for w in walls.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy);
        if length <= 0.05 {
            continue;
        }
        let way = [dx / length, dy / length];
        let lit = colour.mix(Rgba::BLACK, shade(way));
        // Whole windows along the wall, whole storeys up it.
        let across = match windows {
            Windows::Punched if length > 4.0 => (length / WINDOW_M).round().max(1.0),
            Windows::Ribbon | Windows::FullGlass if length > 4.0 => 0.0,
            _ => -1.0,
        };
        let up = (height / STOREY_M).max(1.0);
        let pane = |along: f32, up: f32| {
            if across > 0.0 {
                [along * across, up]
            } else if across == 0.0 {
                // A ribbon: the middle of a window all the way.
                [0.5, up]
            } else {
                [-1.0, up]
            }
        };
        let (al, bl) = ([a[0], a[1], 0.0], [b[0], b[1], 0.0]);
        let (ah, bh) = ([a[0], a[1], height], [b[0], b[1], height]);
        for (p, uv) in [
            (al, pane(0.0, 0.0)),
            (bl, pane(1.0, 0.0)),
            (bh, pane(1.0, up)),
            (al, pane(0.0, 0.0)),
            (bh, pane(1.0, up)),
            (ah, pane(0.0, up)),
        ] {
            mesh.solids.add(p, [0.0; 3], uv, lit);
        }
        let flat = [way[0], way[1], 0.0];
        edge(&mut mesh.ink, ah, bh, flat, look.ink);
        edge(&mut mesh.ink, al, bl, flat, look.ink);
        let bends = last.is_none_or(|l| l[0] * way[0] + l[1] * way[1] < FLAT_CORNER);
        if bends {
            edge(&mut mesh.ink, al, ah, [0.0, 0.0, 1.0], look.ink);
        }
        last = Some(way);
    }
}

/// How much darker a wall is for the way it faces, percent: one side in the sun, the
/// other in shade, as it lies on the raised screen.
fn shade(way: [f32; 2]) -> u8 {
    let s = Tilt::RAISED.project(Point::new(f64::from(way[0]), f64::from(way[1])));
    let light = 0.70 + 0.24 * (s.y.atan2(s.x) - 0.35).cos().abs();
    (100.0 * (1.0 - light)).round() as u8
}

/// An outline from `a` to `b`, `way` long a metre: the card gives it its width.
fn edge(ink: &mut Batch, a: [f32; 3], b: [f32; 3], way: [f32; 3], colour: Rgba) {
    for (p, side, end) in [
        (a, 1.0, -1.0),
        (a, -1.0, -1.0),
        (b, -1.0, 1.0),
        (a, 1.0, -1.0),
        (b, -1.0, 1.0),
        (b, 1.0, 1.0),
    ] {
        ink.add(p, way, [side, end], colour);
    }
}

/// A round tree: a crown with its outline, and a small shadow.
fn tree(mesh: &mut TileMesh, at: [f32; 2], look: &Illustrated) {
    // Not two alike: 85 % to 115 %.
    let size = 0.85 + 0.3 * (shuffled(at) % 97) as f32 / 96.0;
    let r = CROWN_M * size;
    let round = |i: usize| {
        let (s, c) = (std::f32::consts::TAU * i as f32 / CROWN_SIDES as f32).sin_cos();
        [c, s]
    };
    let way = shadow_way();
    let foot = [at[0] + way[0] * 2.0, at[1] + way[1] * 2.0];
    let rim = |i: usize| {
        let (s, c) = (std::f32::consts::TAU * i as f32 / SHADOW_SIDES as f32).sin_cos();
        [foot[0] + c * r, foot[1] + s * r]
    };
    for i in 0..SHADOW_SIDES {
        mesh.tree_shadows
            .fill(&[foot, rim(i), rim(i + 1)], 0.0, look.shadow);
    }
    let high = [at[0], at[1], r * CROWN_UP];
    let mut add = |x: f32, y: f32, colour: Rgba| {
        mesh.trees.add(high, [x, y, 0.0], [0.0; 2], colour);
    };
    for (radius, colour) in [(r, look.tree_edge), (r * 0.88, look.tree)] {
        for i in 0..CROWN_SIDES {
            let (p, q) = (round(i), round(i + 1));
            add(0.0, 0.0, colour);
            add(p[0] * radius, p[1] * radius, colour);
            add(q[0] * radius, q[1] * radius, colour);
        }
    }
}

/// How many corners one tree takes in [`TileMesh::trees`].
pub const TREE_CORNERS: usize = 2 * 3 * CROWN_SIDES;

/// How many corners one tree takes in [`TileMesh::tree_shadows`].
pub const TREE_SHADOW_CORNERS: usize = 3 * SHADOW_SIDES;

/// A number that looks random but is always the same for a place.
fn shuffled(at: [f32; 2]) -> u64 {
    let whole = |v: f32| (f64::from(v) * 10.0).round() as i64 as u64;
    let x = whole(at[0])
        .wrapping_mul(0x9e37_79b9_7f4a_7c15)
        .wrapping_add(whole(at[1]));
    let x = (x ^ (x >> 31)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x ^ (x >> 29)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::campus::Way;

    fn look() -> Illustrated {
        Illustrated::FRESH
    }

    fn square(way: Option<Way>, height_m: Option<f32>) -> Solid {
        let ring = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let walls = vec![ring.iter().chain(ring.first()).copied().collect()];
        let roof = [0, 1, 2, 0, 2, 3].map(|i: usize| ring[i]).to_vec();
        Solid::new(way, height_m, walls, roof)
    }

    fn raised(solid: Solid) -> TileMesh {
        let shapes = TileShapes {
            solids: vec![solid],
            ..TileShapes::default()
        };
        tile(
            &shapes,
            &look(),
            &Campus::built_in().expect("reads"),
            Detail::Map,
        )
    }

    fn top(mesh: &TileMesh) -> f32 {
        mesh.solids.at.iter().map(|p| p[2]).fold(0.0, f32::max)
    }

    #[test]
    fn a_building_has_walls_a_roof_an_outline_and_a_shadow() {
        let mesh = raised(square(None, Some(9.0)));
        assert_eq!(mesh.solids.triangles(), 4 * 2 + 2);
        // Round the roof, round the foot, and up each corner.
        assert_eq!(mesh.ink.triangles(), (4 + 4 + 4) * 2);
        assert!(mesh.shadows.at.iter().all(|p| p[2] == 0.0));
        assert!((top(&mesh) - 9.0).abs() < 1e-6);
        for b in [&mesh.solids, &mesh.ink, &mesh.shadows] {
            let n = b.at.len();
            assert_eq!((b.push.len(), b.extra.len(), b.colour.len()), (n, n, n));
        }
        // The roof is paler than any wall, and two sides differ.
        let light = |c: &[u8; 4]| u32::from(c[0]) + u32::from(c[1]) + u32::from(c[2]);
        let walls: Vec<u32> = mesh.solids.colour[..24].iter().map(light).collect();
        let roof = light(&mesh.solids.colour[24]);
        assert!(walls.iter().all(|w| *w < roof));
        assert_ne!(walls[0], walls[6]);
    }

    #[test]
    fn heights_and_colours_come_from_the_campus_file() {
        let mackenzie = raised(square(Some(Way(220_485_352)), Some(3.0)));
        let house = raised(square(None, None));
        assert!(top(&mackenzie) >= 4.0 * STOREY_M);
        assert!((top(&house) - DEFAULT_HEIGHT_M).abs() < 1e-6);
        assert_ne!(mackenzie.solids.colour[0], house.solids.colour[0]);
        // Windows on Mackenzie, none on a house.
        assert!(mackenzie.solids.extra[0][0] >= 0.0);
        assert!(house.solids.extra.iter().all(|e| e[0] < 0.0));
        assert_eq!((mackenzie.guessed, house.guessed), (0, 1));
        assert_eq!(house.heights, [DEFAULT_HEIGHT_M]);
    }

    #[test]
    fn close_up_a_slight_bend_leaves_no_crack() {
        let slight = [[0.0, 0.0], [10.0, 0.0], [20.0, 0.3]];
        let corners = |detail| {
            let mut mesh = TileMesh::default();
            road(
                &mut mesh,
                (RoadClass::Minor, 8.0),
                &slight,
                Rgba::WHITE,
                detail,
            );
            mesh.roads.at.len()
        };
        assert_eq!(corners(Detail::CloseUp), corners(Detail::Map) + 3);
    }

    #[test]
    fn a_ribbons_corners_push_sideways() {
        let mut out = Batch::default();
        let ribbon = Ribbon {
            half_m: 2.0,
            least_half_px: 1.0,
            from: 0.0,
            colour: Rgba::WHITE,
            detail: Detail::Map,
        };
        stretch(&mut out, &[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]], ribbon);
        assert_eq!(out.at.len() % 3, 0);
        for push in &out.push {
            let l = push[0].hypot(push[1]);
            assert!(l < 1e-6 || (l - 1.0).abs() < 1e-5, "{push:?}");
        }
        // The first stretch goes east: its corners push north and south.
        assert_eq!(&out.push[0][..2], &[0.0, 1.0]);
        assert_eq!(&out.push[1][..2], &[0.0, -1.0]);
    }

    #[test]
    fn points_along_a_line_are_evenly_apart() {
        let line = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]];
        let points: Vec<_> = along(&line, 4.0).collect();
        let at: Vec<[f32; 2]> = points.iter().map(|p| p.0).collect();
        assert_eq!(
            at,
            [
                [2.0, 0.0],
                [6.0, 0.0],
                [10.0, 0.0],
                [10.0, 4.0],
                [10.0, 8.0]
            ]
            .map(|p: [f32; 2]| p)
        );
        assert_eq!(points[4].1, [0.0, 1.0]);
        assert_eq!(along(&[[0.0, 0.0], [1.0, 0.0]], 4.0).count(), 0);
    }

    #[test]
    fn trees_are_whole_and_shuffled_the_same_way_each_time() {
        let shapes = TileShapes {
            trees: (0..20).map(|i| [i as f32 * 10.0, 0.0]).collect(),
            ..TileShapes::default()
        };
        let mesh = tile(&shapes, &look(), &Campus::default(), Detail::Map);
        assert_eq!(mesh.trees.at.len(), 20 * TREE_CORNERS);
        assert_eq!(mesh.tree_shadows.at.len(), 20 * TREE_SHADOW_CORNERS);
        let again = tile(&shapes, &look(), &Campus::default(), Detail::Map);
        assert_eq!(mesh, again);
        let firsts: Vec<f32> = mesh
            .trees
            .at
            .chunks(TREE_CORNERS)
            .map(|t| t[0][0])
            .collect();
        assert!(firsts.windows(2).any(|w| w[0] > w[1]), "{firsts:?}");
    }

    #[test]
    fn a_lot_is_filled_and_edged() {
        let lot = Lot {
            name: Some("P5".into()),
            ring: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]],
        };
        let mut campus = Campus::default();
        campus.lots.push(lot);
        let mesh = super::campus(&campus, &look(), Detail::Map);
        assert_eq!(mesh.areas.triangles(), 2);
        assert!(!mesh.thin.is_empty() && mesh.roads.is_empty());
    }
}
