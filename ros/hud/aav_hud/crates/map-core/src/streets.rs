//! One street-map tile, ready to draw: its areas as triangles and its lines as points,
//! all in map metres.
//!
//! A tile is a Mapbox Vector Tile from Protomaps' basemap (layers `water`, `landuse`,
//! `landcover`, `buildings`, `roads`; their `kind`s are listed at
//! <https://docs.protomaps.com/basemaps/layers>). `mvt-reader` (MIT) decodes it; `earcut`
//! (MIT or Apache-2.0) cuts each area into triangles. Points go from the tile's own
//! pixels to the map frame through [`TileProjection`].

use mvt_reader::{feature::Value, Reader};
use thiserror::Error;

use crate::{
    campus::{way_of, Way},
    earth::Datum,
    geom::Point,
    tiles::{TileId, MAX_ZOOM},
};

/// A filled area, in the order they are drawn (later ones on top).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Area {
    /// Parks, grass, cemeteries.
    Green,
    /// Universities, schools, hospitals: their grounds.
    Campus,
    /// Woods.
    Wood,
    /// Sports fields.
    Pitch,
    /// Lakes, rivers and ponds.
    Water,
    /// Buildings.
    Building,
}

impl Area {
    /// Every area, in drawing order.
    pub const ALL: [Area; 6] = [
        Area::Green,
        Area::Campus,
        Area::Wood,
        Area::Pitch,
        Area::Water,
        Area::Building,
    ];
}

/// What a road is, from the least to the most important (the drawing order).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum RoadClass {
    /// Footways, cycleways, paths, steps.
    Path,
    /// Rail lines.
    Rail,
    /// Driveways, parking aisles, alleys.
    Service,
    /// Residential and unclassified streets.
    Minor,
    /// Tertiary roads.
    Medium,
    /// Primary and secondary roads: Bronson Avenue, Colonel By Drive.
    Major,
    /// Motorways and trunk roads: the 417.
    Highway,
}

impl RoadClass {
    /// Every class, from the least.
    pub const ALL: [RoadClass; 7] = [
        RoadClass::Path,
        RoadClass::Rail,
        RoadClass::Service,
        RoadClass::Minor,
        RoadClass::Medium,
        RoadClass::Major,
        RoadClass::Highway,
    ];

    /// About how wide the real road is, in metres: the line's width when zoomed in.
    #[must_use]
    pub fn width_m(self) -> f64 {
        match self {
            Self::Path => 2.0,
            Self::Rail => 2.0,
            Self::Service => 5.0,
            Self::Minor => 8.0,
            Self::Medium => 10.0,
            Self::Major => 13.0,
            Self::Highway => 18.0,
        }
    }

    /// Half of a two-way road drawn as its own line is this much of the road's width.
    pub const ONE_WAY: f32 = 0.62;

    /// The least it is drawn on the screen, in pixels, so its class shows however far out
    /// the view is.
    #[must_use]
    pub fn least_px(self) -> f32 {
        match self {
            Self::Path | Self::Rail | Self::Service => 1.0,
            Self::Minor => 1.4,
            Self::Medium => 2.0,
            Self::Major => 2.8,
            Self::Highway => 3.6,
        }
    }

    /// The scale (pixels per metre) the small ones start to show at; 0: always.
    #[must_use]
    pub fn shows_from(self) -> f32 {
        match self {
            Self::Path => 1.2,
            Self::Service => 0.3,
            Self::Rail => 0.15,
            Self::Minor | Self::Medium | Self::Major | Self::Highway => 0.0,
        }
    }

    /// From Protomaps' `kind` and `kind_detail`; None for what isn't drawn (ferries).
    fn from_kind(kind: &str, detail: &str) -> Option<Self> {
        Some(match kind {
            "highway" => Self::Highway,
            "major_road" => Self::Major,
            "medium_road" => Self::Medium,
            "minor_road" if detail == "service" => Self::Service,
            "minor_road" => Self::Minor,
            "path" => Self::Path,
            "rail" => Self::Rail,
            _ => return None,
        })
    }
}

/// What a line is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LineKind {
    /// A road of this class.
    Road(RoadClass),
    /// Rivers, streams, canals drawn as lines (the Rideau Canal is also an area).
    Waterway,
}

/// A line: a road or a stream.
#[derive(Debug, Clone, PartialEq)]
pub struct Line {
    /// A road or a stream.
    pub kind: LineKind,
    /// One way: each half of a wide road (Bronson Avenue) is its own line, and narrower.
    pub one_way: bool,
    /// Map metres, x east, y north.
    pub points: Vec<[f32; 2]>,
    /// The box round the points, to skip a line that is off the screen.
    pub bounds: Extent,
}

impl Line {
    /// A line through these points.
    #[must_use]
    pub fn new(kind: LineKind, one_way: bool, points: Vec<[f32; 2]>) -> Self {
        Self {
            kind,
            one_way,
            bounds: Extent::around(&points),
            points,
        }
    }
}

/// A box in map metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Extent {
    /// West and south.
    pub min: [f32; 2],
    /// East and north.
    pub max: [f32; 2],
}

impl Extent {
    /// The box round some points (round none, it touches nothing).
    #[must_use]
    pub fn around(points: &[[f32; 2]]) -> Self {
        points.iter().fold(
            Self {
                min: [f32::INFINITY; 2],
                max: [f32::NEG_INFINITY; 2],
            },
            |b, p| Self {
                min: [b.min[0].min(p[0]), b.min[1].min(p[1])],
                max: [b.max[0].max(p[0]), b.max[1].max(p[1])],
            },
        )
    }

    /// The same box, `by` metres bigger on every side.
    #[must_use]
    pub fn grown(self, by: f32) -> Self {
        Self {
            min: self.min.map(|v| v - by),
            max: self.max.map(|v| v + by),
        }
    }

    /// Whether two boxes share any ground.
    #[must_use]
    pub fn touches(&self, other: &Self) -> bool {
        (0..2).all(|i| self.min[i] <= other.max[i] && other.min[i] <= self.max[i])
    }
}

/// A street's name, to write along it.
#[derive(Debug, Clone, PartialEq)]
pub struct Label {
    /// The street's name.
    pub text: String,
    /// Its road class.
    pub class: RoadClass,
    /// The ends of the street's longest nearly straight stretch, in map metres: its
    /// name is written along it.
    pub run: [[f32; 2]; 2],
    /// How long that stretch is, metres.
    pub length_m: f32,
}

/// A building, to draw as a solid.
#[derive(Debug, Clone, PartialEq)]
pub struct Solid {
    /// Its way in OpenStreetMap.
    pub way: Option<Way>,
    /// How tall the map data says it is, metres.
    pub height_m: Option<f32>,
    /// Its outside walls, as lines along the ground. Where the tile cuts the building
    /// there is no wall, so there is no line.
    pub walls: Vec<Vec<[f32; 2]>>,
    /// Its roof, as triangles.
    pub roof: Vec<[f32; 2]>,
    /// The box round it.
    pub bounds: Extent,
}

impl Solid {
    /// A building with these walls under this roof.
    #[must_use]
    pub fn new(
        way: Option<Way>,
        height_m: Option<f32>,
        walls: Vec<Vec<[f32; 2]>>,
        roof: Vec<[f32; 2]>,
    ) -> Self {
        Self {
            way,
            height_m,
            walls,
            bounds: Extent::around(&roof),
            roof,
        }
    }
}

/// One tile, decoded.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TileShapes {
    /// Per kind of area: triangles, three points each, map metres.
    pub areas: Vec<(Area, Vec<[f32; 2]>)>,
    /// The roads and streams.
    pub lines: Vec<Line>,
    /// The street names.
    pub labels: Vec<Label>,
    /// Some areas' edges as lines (the water's, the sports fields'), but not where the
    /// tile cuts them.
    pub outlines: Vec<(Area, Vec<[f32; 2]>)>,
    /// Each building. Only in the closest tiles: farther out they are merged blocks.
    pub solids: Vec<Solid>,
    /// Trees, none on a road.
    pub trees: Vec<[f32; 2]>,
}

impl TileShapes {
    /// The triangles of one kind of area.
    #[must_use]
    pub fn triangles(&self, area: Area) -> &[[f32; 2]] {
        self.areas
            .iter()
            .find(|(a, _)| *a == area)
            .map_or(&[], |(_, t)| t.as_slice())
    }

    /// How many points it holds: what it costs to keep and to draw.
    #[must_use]
    pub fn points(&self) -> usize {
        self.areas.iter().map(|(_, t)| t.len()).sum::<usize>()
            + self.lines.iter().map(|l| l.points.len()).sum::<usize>()
            + self.solids.iter().map(|s| s.roof.len()).sum::<usize>()
            + self.trees.len()
    }
}

/// Why a tile can't be decoded.
#[derive(Debug, Error)]
pub enum StreetError {
    /// The bytes aren't a vector tile.
    #[error("not a vector tile: {0}")]
    Mvt(#[from] mvt_reader::error::ParserError),
}

/// Lattice cells per tile side: the exact conversion at (N+1)^2 points, straight lines
/// between them. At zoom 15 a cell is about 110 m, and the error under a millimetre.
const LATTICE: usize = 8;

/// From a tile's own pixels to map metres: exact at a lattice of points, interpolated
/// between them (thousands of times faster than the exact conversion, and as good).
#[derive(Debug, Clone)]
pub struct TileProjection {
    corners: Vec<Point>,
}

impl TileProjection {
    /// The projection for tile `id`, on `datum`'s map.
    #[must_use]
    pub fn new(id: TileId, datum: &Datum) -> Self {
        let step = 1.0 / LATTICE as f64;
        let corners = (0..=LATTICE)
            .flat_map(|j| (0..=LATTICE).map(move |i| (i, j)))
            .map(|(i, j)| datum.to_map(id.lat_lon(i as f64 * step, j as f64 * step)))
            .collect();
        Self { corners }
    }

    /// `(u, v)` from 0 to 1 across the tile (v down), a little past the edges allowed.
    #[must_use]
    pub fn to_map(&self, u: f64, v: f64) -> Point {
        let n = LATTICE as f64;
        let (fu, fv) = (u * n, v * n);
        let (i, j) = (
            (fu.floor() as i64).clamp(0, LATTICE as i64 - 1) as usize,
            (fv.floor() as i64).clamp(0, LATTICE as i64 - 1) as usize,
        );
        let (s, t) = (fu - i as f64, fv - j as f64);
        let at = |i: usize, j: usize| self.corners[j * (LATTICE + 1) + i];
        let top = at(i, j) + (at(i + 1, j) - at(i, j)) * s;
        let bottom = at(i, j + 1) + (at(i + 1, j + 1) - at(i, j + 1)) * s;
        top + (bottom - top) * t
    }
}

fn text<'a>(props: &'a std::collections::HashMap<String, Value>, key: &str) -> &'a str {
    match props.get(key) {
        Some(Value::String(s)) => s,
        _ => "",
    }
}

/// The area a polygon in this layer fills, if it's drawn.
fn area_of(layer: &str, kind: &str) -> Option<Area> {
    match layer {
        "water" => Some(Area::Water),
        "buildings" => Some(Area::Building),
        "landuse" | "landcover" => match kind {
            "wood" | "forest" | "scrub" => Some(Area::Wood),
            "pitch" => Some(Area::Pitch),
            "park" | "grass" | "grassland" | "nature_reserve" | "cemetery" | "golf_course"
            | "garden" | "meadow" | "playground" | "recreation_ground" | "village_green"
            | "wetland" | "dog_park" | "national_park" | "protected_area" | "zoo" => {
                Some(Area::Green)
            }
            "university" | "college" | "school" | "hospital" | "kindergarten" => Some(Area::Campus),
            _ => None,
        },
        _ => None,
    }
}

/// Decodes one tile's bytes (unzipped MVT) into shapes in map metres.
///
/// # Errors
///
/// [`StreetError`] if the bytes aren't a vector tile.
pub fn decode(id: TileId, mvt: Vec<u8>, datum: &Datum) -> Result<TileShapes, StreetError> {
    let reader = Reader::new(mvt)?;
    let proj = TileProjection::new(id, datum);
    let mut areas: Vec<(Area, Vec<[f32; 2]>)> =
        Area::ALL.iter().map(|&a| (a, Vec::new())).collect();
    let mut lines = Vec::new();
    let mut labels = Vec::new();
    let mut outlines = Vec::new();
    let mut solids = Vec::new();
    let mut trees = Vec::new();
    let mut earcut = earcut::Earcut::new();
    let mut scratch = Triangulation::default();
    for layer in reader.get_layer_metadata()? {
        let extent = f64::from(layer.extent.max(1));
        let to_map = |c: geo_types::Coord<f32>| -> [f32; 2] {
            let p = proj.to_map(f64::from(c.x) / extent, f64::from(c.y) / extent);
            [p.x as f32, p.y as f32]
        };
        for f in reader.get_features(layer.layer_index)? {
            let empty = std::collections::HashMap::new();
            let props = f.properties.as_ref().unwrap_or(&empty);
            let kind = text(props, "kind");
            let polygons: &[geo_types::Polygon<f32>] = match &f.geometry {
                geo_types::Geometry::Polygon(p) => std::slice::from_ref(p),
                geo_types::Geometry::MultiPolygon(mp) => &mp.0,
                _ => &[],
            };
            if let Some(a) = area_of(&layer.name, kind) {
                for p in polygons {
                    let out = &mut areas[a as usize].1;
                    let first = out.len();
                    scratch.polygon(&mut earcut, p, &to_map, out);
                    let edges = || {
                        std::iter::once(p.exterior())
                            .chain(p.interiors())
                            .flat_map(|ring| uncut(ring, extent as f32))
                            .map(|run| run.into_iter().map(to_map).collect::<Vec<_>>())
                    };
                    match a {
                        Area::Water | Area::Pitch => outlines.extend(edges().map(|e| (a, e))),
                        // A building's part (a tower on its podium) is inside the whole.
                        Area::Building if id.z == MAX_ZOOM && kind != "building_part" => {
                            solids.push(Solid::new(
                                f.id.and_then(way_of),
                                metres(props, "height"),
                                edges().collect(),
                                out[first..].to_vec(),
                            ));
                        }
                        _ => {}
                    }
                }
            }
            match &f.geometry {
                geo_types::Geometry::MultiPoint(points) if kind == "tree" => {
                    // Only this tile's own: the next one draws those past the edge.
                    let mine = |c: &geo_types::Coord<f32>| {
                        let own = 0.0..layer.extent as f32;
                        own.contains(&c.x) && own.contains(&c.y)
                    };
                    trees.extend(points.iter().map(|p| p.0).filter(mine).map(to_map));
                }
                geo_types::Geometry::LineString(ls) => {
                    line(
                        &layer.name,
                        props,
                        std::slice::from_ref(ls),
                        &to_map,
                        &mut lines,
                        &mut labels,
                    );
                }
                geo_types::Geometry::MultiLineString(mls) => {
                    line(&layer.name, props, &mls.0, &to_map, &mut lines, &mut labels);
                }
                _ => {}
            }
        }
    }
    areas.retain(|(_, t)| !t.is_empty());
    trees.retain(|t| !on_a_road(*t, &lines));
    // Draw the minor roads first, so the major ones cross over them.
    lines.sort_by_key(|l: &Line| match l.kind {
        LineKind::Waterway => None,
        LineKind::Road(c) => Some(c),
    });
    Ok(TileShapes {
        areas,
        lines,
        labels,
        outlines,
        solids,
        trees,
    })
}

/// A number that says how tall something is, if there is one.
fn metres(props: &std::collections::HashMap<String, Value>, key: &str) -> Option<f32> {
    let m = match props.get(key)? {
        Value::Double(v) => *v as f32,
        Value::Float(v) => *v,
        Value::Int(v) | Value::SInt(v) => *v as f32,
        Value::UInt(v) => *v as f32,
        _ => return None,
    };
    (m.is_finite() && m > 0.0).then_some(m)
}

/// A ring's edges as lines, without those the tile's cut made: they lie along its side,
/// outside it.
fn uncut(ring: &geo_types::LineString<f32>, extent: f32) -> Vec<Vec<geo_types::Coord<f32>>> {
    let off = |v: f32| v < 0.0 || v > extent;
    let cut = |a: geo_types::Coord<f32>, b: geo_types::Coord<f32>| {
        (a.x == b.x && off(a.x)) || (a.y == b.y && off(a.y))
    };
    let mut runs: Vec<Vec<geo_types::Coord<f32>>> = Vec::new();
    let mut open = false;
    for w in ring.0.windows(2) {
        if cut(w[0], w[1]) {
            open = false;
            continue;
        }
        if !open {
            runs.push(vec![w[0]]);
            open = true;
        }
        if let Some(run) = runs.last_mut() {
            run.push(w[1]);
        }
    }
    runs
}

/// Whether a tree would stand on a road.
fn on_a_road(tree: [f32; 2], lines: &[Line]) -> bool {
    let spot = Extent::around(&[tree]);
    lines.iter().any(|l| {
        let LineKind::Road(class) = l.kind else {
            return false;
        };
        let clear = match class {
            RoadClass::Path => return false,
            _ => class.width_m() as f32 / 2.0 + 1.0,
        };
        l.bounds.grown(clear).touches(&spot)
            && l.points
                .windows(2)
                .any(|w| distance_to(tree, w[0], w[1]) < clear)
    })
}

/// From a point to a stretch of line.
#[must_use]
pub fn distance_to(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t)
}

/// A road or a waterway, and its name.
fn line(
    layer: &str,
    props: &std::collections::HashMap<String, Value>,
    parts: &[geo_types::LineString<f32>],
    to_map: &impl Fn(geo_types::Coord<f32>) -> [f32; 2],
    lines: &mut Vec<Line>,
    labels: &mut Vec<Label>,
) {
    let kind = match layer {
        "roads" => match RoadClass::from_kind(text(props, "kind"), text(props, "kind_detail")) {
            Some(c) => LineKind::Road(c),
            None => return,
        },
        "water" => LineKind::Waterway,
        _ => return,
    };
    // A campus tunnel isn't on the ground.
    let below = matches!(props.get("is_tunnel"), Some(Value::Bool(true)));
    if below && matches!(kind, LineKind::Road(RoadClass::Path | RoadClass::Rail)) {
        return;
    }
    let name = text(props, "name");
    let one_way = text(props, "oneway") == "yes";
    for part in parts {
        let points: Vec<[f32; 2]> = part.0.iter().map(|&c| to_map(c)).collect();
        if points.len() < 2 {
            continue;
        }
        if let (LineKind::Road(class), false) = (kind, name.is_empty()) {
            if class >= RoadClass::Minor {
                labels.extend(label(name, class, &points));
            }
        }
        lines.push(Line::new(kind, one_way, points));
    }
}

/// A stretch may wander this far from the way it starts and still count as straight.
const STRAIGHT_ENOUGH: f32 = 0.2;

/// Where a street's name goes: along its longest nearly straight stretch.
fn label(name: &str, class: RoadClass, points: &[[f32; 2]]) -> Option<Label> {
    use std::f32::consts::{PI, TAU};
    let long = |a: [f32; 2], b: [f32; 2]| (b[0] - a[0]).hypot(b[1] - a[1]);
    let mut best: Option<([[f32; 2]; 2], f32)> = None;
    // The stretch being walked: its start, and the way it set off.
    let mut stretch: Option<([f32; 2], f32)> = None;
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        if long(a, b) <= f32::EPSILON {
            continue;
        }
        let heading = (b[1] - a[1]).atan2(b[0] - a[0]);
        let start = match stretch {
            Some((start, way))
                if ((heading - way + PI).rem_euclid(TAU) - PI).abs() <= STRAIGHT_ENOUGH =>
            {
                start
            }
            _ => {
                stretch = Some((a, heading));
                a
            }
        };
        let length = long(start, b);
        if best.is_none_or(|(_, l)| length > l) {
            best = Some(([start, b], length));
        }
    }
    best.map(|(run, length_m)| Label {
        text: name.to_owned(),
        class,
        run,
        length_m,
    })
}

/// Buffers kept between polygons, so triangulating thousands of buildings allocates
/// little.
#[derive(Default)]
struct Triangulation {
    points: Vec<[f64; 2]>,
    holes: Vec<u32>,
    triangles: Vec<u32>,
}

impl Triangulation {
    /// Cuts a polygon (its outside ring and its holes) into triangles, appended to `out`
    /// as map points.
    fn polygon(
        &mut self,
        earcut: &mut earcut::Earcut<f64>,
        p: &geo_types::Polygon<f32>,
        to_map: &impl Fn(geo_types::Coord<f32>) -> [f32; 2],
        out: &mut Vec<[f32; 2]>,
    ) {
        self.points.clear();
        self.holes.clear();
        for (i, ring) in std::iter::once(p.exterior())
            .chain(p.interiors())
            .enumerate()
        {
            if i > 0 {
                self.holes.push(self.points.len() as u32);
            }
            // The ring's last point repeats its first: leave it out.
            let n = ring.0.len().saturating_sub(1);
            self.points.extend(
                ring.0[..n]
                    .iter()
                    .map(|&c| to_map(c))
                    .map(|[x, y]| [f64::from(x), f64::from(y)]),
            );
        }
        earcut.earcut(
            self.points.iter().copied(),
            &self.holes,
            &mut self.triangles,
        );
        out.extend(self.triangles.iter().map(|&i| {
            let [x, y] = self.points[i as usize];
            [x as f32, y as f32]
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::earth::LatLon;

    fn datum() -> Datum {
        Datum::new(LatLon::new(45.3860, -75.6960)).expect("valid")
    }

    #[test]
    fn the_lattice_is_as_good_as_the_exact_conversion() {
        let d = datum();
        for id in [TileId::new(15, 9493, 11737), TileId::new(12, 1186, 1467)] {
            let proj = TileProjection::new(id, &d);
            let worst = (0..=40)
                .flat_map(|j| (0..=40).map(move |i| (f64::from(i) / 40.0, f64::from(j) / 40.0)))
                .map(|(u, v)| proj.to_map(u, v).distance(d.to_map(id.lat_lon(u, v))).0)
                .fold(0.0, f64::max);
            // Zoom 15: under a millimetre. Zoom 12 (7 km across): under 5 cm.
            let limit = if id.z == 15 { 0.001 } else { 0.05 };
            assert!(worst < limit, "{id:?}: {worst} m");
        }
    }

    #[test]
    fn roads_by_class() {
        assert_eq!(
            RoadClass::from_kind("highway", "motorway"),
            Some(RoadClass::Highway)
        );
        assert_eq!(
            RoadClass::from_kind("major_road", "primary"),
            Some(RoadClass::Major)
        );
        assert_eq!(
            RoadClass::from_kind("minor_road", "service"),
            Some(RoadClass::Service)
        );
        assert_eq!(
            RoadClass::from_kind("minor_road", "residential"),
            Some(RoadClass::Minor)
        );
        assert_eq!(RoadClass::from_kind("ferry", ""), None);
        assert!(RoadClass::Highway.width_m() > RoadClass::Minor.width_m());
        assert_eq!(area_of("landuse", "park"), Some(Area::Green));
        assert_eq!(area_of("landcover", "wood"), Some(Area::Wood));
        assert_eq!(area_of("landuse", "pitch"), Some(Area::Pitch));
        assert_eq!(area_of("landuse", "university"), Some(Area::Campus));
        assert_eq!(area_of("landuse", "residential"), None);
        assert_eq!(area_of("buildings", "building"), Some(Area::Building));
    }

    #[test]
    fn a_name_runs_along_the_longest_straight_stretch() {
        let l = label(
            "Bronson Avenue",
            RoadClass::Major,
            &[[100.0, 0.0], [0.0, 0.0]],
        )
        .expect("a label");
        assert_eq!(l.run, [[100.0, 0.0], [0.0, 0.0]]);
        assert_eq!(l.length_m, 100.0);
        // East 20 m, a corner, then north 50 m with a small wander: the second stretch.
        let l = label(
            "x",
            RoadClass::Minor,
            &[[0.0, 0.0], [20.0, 0.0], [20.0, 25.0], [21.0, 50.0]],
        )
        .expect("a label");
        assert_eq!(l.run, [[20.0, 0.0], [21.0, 50.0]]);
        assert!(label("x", RoadClass::Minor, &[[1.0, 1.0], [1.0, 1.0]]).is_none());
    }

    #[test]
    fn a_line_knows_its_box() {
        let l = Line::new(
            LineKind::Waterway,
            false,
            vec![[0.0, 5.0], [10.0, -5.0], [4.0, 0.0]],
        );
        assert_eq!((l.bounds.min, l.bounds.max), ([0.0, -5.0], [10.0, 5.0]));
        let near = Extent::around(&[[12.0, 0.0], [20.0, 1.0]]);
        assert!(!l.bounds.touches(&near));
        assert!(l.bounds.grown(2.0).touches(&near));
        assert!(!Extent::around(&[]).touches(&near));
    }

    #[test]
    fn a_cut_is_no_wall() {
        let ring = |points: &[(f32, f32)]| geo_types::LineString::from(points.to_vec());
        // Whole, inside the tile: one closed line.
        let whole = uncut(
            &ring(&[(1.0, 1.0), (9.0, 1.0), (9.0, 9.0), (1.0, 1.0)]),
            100.0,
        );
        assert_eq!(whole.len(), 1);
        assert_eq!(whole[0].len(), 4);
        // Cut along x = 105, outside: that side is left out, and the rest is two runs.
        let cut = uncut(
            &ring(&[
                (90.0, 1.0),
                (105.0, 1.0),
                (105.0, 9.0),
                (90.0, 9.0),
                (90.0, 1.0),
            ]),
            100.0,
        );
        let points: Vec<usize> = cut.iter().map(Vec::len).collect();
        assert_eq!(points, [2, 3]);
    }

    #[test]
    fn no_tree_on_a_road() {
        let road = |class| Line::new(LineKind::Road(class), false, vec![[0.0, 0.0], [50.0, 0.0]]);
        let (minor, path) = ([road(RoadClass::Minor)], [road(RoadClass::Path)]);
        assert!(on_a_road([20.0, 4.5], &minor));
        assert!(!on_a_road([20.0, 5.5], &minor));
        assert!(!on_a_road([60.0, 0.0], &minor));
        assert!(!on_a_road([20.0, 0.0], &path));
    }

    /// The real tile at Carleton, when `pixi run get street-map` has downloaded it:
    /// buildings, green, water (the Rideau River and Canal), and named major roads.
    #[test]
    fn carleton_decodes() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../../../maps/streets/ottawa.pmtiles"
        );
        let Ok(bytes) = std::fs::read(path) else {
            eprintln!("skipped: no {path} (pixi run get street-map)");
            return;
        };
        let archive = crate::pmtiles::Archive::new(bytes).expect("the extract reads");
        let id = TileId::new(15, 9493, 11737);
        let mvt = archive.tile(id).expect("readable").expect("in the extract");
        let d = datum();
        let t = decode(id, mvt, &d).expect("decodes");
        assert!(t.solids.len() > 50 && t.trees.len() > 100);
        let known = crate::campus::Campus::built_in().expect("reads");
        let ours = |s: &&Solid| s.way.is_some_and(|w| known.building(w).is_some());
        assert!(t.solids.iter().filter(ours).count() > 10);
        for a in [Area::Building, Area::Green, Area::Wood, Area::Water] {
            assert!(t.triangles(a).len() >= 3, "{a:?}");
            assert_eq!(t.triangles(a).len() % 3, 0);
        }
        assert!(t
            .lines
            .iter()
            .any(|l| l.kind == LineKind::Road(RoadClass::Major)));
        // Everything is near Carleton: within the tile (~860 m) of the datum, give or
        // take the tile's buffer.
        let all = t
            .areas
            .iter()
            .flat_map(|(_, v)| v)
            .chain(t.lines.iter().flat_map(|l| &l.points));
        assert!(all
            .into_iter()
            .all(|p| p[0].abs() < 2000.0 && p[1].abs() < 2000.0));
        assert!(t
            .labels
            .iter()
            .any(|l| l.text.contains("Bronson") || l.text.contains("Colonel By")));
    }
}
