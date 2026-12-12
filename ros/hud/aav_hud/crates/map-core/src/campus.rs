//! What we know of Carleton beyond the street map's tiles: each building's look, and the
//! parking lots.
//!
//! | From | What |
//! |---|---|
//! | `tools/campus_buildings.yaml` (built in) | the code (ME), the name, the wall's colour, the storeys, the windows: the one source, shared with the campus world |
//! | `maps/campus/lanes.yaml`, `place.yaml` (`pixi run campus`; optional) | the lane map: each road's centre line, its real width, its way if it is one way; and the box it covers |
//! | `maps/carla/carleton.osm` (`pixi run get carla-osm`; optional) | the other buildings' storeys, and the surface parking lots with their names (P5) |
//!
//! Buildings are matched by their OpenStreetMap way, which the tiles carry too
//! ([`way_of`]).

use std::collections::{HashMap, HashSet};

use hud_core::theme::Rgba;
use serde::Deserialize;
use thiserror::Error;

use crate::{
    earth::{Datum, LatLon},
    geom::Point,
    raven::{Field, FIELDS},
    streets::{Extent, RoadClass, TileShapes},
};

/// The buildings' facts, as built in.
const BUILT_IN_BUILDINGS: &str = include_str!("../../../../../../tools/campus_buildings.yaml");

/// How tall one storey is drawn (as the campus world draws it).
pub const STOREY_M: f32 = 3.6;

/// An OpenStreetMap way's number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Way(pub u64);

/// The way a tile's building came from: Protomaps numbers a feature 2^45 + its way.
#[must_use]
pub fn way_of(feature: u64) -> Option<Way> {
    const WAYS: u64 = 1 << 45;
    (WAYS..WAYS << 1)
        .contains(&feature)
        .then(|| Way(feature - WAYS))
}

/// A wall's windows.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
pub enum Windows {
    /// One beside the other.
    #[default]
    #[serde(rename = "punched")]
    Punched,
    /// A band along each storey.
    #[serde(rename = "ribbon")]
    Ribbon,
    /// Nearly all glass.
    #[serde(rename = "full glass")]
    FullGlass,
    /// Few or none.
    #[serde(rename = "blank", alias = "none")]
    Blank,
}

/// A campus building.
#[derive(Debug, Clone, PartialEq)]
pub struct Building {
    /// Carleton's code for it: ME.
    pub code: Option<String>,
    /// Mackenzie Building.
    pub name: String,
    /// Its walls, as photographed.
    pub wall: Rgba,
    /// Storeys.
    pub storeys: f32,
    /// Its windows.
    pub windows: Windows,
}

/// Where a campus building stands: its walls and its roof, from every tile it is in.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Site {
    /// Its outside walls along the ground, map metres.
    pub walls: Vec<Vec<[f32; 2]>>,
    /// The middle of its roof: the sum of each triangle's, by its area, and the area.
    weighed: [f64; 3],
    /// The middle of its biggest roof triangle, and twice its area.
    biggest: ([f32; 2], f32),
    /// Its roof, as triangles.
    roof: Vec<[f32; 2]>,
}

impl Site {
    fn add(&mut self, walls: &[Vec<[f32; 2]>], roof: &[[f32; 2]]) {
        self.walls.extend(walls.iter().cloned());
        self.roof.extend(roof);
        for [a, b, c] in roof.as_chunks::<3>().0 {
            let area = ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs();
            let middle = [0, 1].map(|i| (a[i] + b[i] + c[i]) / 3.0);
            self.weighed[0] += f64::from(middle[0] * area);
            self.weighed[1] += f64::from(middle[1] * area);
            self.weighed[2] += f64::from(area);
            if area > self.biggest.1 {
                self.biggest = (middle, area);
            }
        }
    }

    /// Whether a point on the ground is under its roof.
    #[must_use]
    pub fn covers(&self, p: Point) -> bool {
        let p = [p.x as f32, p.y as f32];
        let roof = self.roof.as_chunks::<3>().0;
        roof.iter().any(|t| crate::hide::inside(t, p))
    }

    /// How big its roof is, square metres.
    #[must_use]
    pub fn area(&self) -> f64 {
        self.weighed[2] / 2.0
    }

    /// Its middle, on its roof: for a building round a yard, the middle of a big part.
    #[must_use]
    pub fn centre(&self) -> Point {
        let [x, y, area] = self.weighed;
        let middle = [(x / area.max(1e-9)) as f32, (y / area.max(1e-9)) as f32];
        let on_it = self.roof.as_chunks::<3>().0;
        let on_it = on_it.iter().any(|t| crate::hide::inside(t, middle));
        let [x, y] = if on_it { middle } else { self.biggest.0 };
        Point::new(x.into(), y.into())
    }
}

/// A surface parking lot.
#[derive(Debug, Clone, PartialEq)]
pub struct Lot {
    /// P5; None when the map data doesn't name it.
    pub name: Option<String>,
    /// Its outline, map metres, the first point not repeated.
    pub ring: Vec<[f32; 2]>,
}

/// A road of the lane map.
#[derive(Debug, Clone, PartialEq)]
pub struct Road {
    /// Its name; None for most lot aisles and driveways.
    pub name: Option<String>,
    /// What kind of road.
    pub class: RoadClass,
    /// How wide it really is, every lane together, metres.
    pub width_m: f32,
    /// How it is driven.
    pub ways: Ways,
    /// Its centre line, map metres; a one-way road's goes the way it is driven.
    pub points: Vec<[f32; 2]>,
}

/// How a road is driven.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ways {
    /// Both ways.
    Both,
    /// One way: Campus Avenue.
    One,
    /// One way because the other half is its own road beside it, or a roundabout.
    Half,
}

/// The lane map: its roads, and the box they fill. Inside it they replace the tiles'.
#[derive(Debug, Clone, PartialEq)]
pub struct LaneMap {
    /// The small roads first: the order they are drawn in.
    pub roads: Vec<Road>,
    /// The ground it covers.
    pub covers: Extent,
}

/// Why the lane map can't be read.
#[derive(Debug, Error)]
#[error("the lane map: {0}")]
pub struct LaneMapError(#[from] serde_yaml_ng::Error);

#[derive(Deserialize)]
struct LanesFile {
    roads: Vec<RoadEntry>,
    #[serde(default)]
    sides: Vec<RoadEntry>,
}

#[derive(Deserialize)]
struct RoadEntry {
    #[serde(default)]
    name: String,
    kind: String,
    #[serde(default)]
    oneway: bool,
    width: f32,
    points: Vec<[f32; 2]>,
}

#[derive(Deserialize)]
struct PlaceFile {
    /// West, south, east, north.
    #[serde(rename = "box")]
    edges: [f32; 4],
}

/// The other half of a divided road is within this, metres.
const OTHER_HALF_M: f32 = 25.0;

impl LaneMap {
    /// Reads `lanes.yaml` and `place.yaml`.
    ///
    /// # Errors
    ///
    /// [`LaneMapError`] if either isn't what the campus world writes.
    pub fn from_yaml(lanes: &str, place: &str) -> Result<Self, LaneMapError> {
        let file: LanesFile = serde_yaml_ng::from_str(lanes)?;
        let PlaceFile {
            edges: [w, s, e, n],
        } = serde_yaml_ng::from_str(place)?;
        let entries: Vec<RoadEntry> = file.sides.into_iter().chain(file.roads).collect();
        let mut roads: Vec<Road> = entries
            .iter()
            .map(|r| Road {
                name: (!r.name.is_empty()).then(|| r.name.clone()),
                class: class_of(&r.kind),
                width_m: r.width,
                ways: match r.oneway {
                    false => Ways::Both,
                    true if is_half(r, &entries) => Ways::Half,
                    true => Ways::One,
                },
                points: r.points.clone(),
            })
            .collect();
        roads.sort_by_key(|r| r.class);
        Ok(Self {
            roads,
            covers: Extent {
                min: [w, s],
                max: [e, n],
            },
        })
    }

    /// The parts of a line the lane map doesn't cover.
    #[must_use]
    pub fn outside(&self, points: &[[f32; 2]]) -> Vec<Vec<[f32; 2]>> {
        let inside = |p: [f32; 2]| self.covers.touches(&Extent::around(&[p]));
        let mut runs: Vec<Vec<[f32; 2]>> = Vec::new();
        let mut open = false;
        for w in points.windows(2) {
            if inside(w[0]) && inside(w[1]) {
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
}

/// An OpenStreetMap `highway` as our road class.
fn class_of(kind: &str) -> RoadClass {
    match kind.trim_end_matches("_link") {
        "motorway" => RoadClass::Highway,
        "trunk" | "primary" | "secondary" => RoadClass::Major,
        "tertiary" => RoadClass::Medium,
        "unclassified" | "residential" => RoadClass::Minor,
        _ => RoadClass::Service,
    }
}

/// Whether a one-way road is only half of one: a big road's carriageway, a roundabout
/// (no name), or one with another of its name going the other way beside it.
fn is_half(road: &RoadEntry, all: &[RoadEntry]) -> bool {
    if road.name.is_empty() || class_of(&road.kind) >= RoadClass::Major {
        return true;
    }
    let Some((middle, way)) = middle_of(&road.points) else {
        return true;
    };
    all.iter()
        .filter(|o| o.oneway && o.name == road.name)
        .flat_map(|o| o.points.windows(2))
        .any(|w| {
            let (dx, dy) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
            let opposite = dx * way[0] + dy * way[1] < -0.7 * dx.hypot(dy);
            opposite && crate::streets::distance_to(middle, w[0], w[1]) < OTHER_HALF_M
        })
}

/// The middle of a line, and which way it goes there.
fn middle_of(points: &[[f32; 2]]) -> Option<([f32; 2], [f32; 2])> {
    let length: f32 = points
        .windows(2)
        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
        .sum();
    (length > 0.0).then(|| crate::mesh::along(points, length).next())?
}

/// Carleton's buildings and parking lots.
#[derive(Debug, Clone, Default)]
pub struct Campus {
    buildings: HashMap<Way, Building>,
    /// The storeys OpenStreetMap gives other buildings.
    storeys: HashMap<Way, f32>,
    /// Where its buildings stand.
    sites: HashMap<Way, Site>,
    /// The surface lots.
    pub lots: Vec<Lot>,
    /// The lane map, when there is one.
    pub lanes: Option<LaneMap>,
    /// Where the Ravens play.
    pub fields: Vec<Field>,
}

/// Why the buildings' file can't be read.
#[derive(Debug, Error)]
#[error("the campus buildings (tools/campus_buildings.yaml): {0}")]
pub struct CampusError(#[from] serde_yaml_ng::Error);

#[derive(Deserialize)]
struct Entry {
    code: Option<String>,
    name: String,
    colour: String,
    storeys: f32,
    #[serde(default)]
    windows: Windows,
}

impl Campus {
    /// The buildings built in, no parking lots yet.
    ///
    /// # Errors
    ///
    /// [`CampusError`] if the file isn't a list of buildings by way (a test checks it is).
    pub fn built_in() -> Result<Self, CampusError> {
        let entries: HashMap<u64, Entry> = serde_yaml_ng::from_str(BUILT_IN_BUILDINGS)?;
        let buildings = entries
            .into_iter()
            .map(|(way, e)| {
                let building = Building {
                    code: e.code,
                    name: e.name,
                    wall: web_colour(&e.colour).unwrap_or(Rgba::hex(0xb9b4ac)),
                    storeys: e.storeys,
                    windows: e.windows,
                };
                (Way(way), building)
            })
            .collect();
        Ok(Self {
            buildings,
            ..Self::default()
        })
    }

    /// Adds where the campus's buildings stand, from a tile that shows them. Once per tile.
    pub fn add_sites(&mut self, tile: &TileShapes) {
        for solid in &tile.solids {
            if let Some(way) = solid.way.filter(|w| self.buildings.contains_key(w)) {
                let site = self.sites.entry(way).or_default();
                site.add(&solid.walls, &solid.roof);
            }
        }
    }

    /// Where a campus building stands; None when no tile showed it.
    #[must_use]
    pub fn site(&self, way: Way) -> Option<&Site> {
        self.sites.get(&way)
    }

    /// Every campus building whose place is known: its way, where it stands, what it is.
    pub fn sites(&self) -> impl Iterator<Item = (Way, &Site, &Building)> {
        self.sites
            .iter()
            .filter_map(|(way, site)| Some((*way, site, self.building(*way)?)))
    }

    /// Adds what an OpenStreetMap export of the campus says: the surface parking lots and
    /// the other buildings' storeys.
    pub fn add_osm(&mut self, xml: &str, datum: &Datum) {
        for_each_way(xml, |nodes, way| self.add_way(nodes, &way, datum));
    }

    fn add_way(&mut self, nodes: &OsmNodes, way: &OsmWay, datum: &Datum) {
        let points = || -> Vec<[f32; 2]> {
            way.nodes
                .iter()
                .filter_map(|id| {
                    let (lat, lon) = nodes.get(id)?;
                    let at = LatLon::new(lat.parse().ok()?, lon.parse().ok()?);
                    let p = datum.to_map(at);
                    Some([p.x as f32, p.y as f32])
                })
                .collect()
        };
        match way.says() {
            Says::Storeys(id, n) => {
                self.storeys.insert(id, n);
            }
            Says::Field => self.fields.extend(Field::new(&points())),
            Says::Lot => {
                let name = way
                    .tag("name")
                    .or(way.tag("ref"))
                    .filter(|n| is_lot_name(n))
                    .map(str::to_owned);
                let mut ring = points();
                // An outline cut off at the export's edge isn't closed: left out.
                if ring.len() >= 4 && ring.first() == ring.last() {
                    ring.pop();
                    self.lots.push(Lot { name, ring });
                }
            }
            Says::Nothing => {}
        }
    }

    /// The building on this way, if it is one of Carleton's.
    #[must_use]
    pub fn building(&self, way: Way) -> Option<&Building> {
        self.buildings.get(&way)
    }

    /// Every one of Carleton's buildings.
    pub fn buildings(&self) -> impl Iterator<Item = (Way, &Building)> {
        self.buildings.iter().map(|(way, b)| (*way, b))
    }

    /// How tall a building is, if anyone knows: our own file first, then the tile's
    /// height, then OpenStreetMap's storeys.
    #[must_use]
    pub fn height_m(&self, way: Option<Way>, tile: Option<f32>) -> Option<f32> {
        way.and_then(|w| self.building(w))
            .map(|b| b.storeys * STOREY_M)
            .or(tile)
            .or_else(|| way.and_then(|w| self.storeys.get(&w)).map(|n| n * STOREY_M))
    }
}

/// Each node's latitude and longitude, as written, by its number.
type OsmNodes<'a> = HashMap<&'a str, (&'a str, &'a str)>;

/// A way being read.
struct OsmWay<'a> {
    id: &'a str,
    nodes: Vec<&'a str>,
    tags: HashMap<&'a str, &'a str>,
}

/// What a way tells the map.
enum Says {
    /// How many storeys a building has.
    Storeys(Way, f32),
    /// Where the Ravens play.
    Field,
    /// A surface parking lot.
    Lot,
    /// Nothing drawn from here.
    Nothing,
}

impl<'a> OsmWay<'a> {
    fn new(id: &'a str) -> Self {
        Self {
            id,
            nodes: Vec::new(),
            tags: HashMap::new(),
        }
    }

    fn tag(&self, key: &str) -> Option<&'a str> {
        self.tags.get(key).copied()
    }

    fn says(&self) -> Says {
        if self.tag("building").is_some() {
            let storeys = self
                .tag("building:levels")
                .and_then(|v| v.parse::<f32>().ok());
            return match (self.id.parse(), storeys) {
                (Ok(id), Some(n)) => Says::Storeys(Way(id), n.max(1.0)),
                _ => Says::Nothing,
            };
        }
        if FIELDS.contains(&self.id) {
            return Says::Field;
        }
        let on_the_ground = !matches!(self.tag("parking"), Some("underground" | "multi-storey"));
        if self.tag("amenity") == Some("parking") && on_the_ground {
            Says::Lot
        } else {
            Says::Nothing
        }
    }
}

/// Reads an OpenStreetMap export: each way as it closes, with the nodes read so far (an
/// export writes its nodes first).
fn for_each_way<'a>(xml: &'a str, mut each: impl FnMut(&OsmNodes<'a>, OsmWay<'a>)) {
    let mut nodes: OsmNodes = HashMap::new();
    let mut way: Option<OsmWay> = None;
    for tag in xml.split('<').skip(1) {
        let kind = tag.split([' ', '>', '/']).next().unwrap_or_default();
        match kind {
            "node" => {
                if let (Some(id), Some(lat), Some(lon)) = (
                    attribute(tag, "id"),
                    attribute(tag, "lat"),
                    attribute(tag, "lon"),
                ) {
                    nodes.insert(id, (lat, lon));
                }
            }
            "way" => way = attribute(tag, "id").map(OsmWay::new),
            "nd" => {
                if let (Some(w), Some(id)) = (way.as_mut(), attribute(tag, "ref")) {
                    w.nodes.push(id);
                }
            }
            "tag" => {
                if let (Some(w), Some(k), Some(v)) =
                    (way.as_mut(), attribute(tag, "k"), attribute(tag, "v"))
                {
                    w.tags.insert(k, v);
                }
            }
            // "</way>": its name is empty, split at the slash.
            "" if tag.starts_with("/way") => {
                if let Some(w) = way.take() {
                    each(&nodes, w);
                }
            }
            _ => {}
        }
    }
}

/// An OpenStreetMap export with only what [`Campus::add_osm`] reads from it: the same
/// lots, fields and storeys from 1 % of the bytes, for a browser over the car's WiFi.
#[must_use]
pub fn brief_osm(xml: &str) -> String {
    use std::fmt::Write as _;
    const TAGS: [&str; 6] = [
        "building",
        "building:levels",
        "amenity",
        "parking",
        "name",
        "ref",
    ];
    let mut written: HashSet<&str> = HashSet::new();
    let (mut points, mut ways) = (String::new(), String::new());
    for_each_way(xml, |nodes, way| {
        let says = way.says();
        if matches!(says, Says::Nothing) {
            return;
        }
        // Writing to a String never fails.
        let _ = write!(ways, "<way id=\"{}\">", way.id);
        if !matches!(says, Says::Storeys(..)) {
            for &id in &way.nodes {
                let Some((lat, lon)) = nodes.get(id) else {
                    continue;
                };
                if written.insert(id) {
                    let _ = writeln!(points, "<node id=\"{id}\" lat=\"{lat}\" lon=\"{lon}\"/>");
                }
                let _ = write!(ways, "<nd ref=\"{id}\"/>");
            }
        }
        for key in TAGS {
            if let Some(value) = way.tag(key) {
                let _ = write!(ways, "<tag k=\"{key}\" v=\"{value}\"/>");
            }
        }
        ways.push_str("</way>\n");
    });
    format!(
        "<osm version=\"0.6\">\n<note>(c) OpenStreetMap contributors, ODbL</note>\n\
         {points}{ways}</osm>\n"
    )
}

/// A tag's attribute: `attribute(r#"nd ref="12"/>"#, "ref")` is `12`.
fn attribute<'a>(tag: &'a str, key: &str) -> Option<&'a str> {
    tag.match_indices(key).find_map(|(i, _)| {
        let before = tag[..i].ends_with(char::is_whitespace);
        let rest = tag[i + key.len()..].strip_prefix("=\"")?;
        before.then(|| rest.split('"').next())?
    })
}

/// "P5": the lots Carleton numbers, not a city street's lot.
fn is_lot_name(name: &str) -> bool {
    name.strip_prefix('P')
        .is_some_and(|n| (1..=2).contains(&n.len()) && n.bytes().all(|b| b.is_ascii_digit()))
}

/// "#9f9494".
fn web_colour(text: &str) -> Option<Rgba> {
    let hex = text.strip_prefix('#').filter(|h| h.len() == 6)?;
    u32::from_str_radix(hex, 16).ok().map(Rgba::hex)
}

#[cfg(test)]
impl Campus {
    /// One building, for the tests.
    pub(crate) fn named(way: Way, code: &str, name: &str) -> Self {
        let mut campus = Self::default();
        campus.add_named(way, code, name);
        campus
    }

    /// One more.
    pub(crate) fn add_named(&mut self, way: Way, code: &str, name: &str) {
        let building = Building {
            code: Some(code.to_owned()),
            name: name.to_owned(),
            wall: Rgba::WHITE,
            storeys: 3.0,
            windows: Windows::default(),
        };
        self.buildings.insert(way, building);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_built_in_buildings_read() {
        let campus = Campus::built_in().expect("the file reads");
        let me = campus.building(Way(220_485_352)).expect("Mackenzie");
        assert_eq!(me.code.as_deref(), Some("ME"));
        assert!(me.name.contains("Mackenzie"));
        assert!(campus.buildings().count() >= 45);
        for (way, b) in campus.buildings() {
            assert!(b.storeys >= 1.0 && b.storeys < 30.0, "{way:?}: {b:?}");
        }
    }

    #[test]
    fn a_tiles_building_knows_its_way() {
        assert_eq!(way_of(35_184_592_574_184), Some(Way(220_485_352)));
        assert_eq!(way_of(220_485_352), None);
        assert_eq!(way_of(0), None);
    }

    #[test]
    fn heights_come_from_the_best_source() {
        let mut campus = Campus::built_in().expect("reads");
        campus.storeys.insert(Way(5), 2.0);
        let mackenzie = campus.building(Way(220_485_352)).expect("there").storeys;
        let of = |way, tile| campus.height_m(way, tile);
        assert_eq!(
            of(Some(Way(220_485_352)), Some(99.0)),
            Some(mackenzie * STOREY_M)
        );
        assert_eq!(of(Some(Way(5)), Some(11.0)), Some(11.0));
        assert_eq!(of(Some(Way(5)), None), Some(2.0 * STOREY_M));
        assert_eq!(of(Some(Way(6)), None), None);
        assert_eq!(of(None, None), None);
    }

    const OSM: &str = r#"<?xml version="1.0"?>
<osm><note>hello</note>
  <node id="1" lat="45.3860000" lon="-75.6960000" version="5"/>
  <node id="2" lat="45.3870000" lon="-75.6960000"/>
  <node id="3" lat="45.3870000" lon="-75.6950000"><tag k="natural" v="tree"/></node>
  <way id="10" uid="7"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="1"/>
    <tag k="amenity" v="parking"/><tag k="name" v="P5"/></way>
  <way id="11"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="1"/>
    <tag k="building" v="yes"/><tag k="building:levels" v="3"/></way>
  <way id="12"><nd ref="1"/><nd ref="2"/><nd ref="3"/>
    <tag k="amenity" v="parking"/><tag k="name" v="P6"/></way>
  <way id="13"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="1"/>
    <tag k="amenity" v="parking"/><tag k="ref" v="4943"/></way>
  <way id="14"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="1"/>
    <tag k="amenity" v="parking"/><tag k="parking" v="underground"/></way>
</osm>"#;

    #[test]
    fn lots_and_storeys_from_openstreetmap() {
        let datum = Datum::new(LatLon::new(45.3860, -75.6960)).expect("valid");
        let mut campus = Campus::default();
        campus.add_osm(OSM, &datum);
        let names: Vec<_> = campus.lots.iter().map(|l| l.name.as_deref()).collect();
        // P6's outline is cut off, 14 is underground, 13's number isn't Carleton's.
        assert_eq!(names, [Some("P5"), None]);
        let ring = &campus.lots[0].ring;
        assert_eq!(ring.len(), 3);
        assert!(ring[0][0].abs() < 0.01 && (ring[1][1] - 111.0).abs() < 1.0);
        assert_eq!(campus.height_m(Some(Way(11)), None), Some(3.0 * STOREY_M));
    }

    #[test]
    fn the_brief_export_says_the_same() {
        let datum = Datum::new(LatLon::new(45.3860, -75.6960)).expect("valid");
        let read = |xml: &str| {
            let mut campus = Campus::default();
            campus.add_osm(xml, &datum);
            (campus.lots, campus.storeys, campus.fields.len())
        };
        let brief = brief_osm(OSM);
        assert_eq!(read(&brief), read(OSM));
        assert!(brief.contains("OpenStreetMap contributors"), "the credit");
        assert!(!brief.contains("natural") && !brief.contains("underground"));
        assert_eq!(brief_osm(&brief), brief, "nothing more to leave out");
        // The real export, when `pixi run get carla-osm` has downloaded it.
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../../../maps/carla/carleton.osm"
        );
        let Ok(whole) = std::fs::read_to_string(path) else {
            eprintln!("skipped: no {path} (pixi run get carla-osm)");
            return;
        };
        let brief = brief_osm(&whole);
        assert_eq!(read(&brief), read(&whole));
        assert!(
            brief.len() * 50 < whole.len(),
            "{} of {}",
            brief.len(),
            whole.len()
        );
    }

    const LANES: &str = "
roads:
- {kind: tertiary, name: Campus Avenue, oneway: true, width: 7.0, points: [[0, 0], [0, 100]]}
- {kind: tertiary, name: University Drive, oneway: true, width: 7.0, points: [[50, 0], [50, 40]]}
- {kind: tertiary, name: University Drive, oneway: true, width: 7.0, points: [[60, 80], [60, 0]]}
- {kind: primary, name: Bronson Avenue, oneway: true, width: 10.5, points: [[90, 0], [300, 0]]}
- {kind: tertiary, name: '', oneway: true, width: 7.0, points: [[80, 0], [85, 5]]}
sides:
- {kind: service, markings: false, width: 5.0, points: [[0, 50], [40, 50]]}
";

    #[test]
    fn the_lane_map_knows_a_one_way_road_from_half_a_road() {
        let map = LaneMap::from_yaml(LANES, "box: [-100, -100, 200, 100]").expect("reads");
        let ways = |name: &str| {
            let named = |r: &&Road| r.name.as_deref() == Some(name);
            map.roads
                .iter()
                .filter(named)
                .map(|r| r.ways)
                .collect::<Vec<_>>()
        };
        assert_eq!(ways("Campus Avenue"), [Ways::One]);
        assert_eq!(ways("University Drive"), [Ways::Half, Ways::Half]);
        assert_eq!(ways("Bronson Avenue"), [Ways::Half]);
        // The small ones first, so the big ones are drawn over them.
        assert_eq!(map.roads[0].class, RoadClass::Service);
        assert_eq!(map.roads[0].ways, Ways::Both);
        assert_eq!(map.roads[0].width_m, 5.0);
    }

    #[test]
    fn the_tiles_roads_go_on_where_the_lane_map_ends() {
        let map = LaneMap::from_yaml(LANES, "box: [-100, -100, 200, 100]").expect("reads");
        assert!(map.outside(&[[0.0, 0.0], [50.0, 0.0]]).is_empty());
        let out = map.outside(&[[0.0, 0.0], [190.0, 0.0], [210.0, 0.0], [300.0, 0.0]]);
        assert_eq!(out, [vec![[190.0, 0.0], [210.0, 0.0], [300.0, 0.0]]]);
        assert!(LaneMap::from_yaml("roads: 3", "box: [0, 0, 1, 1]").is_err());
    }

    #[test]
    fn attributes_are_whole_words() {
        let tag = r#"node uid="7" id="3" lat="1.5"/>"#;
        assert_eq!(attribute(tag, "id"), Some("3"));
        assert_eq!(attribute(tag, "lon"), None);
    }
}
