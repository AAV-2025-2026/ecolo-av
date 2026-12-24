//! The browser's MAP view as the dash's bright campus map (TODO 330): what to fetch for it,
//! and its shapes, made by the dash's own code (`map-core`) in the dash's own colours
//! (`hud-core`'s themes `campus` and `campus_dark`). No Bevy, tested; `aav_web_views` draws it.
//!
//! ```text
//!  /api/streets ──▶ the street map's address, or null: the plain map, and why
//!       │
//!       ├─▶ ottawa.pmtiles, bytes 0-16383 (its directory), then each tile's own bytes
//!       ├─▶ lanes.yaml, place.yaml        the campus's roads at their real width
//!       └─▶ lots.osm                      the parking lots, the fields, the storeys
//!       ▼
//!  Archive ─▶ map_core::streets ─▶ map_core::mesh ─▶ [`CampusMap::take_new`]
//! ```
//!
//! | Rule | Why |
//! |---|---|
//! | the street map is read in parts (HTTP ranges), only the tiles in view | 41 MB whole, about 35 KB a tile |
//! | one tile made into triangles a call | a frame never waits for two |
//! | anything missing: said in [`CampusMap::words`], never blank | no street map: the plain map; no lots: a map without lots |

use std::collections::{BTreeMap, BTreeSet};

use hud_core::theme::{Illustrated, Rgba, ThemeName};
use map_core::{
    campus::{Campus, LaneMap},
    earth::{Datum, BUILT_IN_NAVSAT_YAML},
    geom::Point,
    grid::Bounds,
    hide::Eye,
    mesh::{self, Batch, Detail, TileMesh},
    pmtiles::{self, Archive, PmtilesError},
    signs,
    streets::{self, Label, TileShapes},
    stroke::{stroke, Pen},
    tiles::{self, TileId},
    view::{PixelsPerMetre, Tilt, View},
};
use serde::Deserialize;

use crate::{
    map_look::MapLook,
    view::{worth_again, MapSource, Source, TRIES},
};

/// `aav_web`'s street map (`--maps DIR` with `DIR/streets/ottawa.pmtiles`): its address and
/// the lots', or `null`.
pub const STREETS_API: &str = "/api/streets";
/// The tiles' zoom: the deepest, the only one with single buildings. The map view is never
/// far out (300 m).
const ZOOM: u8 = tiles::MAX_ZOOM;
/// Ground past the view's edge also fetched, m: a tall building just under the view shows,
/// and a moving car finds its next tile there.
const MARGIN_M: f64 = 90.0;
/// Tiles kept at most: the whole campus is about nine.
const KEPT: usize = 16;
/// After a file's address: read only this part of it (`#bytes=0-99`, both ends in). A
/// fragment never leaves the browser; `aav_web_views`' `assets` makes a `Range` of it.
pub const PART: &str = "#bytes=";

/// A file's address, and the part of it wanted (its first byte, and the one after its
/// last).
#[must_use]
pub fn part_of(path: &str) -> (&str, Option<(u64, u64)>) {
    let Some((file, part)) = path.split_once('#') else {
        return (path, None);
    };
    let range = part.strip_prefix("bytes=").and_then(|r| {
        let (a, b) = r.split_once('-')?;
        Some((a.parse().ok()?, b.parse::<u64>().ok()?.checked_add(1)?))
    });
    (file, range)
}

/// The address of bytes `from` to `to` (not one of them) of a file.
fn part_path(file: &str, from: u64, to: u64) -> String {
    format!("{file}{PART}{from}-{}", to.saturating_sub(1))
}

/// [`STREETS_API`]'s answer.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
struct Listed {
    /// The street map's address.
    file: String,
    /// The trimmed OpenStreetMap export's, when that computer has one.
    #[serde(default)]
    lots: Option<String>,
}

/// How far it is.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
enum State {
    /// Not asked for: the plain map (the tests, a window without a map).
    #[default]
    Off,
    /// Nothing heard yet.
    Asking,
    /// The street map's address is known; its directory isn't read yet.
    Opening(Listed),
    /// Tiles come.
    Ready(Listed),
    /// No street map: the plain map, and why.
    Plain(String),
}

/// What a fetched file is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum For {
    /// The list.
    Streets,
    /// The street map's header and directory.
    Directory,
    /// More of the street map, from this byte on.
    Part(u64),
    /// The lane map, and the box it covers.
    Lanes,
    Place,
    /// The lots.
    Lots,
}

/// Which of the map's drawings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Piece {
    /// One street map tile.
    Tile(TileId),
    /// The campus's own: its lots, its fields, the lane map's roads.
    Campus,
}

/// What is kept of a tile once it is drawn: for the names and what a building covers.
#[derive(Debug, Clone, Default)]
struct Kept {
    shapes: TileShapes,
    heights: Vec<f32>,
}

/// The campus map: its files, its tiles, its colours.
#[derive(Debug)]
pub struct CampusMap {
    state: State,
    look: Illustrated,
    datum: Option<Datum>,
    campus: Campus,
    lanes: Option<String>,
    place: Option<String>,
    /// Asked for and not come, and what each is for.
    out: BTreeMap<String, For>,
    /// Asked for (come or not): never again.
    asked: BTreeSet<String>,
    failed: BTreeMap<String, u32>,
    archive: Option<Archive>,
    /// The directory was longer than [`pmtiles::START`]: its own address, to ask for.
    reread: Option<String>,
    /// The campus's own drawing is made: the tiles may be (they leave its roads out).
    campus_made: bool,
    /// Each tile made; `None`: the file has none there, or it can't be read.
    tiles: BTreeMap<TileId, Option<Kept>>,
    seen: Option<Bounds>,
    wanted: Vec<TileId>,
    new: Vec<(Piece, TileMesh)>,
    gone: Vec<Piece>,
    /// Bytes come, as they are after unzipping.
    pub bytes: u64,
    /// What couldn't be read, for the status line.
    pub errors: Vec<String>,
}

impl Default for CampusMap {
    /// Off: the plain map.
    fn default() -> Self {
        Self {
            state: State::Off,
            look: Illustrated::FRESH,
            datum: Datum::from_navsat_yaml(BUILT_IN_NAVSAT_YAML).ok(),
            campus: Campus::default(),
            lanes: None,
            place: None,
            out: BTreeMap::new(),
            asked: BTreeSet::new(),
            failed: BTreeMap::new(),
            archive: None,
            reread: None,
            campus_made: false,
            tiles: BTreeMap::new(),
            seen: None,
            wanted: Vec::new(),
            new: Vec::new(),
            gone: Vec::new(),
            bytes: 0,
            errors: Vec::new(),
        }
    }
}

/// The colours a page's `#map-theme=` asks for: `campus` (the default, and for a theme with
/// no illustrated map), or `campus_dark`.
#[must_use]
pub fn colours(theme: Option<&str>) -> Illustrated {
    let asked = theme.and_then(|t| t.parse::<ThemeName>().ok());
    asked
        .and_then(|t| t.theme().illustrated)
        .or(ThemeName::Campus.theme().illustrated)
        .unwrap_or(Illustrated::FRESH)
}

impl CampusMap {
    /// The campus map in these colours; it asks `aav_web` for its street map first.
    #[must_use]
    pub fn asking(look: Illustrated) -> Self {
        Self {
            state: State::Asking,
            look,
            // A test checks the file built in reads.
            campus: Campus::built_in().unwrap_or_default(),
            ..Self::default()
        }
    }

    /// Its colours.
    #[must_use]
    pub fn look(&self) -> &Illustrated {
        &self.look
    }

    /// Whether the plain map (the chunks' grey squares and blocks) is drawn instead.
    #[must_use]
    pub fn is_plain(&self) -> bool {
        matches!(self.state, State::Off | State::Plain(_))
    }

    /// For the status line: why the map is plain, or how far the campus map is.
    #[must_use]
    pub fn words(&self) -> Option<String> {
        match &self.state {
            State::Off => None,
            State::Plain(why) => Some(format!("PLAIN MAP: {why}")),
            State::Asking | State::Opening(_) => Some("campus map: reading".to_owned()),
            State::Ready(_) => Some(format!(
                "campus map: {} tiles, {:.2} MB",
                self.tiles.values().flatten().count(),
                self.bytes as f64 / 1e6
            )),
        }
    }

    /// The map started again (a new `rev`): everything asked for anew, in the same colours.
    pub fn start_again(&mut self) {
        if self.state == State::Off {
            return;
        }
        let mut gone: Vec<Piece> = std::mem::take(&mut self.gone);
        gone.extend(
            self.tiles
                .iter()
                .filter(|(_, t)| t.is_some())
                .map(|(id, _)| Piece::Tile(*id)),
        );
        gone.push(Piece::Campus);
        *self = Self {
            gone,
            seen: self.seen,
            ..Self::asking(self.look)
        };
    }

    /// The ground the view shows now: its tiles are fetched.
    pub fn look_at(&mut self, seen: Bounds) {
        self.seen = Some(seen);
    }

    /// The drawings made since the last call.
    pub fn take_new(&mut self) -> Vec<(Piece, TileMesh)> {
        std::mem::take(&mut self.new)
    }

    /// The drawings no longer wanted, since the last call.
    pub fn take_gone(&mut self) -> Vec<Piece> {
        std::mem::take(&mut self.gone)
    }

    /// Whether a file's answer is this map's.
    #[must_use]
    pub fn owns(&self, path: &str) -> bool {
        self.out.contains_key(path)
    }

    /// Asks for a file once.
    fn ask(&mut self, path: String, what: For, want: &mut Vec<String>) {
        if self.asked.insert(path.clone()) {
            self.out.insert(path.clone(), what);
            want.push(path);
        }
    }

    /// The files wanted now and not yet asked for; and one more tile made, when one is
    /// ready.
    pub fn wanted(&mut self, source: &Source) -> Vec<String> {
        let mut want = Vec::new();
        match (&self.state, source) {
            (State::Off | State::Plain(_), _) | (_, Source::Asking) => {}
            (_, Source::Assets) => {
                // The whole model only (`--views-assets`): no map folder, so no streets.
                self.state = State::Plain("aav_web runs without --maps".to_owned());
            }
            (State::Asking, Source::Maps(_)) => {
                self.ask(STREETS_API.to_owned(), For::Streets, &mut want);
            }
            (State::Opening(listed) | State::Ready(listed), Source::Maps(map)) => {
                let listed = listed.clone();
                self.ask_whole(&listed, map, &mut want);
                self.make_campus();
                if self.campus_made {
                    self.next_tiles(&listed.file, &mut want);
                }
            }
        }
        want
    }

    /// The files read whole: the directory, the lane map, the lots.
    fn ask_whole(&mut self, listed: &Listed, map: &MapSource, want: &mut Vec<String>) {
        if self.archive.is_none() {
            let first = part_path(&listed.file, 0, pmtiles::START);
            self.ask(first, For::Directory, want);
        }
        if let Some(longer) = self.reread.take() {
            self.ask(longer, For::Directory, want);
        }
        // `#map`: the world view asks for the same lanes.yaml as its own (one canvas).
        self.ask(format!("{}#map", map.url("lanes.yaml")), For::Lanes, want);
        self.ask(format!("{}#map", map.url("place.yaml")), For::Place, want);
        if let Some(lots) = &listed.lots {
            self.ask(lots.clone(), For::Lots, want);
        }
    }

    /// A file came, or won't.
    pub fn came(&mut self, path: &str, bytes: Result<Vec<u8>, String>) {
        let Some(what) = self.out.remove(path) else {
            return;
        };
        let bytes = match bytes {
            Ok(b) => {
                self.bytes += b.len() as u64;
                b
            }
            Err(why) => {
                self.did_not_come(path, what, &why);
                return;
            }
        };
        let text = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
        match what {
            For::Streets => match serde_saphyr::from_slice::<Option<Listed>>(&bytes) {
                Ok(Some(listed)) => self.state = State::Opening(listed),
                // An older aav_web, or its answer for a computer without the file.
                Ok(None) | Err(_) => self.no_street_map(),
            },
            For::Directory => self.open(bytes),
            For::Part(from) => {
                if let Some(a) = &mut self.archive {
                    a.add(from, bytes);
                }
            }
            For::Lanes => self.lanes = Some(text(&bytes)),
            For::Place => self.place = Some(text(&bytes)),
            For::Lots => {
                if let Some(datum) = &self.datum {
                    self.campus.add_osm(&text(&bytes), datum);
                }
            }
        }
    }

    fn no_street_map(&mut self) {
        self.state =
            State::Plain("no street map on that computer (pixi run get street-map)".to_owned());
    }

    fn did_not_come(&mut self, path: &str, what: For, why: &str) {
        let tries = self.failed.entry(path.to_owned()).or_default();
        *tries += 1;
        if worth_again(why) && *tries < TRIES {
            self.asked.remove(path);
            return;
        }
        match what {
            For::Streets => self.no_street_map(),
            For::Directory => {
                self.state = State::Plain(format!("the street map didn't come: {why}"));
            }
            // A hole in the map, or no lots: the rest is still right.
            For::Part(_) | For::Lanes | For::Place | For::Lots => {
                let file = part_of(path).0;
                self.errors.push(format!("{file}: {why}"));
            }
        }
    }

    /// The street map's first bytes: its directory, or more of it wanted.
    fn open(&mut self, bytes: Vec<u8>) {
        let State::Opening(listed) = &self.state else {
            return;
        };
        match Archive::new(bytes) {
            Ok(archive) => {
                self.archive = Some(archive);
                self.state = State::Ready(listed.clone());
            }
            Err(PmtilesError::Truncated(_, to)) if to > pmtiles::START => {
                // A bigger directory than most: asked again, all of it.
                let path = part_path(&listed.file, 0, to);
                if self.asked.contains(&path) {
                    self.state = State::Plain("the street map is cut short".to_owned());
                } else {
                    self.reread = Some(path);
                }
            }
            Err(why) => self.state = State::Plain(format!("the street map: {why}")),
        }
    }

    /// The campus's own drawing, once its files are in (or won't come).
    fn make_campus(&mut self) {
        let waiting = self
            .out
            .values()
            .any(|w| matches!(w, For::Lanes | For::Place | For::Lots));
        if self.campus_made || waiting || !matches!(self.state, State::Ready(_)) {
            return;
        }
        if let (Some(lanes), Some(place)) = (self.lanes.take(), self.place.take()) {
            match LaneMap::from_yaml(&lanes, &place) {
                Ok(map) => self.campus.lanes = Some(map),
                Err(why) => self.errors.push(format!("lanes.yaml: {why}")),
            }
        }
        let drawn = mesh::campus(&self.campus, &self.look, Detail::Map);
        self.new.push((Piece::Campus, drawn));
        self.campus_made = true;
    }

    /// Asks for the tiles in view, makes one that has come, lets go of the far ones.
    fn next_tiles(&mut self, file: &str, want: &mut Vec<String>) {
        let (Some(seen), Some(datum)) = (self.seen, self.datum) else {
            return;
        };
        let by = Point::new(MARGIN_M, MARGIN_M);
        let seen = Bounds {
            min: seen.min - by,
            max: seen.max + by,
        };
        self.wanted = tiles::covering(&datum, seen, ZOOM);
        let missing: Vec<TileId> = self
            .wanted
            .iter()
            .copied()
            .filter(|id| !self.tiles.contains_key(id))
            .collect();
        for id in missing {
            let Some(archive) = &self.archive else {
                return;
            };
            match archive.tile(id) {
                Err(PmtilesError::Truncated(from, to)) => {
                    self.ask(part_path(file, from, to), For::Part(from), want);
                }
                Ok(Some(mvt)) => {
                    self.make_tile(id, mvt, &datum);
                    break;
                }
                Ok(None) => {
                    self.tiles.insert(id, None);
                }
                Err(why) => {
                    self.errors.push(format!("street tile {id:?}: {why}"));
                    self.tiles.insert(id, None);
                }
            }
        }
        self.let_go_far();
    }

    fn make_tile(&mut self, id: TileId, mvt: Vec<u8>, datum: &Datum) {
        let mut shapes = match streets::decode(id, mvt, datum) {
            Ok(shapes) => shapes,
            Err(why) => {
                self.errors.push(format!("street tile {id:?}: {why}"));
                self.tiles.insert(id, None);
                return;
            }
        };
        self.campus.add_sites(&shapes);
        let mut drawn = mesh::tile(&shapes, &self.look, &self.campus, Detail::Map);
        let heights = std::mem::take(&mut drawn.heights);
        self.new.push((Piece::Tile(id), drawn));
        // Only the names and the buildings are asked about again.
        shapes.areas = Vec::new();
        shapes.lines = Vec::new();
        shapes.outlines = Vec::new();
        shapes.trees = Vec::new();
        self.tiles.insert(id, Some(Kept { shapes, heights }));
    }

    /// Past [`KEPT`] tiles, the ones farthest from the view go (never one in view).
    fn let_go_far(&mut self) {
        let Some(middle) = self.wanted.first().copied() else {
            return;
        };
        while self.tiles.len() > KEPT {
            let away = |t: &TileId| {
                (f64::from(t.x) - f64::from(middle.x)).hypot(f64::from(t.y) - f64::from(middle.y))
            };
            let Some(far) = self
                .tiles
                .keys()
                .copied()
                .filter(|t| !self.wanted.contains(t))
                .max_by(|a, b| away(a).total_cmp(&away(b)))
            else {
                return;
            };
            self.tiles.remove(&far);
            self.gone.push(Piece::Tile(far));
        }
    }

    /// The tiles in view made, and all of them.
    #[must_use]
    pub fn tiles_in(&self) -> (usize, usize) {
        let made = |t: &&TileId| self.tiles.contains_key(t);
        (self.wanted.iter().filter(made).count(), self.wanted.len())
    }

    /// The files come, and all asked for so far.
    #[must_use]
    pub fn files_in(&self) -> (usize, usize) {
        (self.asked.len() - self.out.len(), self.asked.len())
    }

    /// The campus's buildings and lots, for the pins and the tags.
    #[must_use]
    pub fn campus(&self) -> &Campus {
        &self.campus
    }

    /// The street names of the tiles held.
    pub fn labels(&self) -> impl Iterator<Item = &Label> {
        self.tiles.values().flatten().flat_map(|t| &t.shapes.labels)
    }

    /// Whether a building covers a point of the ground, seen at this tilt.
    pub fn covers(&self, tilt: Tilt) -> impl Fn([f32; 2]) -> bool + '_ {
        let eye = Eye::new(tilt);
        move |p| {
            self.tiles.values().flatten().any(|t| {
                let mut solids = t.shapes.solids.iter().zip(&t.heights);
                solids.any(|(solid, height)| eye.hides(solid, *height, p))
            })
        }
    }
}

/// The dash's view of the ground for this look: `centre` (map, m) in the middle,
/// `px_per_m` across the screen.
#[must_use]
pub fn view(look: MapLook, centre: [f64; 2], car_yaw: f64, px_per_m: f64) -> View {
    let tilt = look.tilt();
    let mut view = View::default();
    view.centre = Point::new(centre[0], centre[1]);
    view.scale = PixelsPerMetre(px_per_m);
    view.tilt = Tilt {
        turn: std::f64::consts::FRAC_PI_2 - look.up_angle(car_yaw),
        squash: tilt.cos(),
        rise: rise(look),
    };
    view
}

/// How long a metre of height is up the screen: as on the dash, a little more than true, so
/// a low building still has walls; nothing straight from above.
#[must_use]
pub fn rise(look: MapLook) -> f64 {
    if look.tilt() > 0.0 {
        Tilt::RAISED.rise
    } else {
        0.0
    }
}

/// The route, painted on the ground: its edge, its line, its arrows, and the faint line that
/// shows through the buildings over it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Route {
    /// Wider than the line.
    pub edge: Batch,
    /// The line.
    pub line: Batch,
    /// Where no building is in front.
    pub arrows: Batch,
    /// Over everything, see-through.
    pub faint: Batch,
}

/// The one-way roads' arrows (map-core's, as the dash draws them) as triangles.
#[must_use]
pub fn way_arrows(campus: &Campus, look: &Illustrated, view: &View, u: f32) -> Batch {
    let mut out = Batch::default();
    for p in signs::way_arrows(campus, view, u).into_iter().flatten() {
        corner(&mut out, [p.x as f32, p.y as f32], look.way_arrow);
    }
    out
}

/// Between two arrows, reference pixels: far out, and close in (the map window's,
/// `map-app`'s `ARROWS_APART`).
const ARROWS_APART: (f32, f32) = (80.0, 110.0);

/// The route as triangles on the ground, as the map window draws it (Ben's Fresh look,
/// 9 Dec): bold blue with a navy edge, white arrows evenly apart, faint through the
/// buildings over it. `k`: pixels a metre; `u`: the window's scale (1 at 1600 x 900);
/// `covered`: whether a building is in front of a point.
#[must_use]
pub fn route(
    plan: &[[f64; 2]],
    look: &Illustrated,
    k: f32,
    u: f32,
    covered: impl Fn([f32; 2]) -> bool,
) -> Route {
    let mut out = Route::default();
    if !(k > 0.0 && u > 0.0) {
        return out;
    }
    // A plan has a point every few centimetres: two pixels apart is enough.
    let points = thinned(plan, 2.0 * u / k);
    if points.len() < 2 {
        return out;
    }
    let line = (k * 4.8).clamp(11.0 * u, 20.0 * u);
    let lay = |batch: &mut Batch, path: &[[f32; 2]], px: f32, colour: Rgba| {
        stroke(path, Pen::new(px, k), |p| corner(batch, p, colour));
    };
    lay(&mut out.edge, &points, line * 1.38, look.route_edge);
    lay(&mut out.line, &points, line, look.route);
    lay(&mut out.faint, &points, line * 0.42, look.route.alpha(115));
    let z = line / 12.0 * 1.3 / k;
    let t = ((line / u - 11.0) / 9.0).clamp(0.0, 1.0);
    let apart = ARROWS_APART.0 + (ARROWS_APART.1 - ARROWS_APART.0) * t;
    for (at, way) in mesh::along(&points, apart * u / k) {
        if covered(at) {
            continue;
        }
        let side = [-way[1], way[0]];
        let place = |along: f32, across: f32| {
            [0, 1].map(|i| at[i] + way[i] * along * z + side[i] * across * z)
        };
        let chevron = [place(-3.0, 3.4), place(2.0, 0.0), place(-3.0, -3.4)];
        lay(&mut out.arrows, &chevron, line * 0.24, look.arrow);
    }
    out
}

/// A path with its points at least `by` metres apart, its end kept.
fn thinned(path: &[[f64; 2]], by: f32) -> Vec<[f32; 2]> {
    let mut out: Vec<[f32; 2]> = Vec::new();
    for p in path {
        let p = [p[0] as f32, p[1] as f32];
        let far = |q: &[f32; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) >= by;
        if out.last().is_none_or(far) {
            out.push(p);
        }
    }
    let end = path.last().map(|p| [p[0] as f32, p[1] as f32]);
    if let (Some(end), Some(last)) = (end, out.last().copied()) {
        if end != last {
            out.push(end);
        }
    }
    out
}

/// One corner on the ground with nothing but a colour.
fn corner(batch: &mut Batch, p: [f32; 2], colour: Rgba) {
    batch.at.push([p[0], p[1], 0.0]);
    batch.push.push([0.0; 3]);
    batch.extra.push([-1.0; 2]);
    batch.colour.push([colour.r, colour.g, colour.b, colour.a]);
}

/// The dash's arrow for a car, its way along x: each corner's `push` in pixels at the
/// smallest size, `at` the car's own middle.
#[must_use]
pub fn car_arrow(body: Rgba, edge: Rgba) -> Batch {
    let mut out = Batch::default();
    let mut add = |p: [f32; 2], colour: Rgba| {
        corner(&mut out, [0.0, 0.0], colour);
        if let Some(push) = out.push.last_mut() {
            *push = [p[0], p[1], 0.0];
        }
    };
    let [tip, right, notch, left] = [[18.0, 0.0], [-12.0, 12.0], [-6.0, 0.0], [-12.0, -12.0]];
    for p in [tip, left, notch, tip, notch, right] {
        add(p, body);
    }
    // Round and round once more, so the join at the tip is as clean as the others.
    let round = [tip, right, notch, left, tip, right];
    stroke(&round, Pen::new(2.2, 1.0), |p| add(p, edge));
    out
}

/// How many times its smallest size the arrow is drawn, pixels: bigger close in.
#[must_use]
pub fn arrow_size(k: f32, u: f32) -> f32 {
    (0.85 + 0.2 * k).clamp(1.15, 1.75) * u
}

/// How many of the trees show at this scale (pixels a metre), 0 to 1: all close up.
#[must_use]
pub fn trees_shown(k: f32) -> f32 {
    ((k - 0.35) / (1.6 - 0.35)).clamp(0.0, 1.0)
}

/// Farther out than this (pixels a metre), buildings have no outline and no shadow.
pub const INK_FROM: f32 = 0.75;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map_look::{Mode, Up};

    fn maps() -> Source {
        Source::Maps(MapSource {
            map: "campus".into(),
            rev: "1-2".into(),
            ..MapSource::default()
        })
    }

    const LISTED: &str =
        r#"{"file":"/maps/streets/ottawa.pmtiles?rev=9","lots":"/api/streets/lots.osm?rev=9"}"#;

    /// A map whose list has come.
    fn listed() -> (CampusMap, Vec<String>) {
        let mut map = CampusMap::asking(Illustrated::FRESH);
        assert_eq!(map.wanted(&maps()), [STREETS_API]);
        assert!(map.wanted(&maps()).is_empty(), "asked once");
        map.came(STREETS_API, Ok(LISTED.into()));
        let asked = map.wanted(&maps());
        (map, asked)
    }

    #[test]
    fn it_asks_for_the_directory_and_the_campus_never_the_whole_street_map() {
        let (map, asked) = listed();
        assert_eq!(
            asked,
            [
                "/maps/streets/ottawa.pmtiles?rev=9#bytes=0-16383",
                "/maps/campus/lanes.yaml?rev=1-2#map",
                "/maps/campus/place.yaml?rev=1-2#map",
                "/api/streets/lots.osm?rev=9",
            ]
        );
        assert!(asked.iter().all(|p| map.owns(p)));
        assert!(!map.owns("/maps/campus/lanes.yaml?rev=1-2"), "the world's");
        assert!(!map.is_plain());
    }

    #[test]
    fn a_part_is_read_from_its_address() {
        let path = part_path("/a.pmtiles?rev=1", 100, 250);
        assert_eq!(path, "/a.pmtiles?rev=1#bytes=100-249");
        assert_eq!(part_of(&path), ("/a.pmtiles?rev=1", Some((100, 250))));
        assert_eq!(
            part_of("/lanes.yaml?rev=1#map"),
            ("/lanes.yaml?rev=1", None)
        );
        assert_eq!(part_of("/lanes.yaml"), ("/lanes.yaml", None));
        assert_eq!(part_of("/a#bytes=x-9"), ("/a", None));
    }

    #[test]
    fn no_street_map_is_the_plain_map_and_says_so() {
        // Off: plain, quietly.
        let mut off = CampusMap::default();
        assert!(off.is_plain() && off.words().is_none());
        assert!(off.wanted(&maps()).is_empty());
        for answer in [Ok(b"null".to_vec()), Err("404 Not Found".to_owned())] {
            let mut map = CampusMap::asking(Illustrated::FRESH);
            assert_eq!(map.wanted(&maps()), [STREETS_API]);
            map.came(STREETS_API, answer);
            assert!(map.is_plain());
            let words = map.words().expect("says why");
            assert!(words.contains("pixi run get street-map"), "{words}");
            assert!(map.wanted(&maps()).is_empty());
        }
        // aav_web without --maps.
        let mut map = CampusMap::asking(Illustrated::FRESH);
        assert!(map.wanted(&Source::Asking).is_empty() && !map.is_plain());
        assert!(map.wanted(&Source::Assets).is_empty() && map.is_plain());
        // A broken file.
        let (mut map, asked) = listed();
        map.came(&asked[0], Ok(b"not a map".to_vec()));
        assert!(map.is_plain());
        assert!(map.words().expect("why").contains("PMTiles"));
    }

    #[test]
    fn a_dropped_link_is_tried_again_and_a_missing_lot_list_is_not() {
        let (mut map, asked) = listed();
        for _ in 1..TRIES {
            map.came(&asked[0], Err("Failed to fetch".into()));
            assert!(!map.is_plain());
            assert_eq!(map.wanted(&maps()), [asked[0].clone()], "again");
        }
        map.came(&asked[0], Err("Failed to fetch".into()));
        assert!(map.is_plain(), "given up");
        let (mut map, asked) = listed();
        map.came(&asked[3], Err("404 Not Found".into()));
        assert!(!map.is_plain() && map.wanted(&maps()).is_empty());
        assert_eq!(map.errors.len(), 1);
    }

    /// The real street map, when `pixi run get street-map` has downloaded it: served in
    /// parts as `aav_web` does.
    #[test]
    fn carleton_comes_in_parts() {
        let at = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../../maps/");
        let Ok(whole) = std::fs::read(format!("{at}streets/ottawa.pmtiles")) else {
            eprintln!("skipped: no maps/streets/ottawa.pmtiles (pixi run get street-map)");
            return;
        };
        let (mut map, mut asked) = listed();
        let half = Point::new(150.0, 150.0);
        let seen = |x: f64| Bounds {
            min: Point::new(x, -400.0) - half,
            max: Point::new(x, -400.0) + half,
        };
        map.look_at(seen(0.0));
        let mut made = BTreeSet::new();
        for step in 0..60 {
            if step == 30 {
                assert!(made.contains(&Piece::Campus) && made.len() > 1, "{made:?}");
                let (done, all) = map.tiles_in();
                assert!(done == all && all >= 1);
                assert!(map.bytes < 600_000, "{} bytes: only what shows", map.bytes);
                // Down the road: more tiles, the far ones still held.
                map.look_at(seen(2_000.0));
            }
            for path in std::mem::take(&mut asked) {
                let answer = match part_of(&path) {
                    (_, Some((a, b))) => Ok(whole[a as usize..b as usize].to_vec()),
                    _ => Err("404 Not Found".to_owned()),
                };
                map.came(&path, answer);
            }
            asked = map.wanted(&maps());
            let new = map.take_new();
            assert!(new.len() <= 2, "a tile a call (and the campus once)");
            made.extend(new.into_iter().map(|(p, _)| p));
        }
        assert!(map.labels().count() > 10);
        assert!(map.campus().sites().count() > 20, "the pins' buildings");
        // Started again: every drawing goes.
        map.start_again();
        assert_eq!(map.take_gone().len(), made.len());
        assert!(!map.is_plain());
        assert_eq!(map.wanted(&maps()), [STREETS_API]);
    }

    #[test]
    fn only_the_two_campus_themes_have_a_map() {
        assert_eq!(colours(None), Illustrated::FRESH);
        assert_eq!(colours(Some("campus")), Illustrated::FRESH);
        assert_eq!(colours(Some("campus_dark")), Illustrated::NIGHT);
        assert_eq!(colours(Some("mocha")), Illustrated::FRESH, "not a map");
        assert_eq!(colours(Some("purple")), Illustrated::FRESH, "not a theme");
    }

    #[test]
    fn the_dashs_view_agrees_with_the_map_views_camera() {
        use map_core::view::Viewport;
        let vp = Viewport {
            x: 10.0,
            y: 20.0,
            width: 800.0,
            height: 600.0,
        };
        for (mode, up) in [
            (Mode::TopDown, Up::North),
            (Mode::Tilted, Up::North),
            (Mode::TopDown, Up::Car),
            (Mode::Tilted, Up::Car),
        ] {
            let look = MapLook { mode, up };
            let (centre, yaw, k) = ([40.0, -380.0], 0.7, 2.5);
            let dash = view(look, centre, yaw, k);
            let browser = look.camera(centre, yaw, k, [410.0, 320.0]);
            for p in [[40.0, -380.0], [75.0, -300.0], [-20.0, -410.0]] {
                let a = dash.to_screen(Point::new(p[0], p[1]), &vp);
                let b = browser.project(p, 0.0);
                assert!(
                    (a.x - b[0]).abs() < 1e-9 && (a.y - b[1]).abs() < 1e-9,
                    "{look:?}: {a:?} {b:?}"
                );
            }
        }
    }

    #[test]
    fn the_route_is_the_map_windows_fresh_line_with_arrows_along_it() {
        let plan: Vec<[f64; 2]> = (0..=2000).map(|i| [f64::from(i) * 0.1, 5.0]).collect();
        let look = Illustrated::FRESH;
        let r = route(&plan, &look, 3.0, 1.0, |_| false);
        let one = |b: &Batch, c: Rgba| b.colour.iter().all(|x| *x == [c.r, c.g, c.b, c.a]);
        // Blue with a navy edge, as the map window (never the HUD face's white edge).
        assert!(one(&r.line, look.route) && one(&r.edge, look.route_edge));
        let half = |b: &Batch| b.at.iter().map(|p| (p[1] - 5.0).abs()).fold(0.0, f32::max);
        assert!((half(&r.line) - 14.4 / 3.0 / 2.0).abs() < 0.05, "14.4 px");
        assert!(half(&r.edge) > half(&r.line) && half(&r.arrows) < half(&r.line));
        assert!(!r.arrows.is_empty() && !r.faint.is_empty());
        // Behind a building: no arrow, the faint line still.
        let hidden = route(&plan, &look, 3.0, 1.0, |_| true);
        assert!(hidden.arrows.is_empty() && !hidden.faint.is_empty());
        // The plan's thousands of points come down to what shows.
        assert!(r.line.triangles() < 2 * 2000 / 5);
        assert_eq!(
            route(&[[0.0, 0.0]], &look, 3.0, 1.0, |_| false),
            Route::default()
        );
        assert_eq!(route(&plan, &look, 0.0, 1.0, |_| false), Route::default());
    }

    #[test]
    fn the_cars_arrow_points_along_x() {
        let look = Illustrated::FRESH;
        let a = car_arrow(look.car, look.car_edge);
        let far = |f: fn(&[f32; 3]) -> f32| a.push.iter().map(f).fold(f32::MIN, f32::max);
        assert!(far(|p| p[0]) > 18.0 && far(|p| -p[0]) < 14.0);
        assert!((far(|p| p[1]) - far(|p| -p[1])).abs() < 0.3, "even sides");
        assert!(a.at.iter().all(|p| *p == [0.0; 3]));
        assert!(arrow_size(0.8, 1.0) < arrow_size(4.5, 1.0));
        assert!(trees_shown(0.3) == 0.0 && trees_shown(2.0) == 1.0);
    }
}
