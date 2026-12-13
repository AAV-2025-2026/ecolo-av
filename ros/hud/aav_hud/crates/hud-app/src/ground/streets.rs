//! The street map under Nav2's map: OpenStreetMap's water, parks, buildings and roads,
//! from the offline Protomaps extract (`pixi run get street-map`).
//!
//! A thread reads the file and decodes tiles (map-core's `streets`), the ones the view
//! wants, the middle first; the window draws what's ready, a frame at a time, so the
//! map never waits for a tile. With an illustrated theme the thread also builds each
//! tile's shapes for the graphics card (map-core's `mesh`; card.rs draws them). [`draw`]
//! is the flat map: for the other themes, and for a card that refuses card.rs's program.

use std::{
    collections::VecDeque,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, Sender},
        Arc, Condvar, Mutex,
    },
    thread,
};

use hud_core::theme::{Illustrated, Rgba, StreetColours};
use map_core::{
    campus::{Campus, LaneMap},
    earth::Datum,
    geom::Point,
    grid::Bounds,
    hide::Eye,
    labels::{self, Clear, OnScreen, Rules},
    mesh::{self, Detail, TileMesh},
    pmtiles::Archive,
    stops::Under,
    streets::{self, Area, Extent, LineKind, RoadClass, TileShapes},
    stroke::{stroke, Pen},
    tilecache::TileCache,
    tiles::{self, TileId},
    view::{PixelsPerMetre, ScreenPoint, View, Viewport},
};
use raylib::prelude::*;

use crate::paint::ToColor;

/// What the street map is doing.
#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    /// No file: the window says how to get it.
    Missing(PathBuf),
    Loading,
    Ready,
    /// The file is there but can't be read.
    Failed(String),
}

/// What the loader thread sends.
enum News {
    Opened,
    Failed(String),
    /// Carleton: what is known of it, and its own shapes to draw.
    Campus(Arc<Campus>, Option<TileMesh>),
    Tile(TileId, Option<Tile>),
}

/// One tile: its shapes, and what the graphics card gets, until it has it.
pub struct Tile {
    pub shapes: TileShapes,
    /// How tall each of its buildings is drawn, metres.
    pub heights: Vec<f32>,
    mesh: Mutex<Option<TileMesh>>,
}

impl Tile {
    fn new(shapes: TileShapes, mesh: Option<TileMesh>) -> Self {
        let heights = mesh.as_ref().map_or(Vec::new(), |m| m.heights.clone());
        Self {
            shapes,
            heights,
            mesh: Mutex::new(mesh),
        }
    }

    /// The triangles for the graphics card: once, then they are gone from here.
    pub fn take_mesh(&self) -> Option<TileMesh> {
        self.mesh.lock().ok()?.take()
    }
}

/// The files the street map is read from.
pub struct Files {
    /// The street map (PMTiles).
    pub streets: PathBuf,
    /// The lane map's `lanes.yaml`; its `place.yaml` is beside it.
    pub lanes: PathBuf,
    /// OpenStreetMap's export of the campus.
    pub osm: PathBuf,
}

/// The loader's queue: the tiles wanted, a bell to wake it, and whether the window
/// has closed.
#[derive(Default)]
struct Queue {
    ids: Mutex<VecDeque<TileId>>,
    bell: Condvar,
    closed: AtomicBool,
}

/// The street map: its loader, its tiles, and whether it's shown.
pub struct StreetMap {
    pub datum: Datum,
    pub status: Status,
    /// S turns it off and on.
    pub shown: bool,
    /// Carleton, once read.
    campus: Arc<Campus>,
    /// Its shapes, until the graphics card has them.
    campus_mesh: Option<TileMesh>,
    cache: TileCache<Tile>,
    queue: Arc<Queue>,
    news: Option<Receiver<News>>,
}

impl StreetMap {
    /// Starts reading `files` on its own thread, for an illustrated map in `look`'s
    /// colours and detail, or a flat one. A missing file is no error: the window shows a hint and
    /// runs without streets.
    pub fn open(files: Files, datum: Datum, look: Option<(Illustrated, Detail)>) -> Self {
        let file = files.streets.clone();
        let mut map = Self {
            datum,
            status: Status::Loading,
            shown: true,
            campus: Arc::default(),
            campus_mesh: None,
            cache: TileCache::keeping(KEPT_TILES),
            queue: Arc::new(Queue::default()),
            news: None,
        };
        if !file.is_file() {
            map.status = Status::Missing(file);
            return map;
        }
        let (tx, rx) = mpsc::channel();
        let queue = Arc::clone(&map.queue);
        let spawned = thread::Builder::new()
            .name("street-tiles".into())
            .spawn(move || load(&files, datum, look.as_ref(), &queue, &tx));
        match spawned {
            Ok(_) => map.news = Some(rx),
            Err(e) => map.status = Status::Failed(format!("no loader thread: {e}")),
        }
        map
    }

    /// Carleton's shapes for the graphics card, the first time they are there.
    pub fn take_campus_mesh(&mut self) -> Option<TileMesh> {
        self.campus_mesh.take()
    }

    /// Carleton: its buildings, lots and lane map, as far as the files have them.
    pub fn campus(&self) -> &Arc<Campus> {
        &self.campus
    }

    /// Whether the files are still being read.
    pub fn is_loading(&self) -> bool {
        self.status == Status::Loading
    }

    /// Whether the map has drawn what it has: a tile is there, or none will come.
    pub fn is_settled(&self, tiles: &[Arc<Tile>]) -> bool {
        !tiles.is_empty() || !matches!(self.status, Status::Ready | Status::Loading)
    }

    /// What a tap at `at` (the window's pixels) is on: the building nearest the eye, or
    /// the ground; and the name of a street written close by.
    pub fn under<'a>(
        &self,
        tiles: &'a [Arc<Tile>],
        view: &View,
        vp: &Viewport,
        at: ScreenPoint,
    ) -> (Under, Option<&'a str>) {
        let point = view.to_map(at, vp);
        let p = [point.x as f32, point.y as f32];
        let eye = Eye::new(view.tilt);
        let [east, north, _] = view.tilt.farness();
        let far = |b: &Extent| {
            let middle = [0, 1].map(|i| f64::from(b.min[i] + b.max[i]) / 2.0);
            middle[0] * east + middle[1] * north
        };
        let solid = tiles
            .iter()
            .flat_map(|t| t.shapes.solids.iter().zip(&t.heights))
            .filter(|(solid, height)| eye.hides(solid, **height, p))
            .min_by(|a, b| far(&a.0.bounds).total_cmp(&far(&b.0.bounds)))
            .map(|(solid, _)| Under::Building(solid.way));
        // Far out the tiles hold no single buildings: the campus's own still count.
        let site = || {
            let mut sites = self.campus.sites();
            sites.find(|(_, site, _)| site.covers(point))
        };
        let under = solid
            .or_else(|| site().map(|(way, ..)| Under::Building(Some(way))))
            .unwrap_or(Under::Ground);
        let street = tiles
            .iter()
            .flat_map(|t| &t.shapes.labels)
            .map(|l| (streets::distance_to(p, l.run[0], l.run[1]), l))
            .filter(|(d, l)| *d <= l.class.width_m() as f32 / 2.0 + STREET_EDGE_M)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, l)| l.text.as_str());
        (under, street)
    }

    /// Whether streets are drawn this frame.
    pub fn visible(&self) -> bool {
        self.shown && matches!(self.status, Status::Ready | Status::Loading)
    }

    /// Each frame: takes in decoded tiles, asks for the ones this view needs, and gives
    /// back the tiles to draw.
    pub fn frame(&mut self, view: &View, vp: &Viewport) -> Vec<Arc<Tile>> {
        if let Some(rx) = &self.news {
            for news in rx.try_iter() {
                match news {
                    News::Opened => self.status = Status::Ready,
                    News::Failed(why) => self.status = Status::Failed(why),
                    News::Campus(campus, mesh) => {
                        self.campus = campus;
                        self.campus_mesh = mesh;
                    }
                    News::Tile(id, tile) => self.cache.insert(id, tile),
                }
            }
        }
        if !self.visible() {
            return Vec::new();
        }
        // Close tiles only when their houses are worth drawing: from a slant the view
        // holds more of them.
        let scale = PixelsPerMetre(view.scale.0 * view.tilt.squash);
        let z = tiles::zoom_for(scale, self.datum.origin.lat);
        let wanted = tiles::covering(&self.datum, view.visible(vp), z);
        let Ok(mut queue) = self.queue.ids.lock() else {
            return Vec::new();
        };
        let draw = self.cache.frame(&wanted, &mut queue);
        if !queue.is_empty() {
            self.queue.bell.notify_one();
        }
        draw
    }
}

impl Drop for StreetMap {
    /// Stops the loader.
    fn drop(&mut self) {
        // Under the queue's lock, so the loader can't miss the bell.
        let _ids = self.queue.ids.lock();
        self.queue.closed.store(true, Ordering::Relaxed);
        self.queue.bell.notify_all();
    }
}

/// A tap this far off a street's edge is still on it, metres.
const STREET_EDGE_M: f32 = 6.0;

/// Decoded tiles kept at most: one full of houses is a few megabytes on the card.
const KEPT_TILES: usize = 64;

/// With no lane map to say how big the campus is: this far from the datum, metres.
const CAMPUS_HALF_M: f64 = 900.0;

/// Finds where the campus's buildings stand, from the street map's closest tiles.
fn find_buildings(campus: &mut Campus, archive: &Archive, datum: &Datum) {
    let (min, max) = campus.lanes.as_ref().map_or(
        (
            Point::new(-CAMPUS_HALF_M, -CAMPUS_HALF_M),
            Point::new(CAMPUS_HALF_M, CAMPUS_HALF_M),
        ),
        |l| {
            let point = |p: [f32; 2]| Point::new(p[0].into(), p[1].into());
            (point(l.covers.min), point(l.covers.max))
        },
    );
    for id in tiles::covering(datum, Bounds { min, max }, tiles::MAX_ZOOM) {
        if let Some(shapes) = decoded(archive, id, datum) {
            campus.add_sites(&shapes);
        }
    }
}

/// A tile's shapes; None if it isn't in the file (outside the extract) or is broken.
fn decoded(archive: &Archive, id: TileId, datum: &Datum) -> Option<TileShapes> {
    let mvt = archive.tile(id).ok().flatten()?;
    streets::decode(id, mvt, datum).ok()
}

/// Reads what is known of the campus. What isn't there is left out.
fn read_campus(files: &Files, datum: &Datum) -> Campus {
    let mut campus = Campus::built_in()
        .inspect_err(|e| eprintln!("street map: {e}"))
        .unwrap_or_default();
    let place = files.lanes.with_file_name("place.yaml");
    if let (Ok(lanes), Ok(place)) = (
        std::fs::read_to_string(&files.lanes),
        std::fs::read_to_string(place),
    ) {
        campus.lanes = LaneMap::from_yaml(&lanes, &place)
            .inspect_err(|e| eprintln!("street map: {}: {e}", files.lanes.display()))
            .ok();
    }
    if let Ok(osm) = std::fs::read_to_string(&files.osm) {
        campus.add_osm(&osm, datum);
    }
    campus
}

/// The loader thread: opens the file, then decodes tiles from the queue until the
/// window closes.
fn load(
    files: &Files,
    datum: Datum,
    look: Option<&(Illustrated, Detail)>,
    queue: &Queue,
    tx: &Sender<News>,
) {
    let file: &Path = &files.streets;
    let archive = match std::fs::read(file)
        .map_err(|e| e.to_string())
        .and_then(|bytes| Archive::new(bytes).map_err(|e| e.to_string()))
    {
        Ok(a) => a,
        Err(e) => {
            let _ = tx.send(News::Failed(format!("{}: {e}", file.display())));
            return;
        }
    };
    let mut campus = read_campus(files, &datum);
    find_buildings(&mut campus, &archive, &datum);
    let campus = Arc::new(campus);
    let drawn = look.map(|(look, detail)| mesh::campus(&campus, look, *detail));
    if tx.send(News::Campus(Arc::clone(&campus), drawn)).is_err() || tx.send(News::Opened).is_err()
    {
        return;
    }
    loop {
        let id = {
            let Ok(mut ids) = queue.ids.lock() else {
                return;
            };
            loop {
                if queue.closed.load(Ordering::Relaxed) {
                    return;
                }
                if let Some(id) = ids.pop_front() {
                    break id;
                }
                match queue.bell.wait(ids) {
                    Ok(guard) => ids = guard,
                    Err(_) => return,
                }
            }
        };
        let tile = decoded(&archive, id, &datum).map(|shapes| {
            let mesh = look.map(|(look, detail)| mesh::tile(&shapes, look, &campus, *detail));
            Tile::new(shapes, mesh)
        });
        if tx.send(News::Tile(id, tile)).is_err() {
            return;
        }
    }
}

// The street map's colours come from the theme (hud_core::theme): greys, so the plan and
// the car are the strongest things on the screen.

fn area_colour(s: &StreetColours, a: Area) -> Rgba {
    match a {
        Area::Green | Area::Wood | Area::Pitch => s.green,
        Area::Campus => s.campus,
        Area::Water => s.water,
        Area::Building => s.building,
    }
}

fn road_colour(s: &StreetColours, c: RoadClass) -> Rgba {
    match c {
        RoadClass::Path => s.path,
        RoadClass::Rail => s.rail,
        RoadClass::Service => s.service,
        RoadClass::Minor => s.minor,
        RoadClass::Medium => s.medium,
        RoadClass::Major => s.major,
        RoadClass::Highway => s.highway,
    }
}

/// How much of a thing shows: none at the scale `from` or farther out, all of it at
/// `full` (px per metre), so it fades in instead of popping up.
fn fade(k: f32, from: f32, full: f32) -> f32 {
    ((k - from) / (full - from)).clamp(0.0, 1.0)
}

/// How much of a road class shows at this scale: the small ones only when close.
fn road_fade(c: RoadClass, k: f32) -> f32 {
    match c.shows_from() {
        0.0 => 1.0,
        from => fade(k, from, 2.2 * from),
    }
}

/// How much each kind of area shows. Far out, houses are only noise.
fn area_fade(a: Area, k: f32) -> f32 {
    match a {
        Area::Building => fade(k, 0.15, 0.6),
        _ => 1.0,
    }
}

/// A colour see-through by `shown` (0 to 1).
fn faded(c: Rgba, shown: f32) -> Color {
    c.alpha((f32::from(c.a) * shown) as u8).rl()
}

/// Draws the tiles: the areas, then every road's edge, then every road (so crossings
/// are clean), in the theme's `colours`. `u` is the window's scale (1 at 1600 x 900).
pub fn draw(
    d: &mut impl RaylibDraw,
    colours: &StreetColours,
    tiles: &[Arc<Tile>],
    view: &View,
    vp: &Viewport,
    u: f32,
) {
    d.draw_rectangle(
        vp.x as i32,
        vp.y as i32,
        vp.width as i32,
        vp.height as i32,
        colours.land.rl(),
    );
    if tiles.is_empty() {
        return;
    }
    let k = view.scale.0 as f32;
    let seen = view.visible(vp);
    let seen = Extent {
        min: [seen.min.x as f32, seen.min.y as f32],
        max: [seen.max.x as f32, seen.max.y as f32],
    };
    // Map metres to pixels: x right, y down (north up). Triangles from the two flips
    // wind both ways, so culling is off while the streets draw.
    d.rl_disable_backface_culling();
    {
        let mut m = d.rl_push_matrix();
        super::on_the_ground(&mut *m, view, vp);
        for area in Area::ALL {
            let shown = area_fade(area, k);
            if shown > 0.0 {
                let colour = faded(area_colour(colours, area), shown);
                areas(&mut *m, tiles, area, &seen, colour);
            }
        }
        let mut line = |kind, px: f32, half_px: f32, colour| {
            let pen = Pen::new(px, k);
            let half = Pen::new(half_px, k);
            lines(&mut *m, tiles, kind, pen, half, &seen, colour);
        };
        line(LineKind::Waterway, 1.6 * u, 1.6 * u, colours.waterway.rl());
        // Close up a road is wide: it turns from a bright line into dark asphalt
        // between two light kerbs.
        let near = fade(k, 1.0, 6.0);
        let widths = |class: RoadClass| {
            let px = class.width_m() as f32 * k;
            let least = class.least_px() * u;
            (px.max(least), (px * RoadClass::ONE_WAY).max(least))
        };
        let edge = (1.0 + 0.5 * near) * u;
        let edge_colour = colours.casing.mix(colours.kerb, percent(near));
        for class in RoadClass::ALL {
            let shown = road_fade(class, k);
            if shown < 1.0 || matches!(class, RoadClass::Path | RoadClass::Rail) {
                continue;
            }
            let (both, one) = widths(class);
            let (both, one) = (both + 2.0 * edge, one + 2.0 * edge);
            line(LineKind::Road(class), both, one, edge_colour.rl());
        }
        for class in RoadClass::ALL {
            let shown = road_fade(class, k);
            if shown <= 0.0 {
                continue;
            }
            let colour = road_colour(colours, class);
            let (width, colour) = match class {
                // Thin whatever the zoom: a path is a hint, not a road.
                RoadClass::Path | RoadClass::Rail => {
                    let w = (class.width_m() as f32 * k * 0.4).clamp(u, 2.0 * u);
                    ((w, w), colour)
                }
                _ => {
                    let dark = colour.mix(colours.asphalt, percent(0.85 * near));
                    (widths(class), dark)
                }
            };
            line(
                LineKind::Road(class),
                width.0,
                width.1,
                faded(colour, shown),
            );
        }
    }
    d.rl_enable_backface_culling();
}

/// 0 to 1 as 0 to 100.
fn percent(k: f32) -> u8 {
    (k * 100.0) as u8
}

/// Every triangle of one kind of area that may show.
fn areas(d: &mut impl RaylibDraw, tiles: &[Arc<Tile>], area: Area, seen: &Extent, colour: Color) {
    d.rl_draw(DrawMode::Triangles, |v| {
        v.color4ub(colour);
        for t in tiles
            .iter()
            .flat_map(|t| t.shapes.triangles(area).as_chunks::<3>().0)
        {
            if Extent::around(t).touches(seen) {
                for p in t {
                    v.vertex2f(p[0], p[1]);
                }
            }
        }
    });
}

/// Every line of one kind that may show, with `pen`, the one-way ones with `one_way`.
fn lines(
    d: &mut impl RaylibDraw,
    tiles: &[Arc<Tile>],
    kind: LineKind,
    pen: Pen,
    one_way: Pen,
    seen: &Extent,
    colour: Color,
) {
    let seen = seen.grown(pen.half_m);
    d.rl_draw(DrawMode::Triangles, |v| {
        v.color4ub(colour);
        let wanted = tiles
            .iter()
            .flat_map(|t| &t.shapes.lines)
            .filter(|l| l.kind == kind && l.bounds.touches(&seen));
        for l in wanted {
            let pen = if l.one_way { one_way } else { pen };
            stroke(&l.points, pen, |p| v.vertex2f(p[0], p[1]));
        }
    });
}

/// Whether a building covers a point of the screen.
pub fn covered<'a>(
    tiles: &'a [Arc<Tile>],
    view: &'a View,
    vp: &'a Viewport,
) -> impl Fn([f32; 2]) -> bool + 'a {
    let eye = Eye::new(view.tilt);
    move |at| {
        let p = view.to_map(ScreenPoint::new(at[0].into(), at[1].into()), vp);
        let p = [p.x as f32, p.y as f32];
        tiles.iter().any(|t| {
            let mut solids = t.shapes.solids.iter().zip(&t.heights);
            solids.any(|(solid, height)| eye.hides(solid, *height, p))
        })
    }
}

/// What [`names`] writes the street names over, and keeps them off.
#[derive(Clone, Copy)]
pub struct Naming<'a> {
    /// The street map's tiles in view: their names, and the buildings that hide them.
    pub tiles: &'a [Arc<Tile>],
    /// How the map is turned, tilted and zoomed.
    pub view: &'a View,
    /// Where the map is drawn.
    pub vp: &'a Viewport,
    /// What the names must keep off (the car, the goal, the route).
    pub clear: &'a [Clear],
    /// px: how wide the route is, to write beside it.
    pub route_px: f32,
    /// Pixels per design unit.
    pub u: f32,
}

/// The street names (map-core's `labels`): capitals in a thin halo, placed by `naming`.
pub fn names(
    d: &mut impl RaylibDraw,
    (ink, halo): (Rgba, Rgba),
    font: &impl AsRef<raylib::ffi::Font>,
    measure: impl Fn(&str, f32) -> f32,
    naming: &Naming<'_>,
) {
    let &Naming {
        tiles,
        view,
        vp,
        clear,
        route_px,
        u,
    } = naming;
    let rules = Rules {
        size: 15.0 * u,
        gap: 8.0 * u,
        repeat: 420.0 * u,
        most: 14,
        beside: route_px / 2.0,
    };
    // Not under the search box and the chips along the top, nor the bottom row.
    let (top, bottom, side) = (
        66.0 * f64::from(u),
        62.0 * f64::from(u),
        16.0 * f64::from(u),
    );
    let room = Viewport {
        x: vp.x + side,
        y: vp.y + top,
        width: (vp.width - 2.0 * side).max(1.0),
        height: (vp.height - top - bottom).max(1.0),
    };
    // The whole map's own viewport places the points; `room` only bounds the names.
    let labels = tiles.iter().flat_map(|t| &t.shapes.labels);
    let covered = covered(tiles, view, vp);
    let wide = |text: &str| measure(&text.to_uppercase(), rules.size);
    let on = OnScreen {
        view,
        vp,
        room: &room,
    };
    let placed = labels::place(labels, &on, &rules, clear, wide, covered);
    let spacing = rules.size / 20.0;
    for name in placed {
        let words = name.text.to_uppercase();
        let at = Vector2::new(name.at[0], name.at[1]);
        let origin = Vector2::new(name.width / 2.0, rules.size / 2.0);
        let mut text = |at, colour: Rgba| {
            d.draw_text_pro(
                font,
                &words,
                at,
                origin,
                name.turn,
                rules.size,
                spacing,
                colour.rl(),
            );
        };
        for i in 0..8 {
            let (s, c) = (std::f32::consts::FRAC_PI_4 * i as f32).sin_cos();
            text(at + Vector2::new(c, s) * (2.0 * u), halo);
        }
        text(at, ink);
    }
}
