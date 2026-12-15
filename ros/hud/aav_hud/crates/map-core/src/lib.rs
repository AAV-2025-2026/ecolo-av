//! The map window's logic, with no ROS and no raylib, so it is tested on any laptop.
//!
//! The map window (`map`, in hud-app's workspace) is the big screen's program: Nav2's
//! map, the car on it, the planned path and the goal, and how far is left.
//!
//! | Module | What it holds |
//! |---|---|
//! | [`config`] | the topic names, from `config/map.yaml` |
//! | [`earth`] | latitude and longitude to the map frame and back, as navsat_transform does |
//! | [`face`] | the HUD's campus face: the state panel, the line, the tiles (feature `places`, as [`tap`]) |
//! | [`geom`] | points and poses in the map frame (metres, radians) |
//! | [`grid`] | Nav2's occupancy grid, and its pixels for the screen |
//! | [`route`] | the planned path: the nearest point to the car, the distance left |
//! | [`car`] | the car's outline, from `vehicle.yaml` |
//! | [`robot`] | the car as the little robot (`car_marker: robot`), on its true outline |
//! | [`view`] | map to screen and back: follow the car, the whole map, zoom, the scale bar |
//! | [`trip`] | NO GOAL, DRIVING, ARRIVED... and the time left |
//! | [`tiles`] | the street map's tiles: which ones the view needs, at which zoom |
//! | [`pmtiles`] | reads the street map's file (PMTiles) |
//! | [`streets`] | one tile's water, parks, buildings and roads, as triangles and lines in map metres |
//! | [`campus`] | Carleton's buildings (code, name, colour, storeys) and its parking lots |
//! | [`hide`] | which ground a building covers on the raised map, so a name keeps off it |
//! | [`mesh`] | one tile as an illustrated map: the ground, the roads, the buildings as solids, trees |
//! | [`stroke`] | a street as triangles, with round bends and ends |
//! | [`labels`] | which street names to write, and where: never touching, never upside down |
//! | [`signs`] | the buildings' pins (ME) and the parking lots' tags (P5): where, none touching |
//! | [`tilecache`] | the decoded tiles: what to draw, what to load, what to forget |
//! | [`trajectory`] | the trajectory line for every screen: bold where the car will drive, faint the car model's, coloured by intent; the red bar; the capsule round the thing in the way |
//! | [`places`] | the place search: names and addresses from `ottawa.db` (SQLite) |
//! | [`destination`] | the search box, picking a place, and whether it can be Nav2's goal |
//! | [`tap`] | tap to go: a tap or a drag, the pin and its card, why GO is off |
//! | [`stops`] | what was tapped (a building, a road, a lot) and where the car stops for it |
//! | [`keyboard`] | the on-screen keyboard for the search: where its keys are, which one a tap hit |
//! | [`debug`] | the debug page (key D): who drives, what it asks, what ego sends, the gate, the car, the locks |
//! | [`state`] | everything above, as one value the screen draws |
//!
//! Features: `places` (default) holds [`places`], [`destination`], [`tap`] and [`keyboard`] (SQLite,
//! compiled in C); `wire` puts serde on [`geom`]'s points and poses, for `aav_web`'s
//! `update` frame. Without `places` it builds for wasm32 (the browser's info pages).
// The Rust API Guidelines, kept (TODO 176): every public item documented, its errors
// too, and a pure function's value never dropped.
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

pub mod campus;
pub mod car;
pub mod config;
pub mod debug;
#[cfg(feature = "places")]
pub mod destination;
pub mod earth;
#[cfg(feature = "places")]
pub mod face;
pub mod geom;
pub mod grid;
pub mod hide;
#[cfg(feature = "places")]
pub mod keyboard;
pub mod labels;
pub mod mesh;
#[cfg(feature = "places")]
pub mod places;
pub mod pmtiles;
pub mod raven;
pub mod robot;
pub mod route;
pub mod signs;
pub mod state;
pub mod stops;
pub mod streets;
pub mod stroke;
#[cfg(feature = "places")]
pub mod tap;
pub mod tilecache;
pub mod tiles;
pub mod trajectory;
pub mod trip;
pub mod view;
