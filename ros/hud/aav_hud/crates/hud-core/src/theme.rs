//! The screens' colours: one [`Theme`] holds every colour the four screens (the HUD,
//! the map window, the debug screen and the hardware panel) draw with, so the drawing
//! code has no colour of its own.
//!
//! | Theme | When | Where its colours come from |
//! |---|---|---|
//! | `initial_d` (every screen's default, Ben, 2 Nov) | the car, day or night: black, white and red | Carleton's red; a tribute to Initial D's arcade gauges |
//! | `mocha` | night, and a dark cabin | Catppuccin Mocha |
//! | `latte` | daytime | Catppuccin Latte |
//! | `campus` (the map window's default, 9 Dec) | the map as a bright illustrated campus map, white panels | Carleton's own campus map's style ([`Illustrated`]); the rest is `latte`'s |
//! | `calm` | not yet: a copy of `mocha` | Ben's Carleton theme, to come |
//!
//! Catppuccin (<https://catppuccin.com>, MIT licence) gives the base colours. The
//! status colours keep their meaning in every theme: green GO / OK, amber WAIT /
//! warning, red STOP / e-stop. Where a Catppuccin colour is too light to read on its
//! background (Latte's green and yellow on white), it is darkened, and the unit tests
//! check every pair against WCAG's contrast ratios.
//!
//! The debug screen's localizers keep their colours too (local blue, global green, truth
//! white, AMCL orange, NDT purple; the costmap's cubes red, the plan yellow). The tests check
//! they stand out on the 3D view and stay apart from each other ([`Rgba::difference`]).
//!
//! `config/hud.yaml`, `map.yaml`, `debug_hud.yaml` and `hw_panel.yaml` each choose one:
//! `theme: initial_d`.
//!
//! A theme also has a [`Style`]: `Glass` (soft see-through panels, the big speed number)
//! or `Arcade` (`initial_d`: sharp black panels with thin white edges, the speed as an
//! arcade gauge with 7-segment digits, the logo, a faint car behind). Every screen
//! rounds its corners through [`Style::corner`], so the arcade style is sharp on all four.

use std::{fmt, str::FromStr};

use serde::Deserialize;
use thiserror::Error;

/// A colour: red, green, blue and alpha (0 = see-through, 255 = solid), 0-255 each.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Rgba {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
    /// Alpha: 0 see-through, 255 solid.
    pub a: u8,
}

impl Rgba {
    /// Solid black and white, for mixing.
    pub const BLACK: Rgba = Rgba::hex(0x000000);
    /// Solid white.
    pub const WHITE: Rgba = Rgba::hex(0xffffff);

    /// A solid colour from its web code: `Rgba::hex(0x1e1e2e)` is `#1e1e2e`.
    #[must_use]
    pub const fn hex(rgb: u32) -> Self {
        Self {
            r: ((rgb >> 16) & 0xff) as u8,
            g: ((rgb >> 8) & 0xff) as u8,
            b: (rgb & 0xff) as u8,
            a: 255,
        }
    }

    /// The same colour, `alpha` see-through (0-255).
    #[must_use]
    pub const fn alpha(self, alpha: u8) -> Self {
        Self { a: alpha, ..self }
    }

    /// `percent` of the way from this colour to `other` (0 = this, 100 = other). The
    /// alpha is this colour's.
    #[must_use]
    pub const fn mix(self, other: Rgba, percent: u8) -> Self {
        const fn channel(a: u8, b: u8, t: u16) -> u8 {
            let t = if t > 100 { 100 } else { t };
            ((a as u16 * (100 - t) + b as u16 * t + 50) / 100) as u8
        }
        let t = percent as u16;
        Self {
            r: channel(self.r, other.r, t),
            g: channel(self.g, other.g, t),
            b: channel(self.b, other.b, t),
            a: self.a,
        }
    }

    /// What this colour looks like painted over a solid `back`: its alpha blended away.
    #[must_use]
    pub fn over(self, back: Rgba) -> Rgba {
        let k = f64::from(self.a) / 255.0;
        let blend = |f: u8, b: u8| (f64::from(f) * k + f64::from(b) * (1.0 - k)).round() as u8;
        Rgba {
            r: blend(self.r, back.r),
            g: blend(self.g, back.g),
            b: blend(self.b, back.b),
            a: 255,
        }
    }

    /// WCAG 2's relative luminance: 0 for black, 1 for white. Alpha ignored.
    #[must_use]
    pub fn luminance(self) -> f64 {
        let lin = |c: u8| {
            let c = f64::from(c) / 255.0;
            if c <= 0.040_45 {
                c / 12.92
            } else {
                ((c + 0.055) / 1.055).powf(2.4)
            }
        };
        0.2126 * lin(self.r) + 0.7152 * lin(self.g) + 0.0722 * lin(self.b)
    }

    /// WCAG 2's contrast ratio, 1 to 21: 4.5 or more for text, 3 or more for large text
    /// and shapes. Both solid (use [`Rgba::over`] first for a see-through one).
    #[must_use]
    pub fn contrast(self, other: Rgba) -> f64 {
        let (a, b) = (self.luminance(), other.luminance());
        (a.max(b) + 0.05) / (a.min(b) + 0.05)
    }

    /// The colour in OKLab (<https://bottosson.github.io/posts/oklab/>): lightness, then
    /// green-red, then blue-yellow, spaced as eyes see them. Alpha ignored.
    #[must_use]
    pub fn oklab(self) -> [f64; 3] {
        let lin = |c: u8| {
            let c = f64::from(c) / 255.0;
            if c <= 0.040_45 {
                c / 12.92
            } else {
                ((c + 0.055) / 1.055).powf(2.4)
            }
        };
        let (r, g, b) = (lin(self.r), lin(self.g), lin(self.b));
        let l = (0.412_221_470_8 * r + 0.536_332_536_3 * g + 0.051_445_992_9 * b).cbrt();
        let m = (0.211_903_498_2 * r + 0.680_699_545_1 * g + 0.107_396_956_6 * b).cbrt();
        let s = (0.088_302_461_9 * r + 0.281_718_837_6 * g + 0.629_978_700_5 * b).cbrt();
        [
            0.210_454_255_3 * l + 0.793_617_785 * m - 0.004_072_046_8 * s,
            1.977_998_495_1 * l - 2.428_592_205 * m + 0.450_593_709_9 * s,
            0.025_904_037_1 * l + 0.782_771_766_2 * m - 0.808_675_766 * s,
        ]
    }

    /// How different two colours look: the distance between them in OKLab. 0 is the same
    /// colour, about 0.02 the least an eye notices, 0.1 or more plainly two colours;
    /// black to white is 1. Alpha ignored.
    #[must_use]
    pub fn difference(self, other: Rgba) -> f64 {
        let (a, b) = (self.oklab(), other.oklab());
        a.iter()
            .zip(b)
            .map(|(x, y)| (x - y).powi(2))
            .sum::<f64>()
            .sqrt()
    }
}

/// A theme's name, as `config/*.yaml` and the `theme` parameter write it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ThemeName {
    /// Catppuccin Mocha: dark, for night and a dark cabin.
    Mocha,
    /// Catppuccin Latte: light, for daytime.
    Latte,
    /// Ben's Carleton theme. For now a copy of Mocha (see [`CALM`]).
    Calm,
    /// Black, white and Carleton's red, sharp: the arcade gauge. Every screen's default
    /// (Ben, 2 Nov), but the map window's.
    #[default]
    #[serde(rename = "initial_d")]
    InitialD,
    /// The map as a bright illustrated campus map, in white panels with Carleton's red:
    /// the map window's default (Ben, 9 Dec).
    Campus,
    /// The same map in the dark. Only when someone asks for it: nothing switches by itself.
    #[serde(rename = "campus_dark")]
    CampusDark,
}

impl ThemeName {
    /// Every theme, in the order the docs list them.
    pub const ALL: [ThemeName; 6] = [
        ThemeName::Mocha,
        ThemeName::Latte,
        ThemeName::Calm,
        ThemeName::InitialD,
        ThemeName::Campus,
        ThemeName::CampusDark,
    ];

    /// The name as written in the settings.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Mocha => "mocha",
            Self::Latte => "latte",
            Self::Calm => "calm",
            Self::InitialD => "initial_d",
            Self::Campus => "campus",
            Self::CampusDark => "campus_dark",
        }
    }

    /// The theme's colours.
    #[must_use]
    pub fn theme(self) -> &'static Theme {
        match self {
            Self::Mocha => &MOCHA,
            Self::Latte => &LATTE,
            Self::Calm => &CALM,
            Self::InitialD => &INITIAL_D,
            Self::Campus => &CAMPUS,
            Self::CampusDark => &CAMPUS_DARK,
        }
    }
}

impl fmt::Display for ThemeName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// A theme name that isn't one.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[error("no theme called {0:?}: mocha, latte, calm, initial_d, campus or campus_dark")]
pub struct UnknownTheme(pub String);

impl FromStr for ThemeName {
    type Err = UnknownTheme;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|t| t.as_str() == s.trim())
            .ok_or_else(|| UnknownTheme(s.to_owned()))
    }
}

/// Nav2's occupancy grid, as a picture: free, occupied and unknown cells.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GridColours {
    /// A free cell.
    pub free: Rgba,
    /// An occupied cell.
    pub occupied: Rgba,
    /// An unknown cell.
    pub unknown: Rgba,
}

/// The street map (OpenStreetMap) under Nav2's map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreetColours {
    /// Land: the background.
    pub land: Rgba,
    /// Parks and grass.
    pub green: Rgba,
    /// The campus.
    pub campus: Rgba,
    /// Lakes and rivers.
    pub water: Rgba,
    /// Buildings.
    pub building: Rgba,
    /// Streams and canals, as lines.
    pub waterway: Rgba,
    /// The thin edge round every road, far out.
    pub casing: Rgba,
    /// The same edge close up, where a road is wide: its kerb.
    pub kerb: Rgba,
    /// What a road's own colour fades towards close up, so a wide one isn't a glaring
    /// slab.
    pub asphalt: Rgba,
    /// Street and place names.
    pub label: Rgba,
    /// The halo round a name.
    pub label_halo: Rgba,
    /// Each road class, from the least: path, rail, service, minor, medium, major,
    /// highway.
    pub path: Rgba,
    /// Rail lines.
    pub rail: Rgba,
    /// Service roads.
    pub service: Rgba,
    /// Minor roads.
    pub minor: Rgba,
    /// Medium roads.
    pub medium: Rgba,
    /// Major roads.
    pub major: Rgba,
    /// Highways.
    pub highway: Rgba,
}

/// The map as an illustrated campus map: pale grass, light roads with a thin edge,
/// buildings as solids with an ink outline, round trees, a bold blue route. The style of
/// Carleton University's own campus map (docs/acknowledgements.md), drawn by our code
/// from our map data. Only colours here, so another set is one more constant like
/// [`Illustrated::FRESH`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Illustrated {
    /// The ground in the middle of the map, and towards its corners.
    pub grass: Rgba,
    /// The ground towards the corners.
    pub grass_far: Rgba,
    /// Parks: a faint wash.
    pub green: Rgba,
    /// Woods.
    pub wood: Rgba,
    /// Sports fields.
    pub pitch: Rgba,
    /// The line round a field.
    pub pitch_line: Rgba,
    /// Lakes, rivers, the canal.
    pub water: Rgba,
    /// The shore.
    pub water_edge: Rgba,
    /// Footpaths.
    pub path: Rgba,
    /// Railways.
    pub rail: Rgba,
    /// Parking lots.
    pub lot: Rgba,
    /// The thin edge of every road and lot.
    pub edge: Rgba,
    /// Roads.
    pub road: Rgba,
    /// One-way roads: as every other road (Ben, 10 Dec), their arrows say it.
    pub one_way: Rgba,
    /// The arrows on them.
    pub way_arrow: Rgba,
    /// The arrows on the route.
    pub arrow: Rgba,
    /// A building whose real colour we don't know.
    pub house: Rgba,
    /// Windows.
    pub glass: Rgba,
    /// The outline of a building.
    pub ink: Rgba,
    /// What buildings and trees throw on the ground.
    pub shadow: Rgba,
    /// A tree's crown.
    pub tree: Rgba,
    /// The crown's outline.
    pub tree_edge: Rgba,
    /// The route still to drive.
    pub route: Rgba,
    /// Its edge.
    pub route_edge: Rgba,
    /// The part already driven.
    pub driven: Rgba,
    /// The pin where it ends.
    pub destination: Rgba,
    /// A building's pin, with [`Illustrated::sign_ink`] letters.
    pub pin: Rgba,
    /// A parking lot's sign.
    pub sign: Rgba,
    /// The letters and edges of pins and signs.
    pub sign_ink: Rgba,
    /// The car.
    pub car: Rgba,
    /// The car's outline.
    pub car_edge: Rgba,
    /// Street names.
    pub name: Rgba,
    /// Round each name.
    pub name_halo: Rgba,
    /// The light that falls on the photographed walls, and how much of it, percent.
    pub light: (Rgba, u8),
    /// The light on the roofs.
    pub roof_light: (Rgba, u8),
    /// The HUD's campus face, over this map.
    pub face: FaceColours,
}

/// The HUD's campus face (Ben, 10 Dec; TODO 329): its cards over the illustrated map, and
/// what each state of the car looks like. Solid, so the state reads in sunlight.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaceColours {
    /// The bar along the top.
    pub bar: Rgba,
    /// The word on it.
    pub bar_ink: Rgba,
    /// A card, and a chip on the bar.
    pub card: Rgba,
    /// Its thin edge.
    pub edge: Rgba,
    /// Its words.
    pub ink: Rgba,
    /// Its small words.
    pub caption: Rgba,
    /// An empty gauge.
    pub track: Rgba,
    /// How far the wheels are turned.
    pub steer: Rgba,
    /// How much throttle.
    pub throttle: Rgba,
    /// Driving, the road clear.
    pub clear: Pill,
    /// Reacting to something; the line and the person it reacts to as well.
    pub reacting: Pill,
    /// Held, the e-stop; also the brake, and the bar where the car stops.
    pub held: Pill,
    /// Not driving itself, or nobody knows.
    pub quiet: Pill,
    /// The line while just driving.
    pub line: Rgba,
    /// Round the line, the bar and the person: they stand out on any ground.
    pub halo: Rgba,
}

impl FaceColours {
    /// Daylight: white cards.
    pub const DAY: Self = Self {
        bar: CARLETON_RED,
        bar_ink: Rgba::WHITE,
        card: Rgba::WHITE,
        edge: Rgba::hex(0xcfd6dc),
        ink: Rgba::hex(0x20262b),
        caption: Rgba::hex(0x5b6670),
        track: Rgba::hex(0xe6eaed),
        steer: Rgba::hex(0x2a8cff),
        throttle: Rgba::hex(0x1fae5a),
        clear: Pill {
            fill: Rgba::hex(0x147a3c),
            ink: Rgba::WHITE,
        },
        reacting: Pill {
            fill: Rgba::hex(0xf0a020),
            ink: Rgba::hex(0x20262b),
        },
        held: Pill {
            fill: Rgba::hex(0xd3202a),
            ink: Rgba::WHITE,
        },
        quiet: Pill {
            fill: Rgba::hex(0x5b6670),
            ink: Rgba::WHITE,
        },
        line: Rgba::hex(0x2a8cff),
        halo: Rgba::WHITE,
    };

    /// Night: dark cards, the states' colours the same.
    pub const NIGHT: Self = Self {
        card: Rgba::hex(0x182130),
        edge: Rgba::hex(0x33415a),
        ink: Rgba::hex(0xf4f6f8),
        caption: Rgba::hex(0xa9b4c0),
        track: Rgba::hex(0x2a3446),
        ..Self::DAY
    };
}

impl Illustrated {
    /// Ben's choice (9 Dec): fresh greens, near-white roads, bluer water, a bold blue
    /// route with a navy edge.
    pub const FRESH: Self = Self {
        grass: Rgba::hex(0xe3f0c4),
        grass_far: Rgba::hex(0xc3dc98),
        green: Rgba::hex(0xc3dc98).alpha(14),
        wood: Rgba::hex(0xb3d48a),
        pitch: Rgba::hex(0x7cc07a),
        pitch_line: Rgba::WHITE,
        water: Rgba::hex(0x6fbfe8),
        water_edge: Rgba::hex(0x3b8fc0),
        path: Rgba::hex(0xf1ecd6),
        rail: Rgba::hex(0x8a7a5c),
        lot: Rgba::hex(0xe2e4e6),
        edge: Rgba::hex(0x9aa5ad),
        road: Rgba::hex(0xf7f7f5),
        one_way: Rgba::hex(0xf7f7f5),
        way_arrow: Rgba::hex(0x8793a0),
        arrow: Rgba::WHITE,
        house: Rgba::hex(0xe6dccb),
        glass: Rgba::hex(0x5d7796),
        ink: Rgba::hex(0x4a4540),
        shadow: Rgba::hex(0x1f291f).alpha(51),
        tree: Rgba::hex(0x8fc06a),
        tree_edge: Rgba::hex(0x5b8a44),
        route: Rgba::hex(0x2a8cff),
        route_edge: Rgba::hex(0x0f3575),
        driven: Rgba::hex(0xaab2b8),
        destination: Rgba::hex(0x2a8cff),
        pin: Rgba::hex(0xe44c3c),
        sign: Rgba::hex(0x397d5a),
        sign_ink: Rgba::WHITE,
        car: CARLETON_RED,
        car_edge: Rgba::hex(0x262626),
        name: Rgba::hex(0x4a545c),
        name_halo: Rgba::WHITE,
        light: (Rgba::hex(0xffedcc), 18),
        roof_light: (Rgba::WHITE, 35),
        face: FaceColours::DAY,
    };

    /// The same map at night: dark ground, the windows lit. The route, the pins and the
    /// car keep their colours; their edges turn light, to stand out on the dark.
    pub const NIGHT: Self = Self {
        grass: Rgba::hex(0x2c3a31),
        grass_far: Rgba::hex(0x1e2a24),
        green: Rgba::hex(0x3d5544).alpha(14),
        wood: Rgba::hex(0x1b4d2b),
        pitch: Rgba::hex(0x2d6a45),
        pitch_line: Rgba::hex(0x6f9a7d),
        water: Rgba::hex(0x1c4866),
        water_edge: Rgba::hex(0x3d7ea8),
        path: Rgba::hex(0x475247),
        rail: Rgba::hex(0x857660),
        lot: Rgba::hex(0x3a4148),
        edge: Rgba::hex(0x8c979f),
        road: Rgba::hex(0x525c64),
        one_way: Rgba::hex(0x525c64),
        way_arrow: Rgba::hex(0xb4bdc6),
        arrow: Rgba::WHITE,
        house: Rgba::hex(0x5f5a53),
        glass: Rgba::hex(0xd9b56c),
        ink: Rgba::hex(0x0e1113),
        shadow: Rgba::BLACK.alpha(80),
        tree: Rgba::hex(0x41754a),
        tree_edge: Rgba::hex(0x27472d),
        route: Self::FRESH.route,
        route_edge: Rgba::hex(0xd6e8ff),
        driven: Rgba::hex(0x8b949b),
        destination: Self::FRESH.destination,
        pin: Self::FRESH.pin,
        sign: Self::FRESH.sign,
        sign_ink: Rgba::WHITE,
        car: CARLETON_RED,
        car_edge: Rgba::hex(0xf2f2f2),
        name: Rgba::hex(0xe6eaed),
        name_halo: Rgba::hex(0x161c1f),
        light: (Rgba::hex(0x141a24), 55),
        roof_light: (Rgba::hex(0x9fb0c4), 18),
        face: FaceColours::NIGHT,
    };

    /// A building's photographed wall as drawn: a little towards warm sunlight, or in the
    /// dark.
    #[must_use]
    pub const fn lit(&self, wall: Rgba) -> Rgba {
        wall.mix(self.light.0, self.light.1)
    }

    /// The roof over walls of this colour.
    #[must_use]
    pub const fn roof(&self, wall: Rgba) -> Rgba {
        wall.mix(self.roof_light.0, self.roof_light.1)
    }
}

/// Where each localizer puts the car, on the debug screen: its car, its marker, its
/// swatch in the legend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LocalizerColours {
    /// The local EKF (odom): blue.
    pub local: Rgba,
    /// The global EKF (map): green.
    pub global: Rgba,
    /// Gazebo's truth: white (the theme's ink in a light theme).
    pub truth: Rgba,
    /// AMCL: orange.
    pub amcl: Rgba,
    /// NDT: purple.
    pub ndt: Rgba,
}

/// The debug screen's 3D view and its two top-downs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SceneColours {
    /// Behind the 3D view and the top-downs. A fading cube darkens (or, in a light
    /// theme, pales) towards it.
    pub back: Rgba,
    /// The ground's lines: every metre, and every 5 m.
    pub grid: Rgba,
    /// The 5 m lines.
    pub grid_major: Rgba,
    /// Each localizer's colour.
    pub localizers: LocalizerColours,
    /// Nav2's plan: yellow.
    pub plan: Rgba,
    /// Where the car has been.
    pub trail: Rgba,
    /// AMCL's particles: AMCL's orange, see-through.
    pub particle: Rgba,
    /// NDT's map in 3D (key M): faint purple wireframes.
    pub ndt_map: Rgba,
    /// NDT's map's points from above.
    pub map_point: Rgba,
    /// NDT's cells round the car, as rings.
    pub ndt_cell: Rgba,
    /// The latest scan from above: on a map cell (green), off the map (red).
    pub scan_on: Rgba,
    /// A scan point off the map.
    pub scan_off: Rgba,
    /// The costmap's cubes (the voxels trial's): red wireframes; dimmer once STALE.
    pub nav2_cube: Rgba,
    /// A cube once STALE.
    pub nav2_cube_stale: Rgba,
    /// The cubes' height ramp, lowest first: ground, knee, waist, head, high, above.
    /// Teal, standing further from `back` the higher it is.
    pub heights: [Rgba; 6],
}

/// What a pill (a rounded word: OK, STALE, LOST, E-STOP...) says, and so its colours.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Tone {
    /// OK, TRACKING, ARMED, GO held: green.
    Go,
    /// STALE, WARN, FLAT: amber.
    Wait,
    /// LOST, E-STOP on, a REAL car: the e-stop's red.
    Stop,
    /// NEVER, DISARMED, NDT gone quiet: grey.
    Idle,
    /// Off, not running, a tag: the section's colour, quiet words.
    Off,
    /// SIM, BENCH, REPLAY, STANDS: never real data.
    NotReal,
}

impl Tone {
    /// Every tone, for the tests.
    pub const ALL: [Tone; 6] = [
        Tone::Go,
        Tone::Wait,
        Tone::Stop,
        Tone::Idle,
        Tone::Off,
        Tone::NotReal,
    ];
}

/// A pill's colours: its fill, and its words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pill {
    /// The pill.
    pub fill: Rgba,
    /// Its words.
    pub ink: Rgba,
}

/// How a theme draws, beyond its colours.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Style {
    /// Frosted-glass panels with soft corners; the speed as a big number.
    Glass,
    /// Sharp: black panels with thin white edges and small corners, no glow; the HUD's
    /// speed as an arcade gauge, the logo, and a faint car in the background.
    Arcade(Arcade),
}

/// How much rounder the glass style's corners are than the arcade style's: 14 px
/// corners in glass are 4 px in arcade.
const ARCADE_CORNER: f32 = 4.0 / 14.0;

impl Style {
    /// A corner in this style, from the glass style's: a radius in pixels, or raylib's
    /// roundness (0 to 1). The same in glass; under a third in arcade, so its panels,
    /// pills and buttons are sharp.
    #[must_use]
    pub fn corner(self, glass: f32) -> f32 {
        match self {
            Style::Glass => glass,
            Style::Arcade(_) => glass * ARCADE_CORNER,
        }
    }
}

/// The arcade style's own colours: the gauge, its digital boxes, the car behind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Arcade {
    /// The dial's ticks and its thin ring.
    pub tick: Rgba,
    /// The dial's numbers (italic).
    pub number: Rgba,
    /// The thin needle.
    pub needle: Rgba,
    /// The redline's blocks, from the top speed up.
    pub redline: Rgba,
    /// The digital boxes (the speed, the gear): their fill and edge.
    pub readout: Rgba,
    /// Their edge.
    pub readout_edge: Rgba,
    /// A lit segment, and an unlit one (faint, as a real display's glass).
    pub segment_on: Rgba,
    /// An unlit segment.
    pub segment_off: Rgba,
    /// The car's lines in the background: faint, see-through.
    pub silhouette: Rgba,
}

impl Arcade {
    /// The car's lines where words sit straight on the window, with no panel over the
    /// car (the hardware panel): as faint as the car under a panel of `glass`, so the
    /// words read as well as they do on a panel.
    #[must_use]
    pub fn silhouette_under(self, glass: Rgba) -> Rgba {
        let seen = u16::from(self.silhouette.a) * u16::from(255 - glass.a) / 255;
        self.silhouette.alpha(u8::try_from(seen).unwrap_or(u8::MAX))
    }
}

/// Every colour the four screens use.
///
/// The pairs that must read (text on its panel, ink on its fill) are checked in the
/// tests: 4.5 : 1 for text, 3 : 1 for large text and shapes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Theme {
    // The window behind everything: a soft gradient, and two faint glows.
    /// The gradient's top.
    pub background: Rgba,
    /// The gradient's bottom.
    pub background_low: Rgba,
    /// The first glow.
    pub glow_a: Rgba,
    /// The second glow.
    pub glow_b: Rgba,

    // Frosted glass: the panels, see-through, with a soft edge and a shine on top.
    /// A panel.
    pub panel: Rgba,
    /// A panel's edge.
    pub glass_edge: Rgba,
    /// The shine on a panel's top.
    pub glass_shine: Rgba,
    /// Glass over the map: the chips, the north arrow, the scale bar.
    pub overlay: Rgba,
    /// Thicker glass over the map: the search box, its list, the keyboard.
    pub overlay_strong: Rgba,
    /// A bar's empty part (steering, throttle, brake).
    pub track: Rgba,
    /// Behind the camera's picture.
    pub camera_back: Rgba,

    // Words.
    /// Words.
    pub text: Rgba,
    /// Captions: quieter words.
    pub caption: Rgba,
    /// Old news, and nothing yet.
    pub dim: Rgba,

    // Status, as words or lines on a panel.
    /// Good.
    pub good: Rgba,
    /// A warning.
    pub warn: Rgba,
    /// Bad.
    pub bad: Rgba,
    /// A topic's SIM / BENCH / REPLAY / STANDS tag.
    pub not_real_text: Rgba,

    // Status, as filled shapes with words on them.
    /// GO's fill.
    pub go_fill: Rgba,
    /// Words on GO's fill.
    pub go_ink: Rgba,
    /// WAIT's fill.
    pub wait_fill: Rgba,
    /// Words on WAIT's fill.
    pub wait_ink: Rgba,
    /// STOP, the stop-sign banner, the e-stop button.
    pub stop_fill: Rgba,
    /// The same, blinking, and under the pointer.
    pub stop_fill_alt: Rgba,
    /// Words on the stop fill.
    pub stop_ink: Rgba,
    /// The SIMULATED / BENCH / REPLAY / ON STANDS band.
    pub not_real: Rgba,
    /// Words on the band.
    pub not_real_ink: Rgba,

    // The map window.
    /// The search box while typing, the Enter key.
    pub accent: Rgba,
    /// Words on the accent.
    pub accent_ink: Rgba,
    /// Nav2's plan, the line the car drives: the map's strongest mark.
    pub plan: Rgba,
    /// Under the plan, so it shows on any colour.
    pub plan_casing: Rgba,
    /// street_router's street route.
    pub street_route: Rgba,
    /// The goal.
    pub goal: Rgba,
    /// The place picked in the search.
    pub picked: Rgba,
    /// CONFIRM: stop and read.
    pub confirm: Rgba,
    /// Words on CONFIRM.
    pub confirm_ink: Rgba,
    /// The car's body.
    pub car_body: Rgba,
    /// The edge of the car, the goal and the pin.
    pub marker_edge: Rgba,
    /// The row picked in a list.
    pub selected_row: Rgba,
    /// A key on the keyboard.
    pub key: Rgba,
    /// A command key (Enter, Back...).
    pub key_command: Rgba,
    /// A key held down.
    pub key_down: Rgba,
    /// Nav2's map.
    pub grid: GridColours,
    /// Nav2's map over the streets: see-through.
    pub grid_over_streets: GridColours,
    /// The map's grid lines.
    pub grid_line: Rgba,
    /// The grid lines over the streets.
    pub grid_line_over_streets: Rgba,
    /// The street map.
    pub streets: StreetColours,
    /// The map as an illustrated campus map, for a theme that has one; the others draw
    /// `streets`, flat.
    pub illustrated: Option<Illustrated>,

    // The debug screen and the hardware panel.
    /// A section's band across a panel, under its caption; an Off pill.
    pub section: Rgba,
    /// An Idle pill: NEVER, DISARMED.
    pub idle_fill: Rgba,
    /// Words on an Idle pill.
    pub idle_ink: Rgba,
    /// The hardware panel's buttons: ready, held, and off (greyed out).
    pub button: Rgba,
    /// A button held.
    pub button_down: Rgba,
    /// A button that's off.
    pub button_off: Rgba,
    /// The debug screen's 3D view and top-downs.
    pub scene: SceneColours,

    /// Glass or arcade.
    pub style: Style,
}

impl Theme {
    /// A pill's fill and words for `tone`.
    #[must_use]
    pub fn pill(&self, tone: Tone) -> Pill {
        let (fill, ink) = match tone {
            Tone::Go => (self.go_fill, self.go_ink),
            Tone::Wait => (self.wait_fill, self.wait_ink),
            Tone::Stop => (self.stop_fill, self.stop_ink),
            Tone::Idle => (self.idle_fill, self.idle_ink),
            Tone::Off => (self.section, self.caption),
            Tone::NotReal => (self.not_real, self.not_real_ink),
        };
        Pill { fill, ink }
    }
}

/// Catppuccin's official palettes (<https://catppuccin.com/palette>, MIT licence).
pub mod catppuccin {
    use super::Rgba;

    /// Mocha: the dark one.
    pub mod mocha {
        use super::Rgba;
        /// Mocha's Red.
        pub const RED: Rgba = Rgba::hex(0xf38ba8);
        /// Mocha's Maroon.
        pub const MAROON: Rgba = Rgba::hex(0xeba0ac);
        /// Mocha's Peach.
        pub const PEACH: Rgba = Rgba::hex(0xfab387);
        /// Mocha's Yellow.
        pub const YELLOW: Rgba = Rgba::hex(0xf9e2af);
        /// Mocha's Green.
        pub const GREEN: Rgba = Rgba::hex(0xa6e3a1);
        /// Mocha's Teal.
        pub const TEAL: Rgba = Rgba::hex(0x94e2d5);
        /// Mocha's Sky.
        pub const SKY: Rgba = Rgba::hex(0x89dceb);
        /// Mocha's Blue.
        pub const BLUE: Rgba = Rgba::hex(0x89b4fa);
        /// Mocha's Lavender.
        pub const LAVENDER: Rgba = Rgba::hex(0xb4befe);
        /// Mocha's Mauve.
        pub const MAUVE: Rgba = Rgba::hex(0xcba6f7);
        /// Mocha's Pink.
        pub const PINK: Rgba = Rgba::hex(0xf5c2e7);
        /// Mocha's Text.
        pub const TEXT: Rgba = Rgba::hex(0xcdd6f4);
        /// Mocha's Subtext 1.
        pub const SUBTEXT1: Rgba = Rgba::hex(0xbac2de);
        /// Mocha's Subtext 0.
        pub const SUBTEXT0: Rgba = Rgba::hex(0xa6adc8);
        /// Mocha's Overlay 2.
        pub const OVERLAY2: Rgba = Rgba::hex(0x9399b2);
        /// Mocha's Overlay 1.
        pub const OVERLAY1: Rgba = Rgba::hex(0x7f849c);
        /// Mocha's Overlay 0.
        pub const OVERLAY0: Rgba = Rgba::hex(0x6c7086);
        /// Mocha's Surface 2.
        pub const SURFACE2: Rgba = Rgba::hex(0x585b70);
        /// Mocha's Surface 1.
        pub const SURFACE1: Rgba = Rgba::hex(0x45475a);
        /// Mocha's Surface 0.
        pub const SURFACE0: Rgba = Rgba::hex(0x313244);
        /// Mocha's Base.
        pub const BASE: Rgba = Rgba::hex(0x1e1e2e);
        /// Mocha's Mantle.
        pub const MANTLE: Rgba = Rgba::hex(0x181825);
        /// Mocha's Crust.
        pub const CRUST: Rgba = Rgba::hex(0x11111b);
    }

    /// Latte: the light one.
    pub mod latte {
        use super::Rgba;
        /// Latte's Red.
        pub const RED: Rgba = Rgba::hex(0xd20f39);
        /// Latte's Maroon.
        pub const MAROON: Rgba = Rgba::hex(0xe64553);
        /// Latte's Peach.
        pub const PEACH: Rgba = Rgba::hex(0xfe640b);
        /// Latte's Yellow.
        pub const YELLOW: Rgba = Rgba::hex(0xdf8e1d);
        /// Latte's Green.
        pub const GREEN: Rgba = Rgba::hex(0x40a02b);
        /// Latte's Teal.
        pub const TEAL: Rgba = Rgba::hex(0x179299);
        /// Latte's Sky.
        pub const SKY: Rgba = Rgba::hex(0x04a5e5);
        /// Latte's Blue.
        pub const BLUE: Rgba = Rgba::hex(0x1e66f5);
        /// Latte's Lavender.
        pub const LAVENDER: Rgba = Rgba::hex(0x7287fd);
        /// Latte's Mauve.
        pub const MAUVE: Rgba = Rgba::hex(0x8839ef);
        /// Latte's Pink.
        pub const PINK: Rgba = Rgba::hex(0xea76cb);
        /// Latte's Text.
        pub const TEXT: Rgba = Rgba::hex(0x4c4f69);
        /// Latte's Subtext 1.
        pub const SUBTEXT1: Rgba = Rgba::hex(0x5c5f77);
        /// Latte's Subtext 0.
        pub const SUBTEXT0: Rgba = Rgba::hex(0x6c6f85);
        /// Latte's Overlay 2.
        pub const OVERLAY2: Rgba = Rgba::hex(0x7c7f93);
        /// Latte's Overlay 1.
        pub const OVERLAY1: Rgba = Rgba::hex(0x8c8fa1);
        /// Latte's Overlay 0.
        pub const OVERLAY0: Rgba = Rgba::hex(0x9ca0b0);
        /// Latte's Surface 2.
        pub const SURFACE2: Rgba = Rgba::hex(0xacb0be);
        /// Latte's Surface 1.
        pub const SURFACE1: Rgba = Rgba::hex(0xbcc0cc);
        /// Latte's Surface 0.
        pub const SURFACE0: Rgba = Rgba::hex(0xccd0da);
        /// Latte's Base.
        pub const BASE: Rgba = Rgba::hex(0xeff1f5);
        /// Latte's Mantle.
        pub const MANTLE: Rgba = Rgba::hex(0xe6e9ef);
        /// Latte's Crust.
        pub const CRUST: Rgba = Rgba::hex(0xdce0e8);
    }
}

/// The e-stop's red, in both themes: Latte's red, the deepest Catppuccin has. Mocha's
/// own red is a pastel pink, and an e-stop must shout. Its words are white.
const ESTOP_RED: Rgba = catppuccin::latte::RED;
/// A little brighter, for the blink and the pointer: still white words at 4.5 : 1, and
/// still 3 : 1 on Mocha's dark window.
const ESTOP_RED_ALT: Rgba = ESTOP_RED.mix(Rgba::hex(0xff2050), 30);
const ESTOP_INK: Rgba = Rgba::WHITE;

/// The costmap's cubes in Mocha: half way from Mocha's pink-red to the e-stop's red, so they
/// read as red, not as NDT's purple or AMCL's orange.
const MOCHA_NAV2_RED: Rgba = catppuccin::mocha::RED.mix(ESTOP_RED, 50);

/// Catppuccin Mocha: dark. The car's default (night, cabin glare).
pub const MOCHA: Theme = {
    use catppuccin::mocha::*;
    Theme {
        background: BASE,
        background_low: CRUST,
        glow_a: MAUVE.alpha(20),
        glow_b: BLUE.alpha(16),

        panel: SURFACE0.alpha(184),
        glass_edge: TEXT.alpha(30),
        glass_shine: TEXT.alpha(16),
        overlay: MANTLE.alpha(212),
        overlay_strong: MANTLE.alpha(220),
        track: CRUST.alpha(170),
        camera_back: CRUST,

        text: TEXT,
        caption: SUBTEXT0,
        dim: OVERLAY2.mix(SUBTEXT0, 30),

        good: GREEN,
        warn: YELLOW,
        bad: RED,
        not_real_text: PEACH,

        go_fill: GREEN,
        go_ink: CRUST,
        wait_fill: YELLOW,
        wait_ink: CRUST,
        stop_fill: ESTOP_RED,
        stop_fill_alt: ESTOP_RED_ALT,
        stop_ink: ESTOP_INK,
        not_real: PEACH,
        not_real_ink: CRUST,

        accent: BLUE,
        accent_ink: CRUST,
        plan: BLUE,
        plan_casing: CRUST.alpha(210),
        street_route: MAUVE,
        goal: GREEN,
        picked: PINK,
        confirm: PEACH,
        confirm_ink: CRUST,
        car_body: CRUST,
        marker_edge: TEXT,
        selected_row: SURFACE1,
        key: SURFACE1,
        key_command: SURFACE0,
        key_down: SURFACE2,
        grid: GridColours {
            free: SUBTEXT1,
            occupied: CRUST,
            unknown: SURFACE1,
        },
        grid_over_streets: GridColours {
            free: BLUE.alpha(40),
            occupied: TEXT.alpha(215),
            unknown: BASE.alpha(0),
        },
        grid_line: CRUST.alpha(40),
        grid_line_over_streets: TEXT.alpha(18),
        streets: StreetColours {
            land: BASE,
            green: GREEN.mix(BASE, 86),
            campus: MAUVE.mix(BASE, 90),
            water: SKY.mix(BASE, 78),
            building: SURFACE0,
            waterway: SKY.mix(BASE, 78),
            casing: CRUST,
            kerb: OVERLAY0,
            asphalt: SURFACE0,
            label: SUBTEXT0,
            label_halo: CRUST.alpha(230),
            path: SURFACE1,
            rail: SURFACE2,
            service: SURFACE1,
            minor: SURFACE2,
            medium: OVERLAY0,
            major: OVERLAY1,
            highway: PEACH.mix(BASE, 45),
        },

        illustrated: None,
        section: MANTLE,
        idle_fill: OVERLAY1,
        idle_ink: CRUST,
        button: SURFACE1,
        button_down: SURFACE2,
        button_off: SURFACE0,
        scene: SceneColours {
            back: CRUST,
            grid: SURFACE0,
            grid_major: SURFACE1,
            localizers: LocalizerColours {
                local: BLUE,
                global: GREEN,
                truth: Rgba::WHITE,
                amcl: PEACH,
                // A little towards pink: Mocha's mauve is too near its blue.
                ndt: MAUVE.mix(PINK, 30),
            },
            plan: YELLOW,
            trail: OVERLAY1,
            particle: PEACH.alpha(170),
            ndt_map: MAUVE.alpha(70),
            map_point: MAUVE.alpha(200),
            ndt_cell: MAUVE.alpha(150),
            scan_on: GREEN,
            scan_off: MOCHA_NAV2_RED,
            nav2_cube: MOCHA_NAV2_RED.alpha(235),
            nav2_cube_stale: MOCHA_NAV2_RED.mix(CRUST, 45).alpha(160),
            heights: [
                SURFACE1,
                TEAL.mix(BASE, 75),
                TEAL.mix(BASE, 60),
                TEAL.mix(BASE, 45),
                TEAL.mix(BASE, 30),
                TEAL.mix(BASE, 10),
            ],
        },
        style: Style::Glass,
    }
};

/// Catppuccin Latte: light, for daytime. Its green, yellow and peach are darkened for
/// words on white (Catppuccin's own are under 3 : 1 there).
pub const LATTE: Theme = {
    use catppuccin::latte::*;
    let green = GREEN.mix(Rgba::BLACK, 35);
    let amber = YELLOW.mix(Rgba::BLACK, 40);
    let orange = PEACH.mix(Rgba::BLACK, 35);
    Theme {
        background: BASE,
        background_low: CRUST,
        glow_a: LAVENDER.alpha(36),
        glow_b: PINK.alpha(28),

        panel: Rgba::WHITE.alpha(175),
        glass_edge: TEXT.alpha(30),
        glass_shine: Rgba::WHITE.alpha(200),
        overlay: Rgba::WHITE.alpha(220),
        overlay_strong: Rgba::WHITE.alpha(228),
        track: SURFACE0.alpha(200),
        camera_back: TEXT,

        text: TEXT,
        caption: SUBTEXT1,
        dim: SUBTEXT0.mix(TEXT, 45),

        good: green,
        warn: amber,
        // A touch deeper: words straight on the window, as on hw_panel.
        bad: RED.mix(Rgba::BLACK, 10),
        not_real_text: orange,

        go_fill: green,
        go_ink: Rgba::WHITE,
        wait_fill: amber,
        wait_ink: Rgba::WHITE,
        stop_fill: ESTOP_RED,
        stop_fill_alt: ESTOP_RED_ALT,
        stop_ink: ESTOP_INK,
        not_real: PEACH,
        not_real_ink: catppuccin::mocha::CRUST,

        accent: BLUE,
        accent_ink: Rgba::WHITE,
        plan: CARLETON_RED,
        plan_casing: Rgba::WHITE.alpha(235),
        street_route: CARLETON_RED,
        goal: CARLETON_RED,
        picked: CARLETON_RED,
        confirm: orange,
        confirm_ink: Rgba::WHITE,
        car_body: CARLETON_RED,
        marker_edge: Rgba::WHITE,
        selected_row: SURFACE0,
        key: Rgba::WHITE,
        key_command: SURFACE0,
        key_down: SURFACE2,
        grid: GridColours {
            free: Rgba::WHITE,
            occupied: TEXT,
            unknown: SURFACE1,
        },
        grid_over_streets: GridColours {
            free: Rgba::WHITE.alpha(70),
            occupied: RED.mix(TEXT, 45).alpha(150),
            unknown: BASE.alpha(0),
        },
        grid_line: TEXT.alpha(30),
        grid_line_over_streets: TEXT.alpha(22),
        streets: StreetColours {
            // The night map's rules by day: white roads on pale ground, parks and water
            // barely tinted.
            land: Rgba::hex(0xe9e9eb),
            green: Rgba::hex(0xdbe3da),
            campus: Rgba::hex(0xe2e2e5),
            water: Rgba::hex(0xc9d3dc),
            building: Rgba::hex(0xd2d2d6),
            waterway: Rgba::hex(0xc9d3dc),
            casing: Rgba::hex(0xb9bac2),
            kerb: Rgba::hex(0xa4a5af),
            asphalt: Rgba::WHITE,
            label: TEXT,
            label_halo: Rgba::WHITE.alpha(235),
            path: Rgba::hex(0xc6c7cd),
            rail: Rgba::hex(0xb4b5bd),
            service: Rgba::hex(0xf6f6f7),
            minor: Rgba::WHITE,
            medium: Rgba::WHITE,
            major: Rgba::WHITE,
            highway: Rgba::WHITE,
        },

        illustrated: None,
        section: CRUST,
        idle_fill: SUBTEXT0,
        idle_ink: Rgba::WHITE,
        button: Rgba::WHITE,
        button_down: SURFACE0,
        button_off: MANTLE,
        scene: SceneColours {
            back: BASE,
            grid: SURFACE0,
            grid_major: SURFACE2,
            localizers: LocalizerColours {
                local: BLUE,
                global: green,
                truth: TEXT,
                // Deeper than the panels' orange, to stay apart from the plan's amber.
                amcl: PEACH.mix(Rgba::BLACK, 40),
                ndt: MAUVE,
            },
            plan: YELLOW.mix(Rgba::BLACK, 20),
            trail: OVERLAY1,
            particle: PEACH.mix(Rgba::BLACK, 40).alpha(170),
            ndt_map: MAUVE.alpha(70),
            map_point: MAUVE.alpha(200),
            ndt_cell: MAUVE.alpha(150),
            scan_on: green,
            scan_off: RED,
            nav2_cube: RED.alpha(235),
            nav2_cube_stale: RED.mix(BASE, 45).alpha(160),
            heights: [
                SURFACE1,
                TEAL.mix(BASE, 50),
                TEAL.mix(BASE, 40),
                TEAL.mix(BASE, 30),
                TEAL.mix(BASE, 15),
                TEAL.mix(Rgba::BLACK, 25),
            ],
        },
        style: Style::Glass,
    }
};

/// `calm`: Ben's theme from his Carleton web work.
///
/// TODO(Ben): a placeholder, a copy of [`MOCHA`], until Ben gives the colours. Change
/// only this constant: the tests check its contrast the same way.
pub const CALM: Theme = MOCHA;

/// The map window by day (Ben, 9 Dec: "What about using this actual look", of Carleton's
/// campus map): the map is [`Illustrated::FRESH`], the panels round it Latte's white with
/// Carleton's red. `streets` is the same look, flat, for a graphics card that can't draw
/// the solids.
pub const CAMPUS: Theme = {
    let map = Illustrated::FRESH;
    Theme {
        background: Rgba::WHITE,
        background_low: Rgba::hex(0xeef0f2),
        panel: Rgba::WHITE.alpha(215),
        accent: CARLETON_RED.mix(Rgba::BLACK, 12),
        // Where there is no illustrated map, deeper than its route: no navy edge there.
        plan: Rgba::hex(0x1765d8),
        street_route: Rgba::hex(0x1765d8),
        plan_casing: Rgba::WHITE,
        goal: Rgba::hex(0x1765d8),
        grid_over_streets: GridColours {
            free: Rgba::WHITE.alpha(0),
            occupied: Rgba::hex(0x5b6670).alpha(110),
            unknown: Rgba::WHITE.alpha(0),
        },
        streets: StreetColours {
            land: map.grass,
            green: Rgba::hex(0xd3e6ae),
            campus: Rgba::hex(0xe8f2cf),
            water: map.water,
            building: Rgba::hex(0xd8cfbf),
            waterway: map.water,
            casing: map.edge,
            kerb: map.edge,
            asphalt: map.road,
            label: map.name,
            label_halo: map.name_halo,
            path: map.path,
            rail: map.rail,
            service: map.road,
            minor: map.road,
            medium: map.road,
            major: map.road,
            highway: map.road,
        },
        illustrated: Some(map),
        ..LATTE
    }
};

/// `campus_dark`: the campus map at night ([`Illustrated::NIGHT`]) in dark panels.
pub const CAMPUS_DARK: Theme = {
    let map = Illustrated::NIGHT;
    Theme {
        background: Rgba::hex(0x14191c),
        background_low: Rgba::hex(0x0f1315),
        streets: StreetColours {
            land: map.grass,
            green: Rgba::hex(0x25402f),
            campus: Rgba::hex(0x303d34),
            water: map.water,
            building: map.house,
            waterway: map.water,
            casing: map.edge,
            kerb: map.edge,
            asphalt: map.road,
            label: map.name,
            label_halo: map.name_halo,
            path: map.path,
            rail: map.rail,
            service: map.road,
            minor: map.road,
            medium: map.road,
            major: map.road,
            highway: map.road,
        },
        illustrated: Some(map),
        ..MOCHA
    }
};

/// The things' colours (`hud_core::things`, TODO 192): the same in every theme, and the
/// same as the RViz markers' (aav_things_rs `looks.py`): person yellow, vehicle blue, stop
/// sign red, any other name green, unknown orange. Their words are drawn in the theme's
/// own ink, so these only colour shapes.
#[must_use]
pub fn thing_colour(kind: crate::things::Kind) -> Rgba {
    use crate::things::Kind;
    match kind {
        Kind::Person => Rgba::hex(0xffd91a),
        Kind::Vehicle => Rgba::hex(0x408cff),
        Kind::StopSign => Rgba::hex(0xe61a1a),
        Kind::Other => Rgba::hex(0x4dd966),
        Kind::Unknown => Rgba::hex(0xff9900),
    }
}

/// A thing not seen in the last cloud (coasting): grey, in every theme.
pub const THING_COASTING: Rgba = Rgba::hex(0x999999);

/// Carleton's red: the "Red" swatch, RGB 233, 28, 36, in the RGB logo files of
/// Carleton's Logo Guide 2023
/// (<https://carleton.ca/brand/wp-content/uploads/sites/155/22-307-Carleton-Logo-Guide-2023.pdf>).
/// TODO: check it against the brand guide's own colour page.
pub const CARLETON_RED: Rgba = Rgba::hex(0xe91c24);

/// `initial_d`: black, white and [`CARLETON_RED`], sharp: a tribute to Initial D's
/// arcade gauges. Every screen's default (Ben, 2 Nov: "Initial D red and black").
///
/// Every panel is black (see-through only to let the faint car behind show), so words
/// read the same on all of them. Carleton's red on black is 4.7 : 1; red words are a
/// little lighter, to keep 4.5 : 1 over the car's lines; the e-stop's fill a touch
/// deeper, for its white words.
///
/// The map: a night street map in greys, the roads brighter the bigger they are, parks and
/// water only hinted; the navigation map's walls a dim red over it; the plan, the goal and
/// the car Carleton's red. The debug screen: a grey ground grid,
/// the cubes teal on black, the costmap's cubes Carleton's red. Only the localizers keep
/// Mocha's colours (blue, green, orange, purple, yellow), so a picture means the same
/// in every theme. Nothing else comes from Catppuccin.
pub const INITIAL_D: Theme = {
    let black = Rgba::BLACK;
    let white = Rgba::WHITE;
    let grey = Rgba::hex(0xb8b8b8);
    let green = Rgba::hex(0x2fd36b);
    let amber = Rgba::hex(0xffc21a);
    let orange = Rgba::hex(0xff8a1f);
    let teal = catppuccin::mocha::TEAL;
    Theme {
        background: black,
        background_low: black,
        glow_a: black.alpha(0),
        glow_b: black.alpha(0),

        panel: black.alpha(170),
        glass_edge: white.alpha(110),
        glass_shine: white.alpha(0),
        overlay: black.alpha(215),
        overlay_strong: black.alpha(228),
        track: Rgba::hex(0x262626),
        camera_back: black,

        text: white,
        caption: grey,
        dim: Rgba::hex(0x9c9c9c),

        good: green,
        warn: amber,
        // Small red words a fifth of the way to white: they still read where they cross
        // the faint car's lines. Shapes (the needle, the redline, the logo) are the red.
        bad: CARLETON_RED.mix(white, 20),
        not_real_text: orange,

        go_fill: green,
        go_ink: black,
        wait_fill: amber,
        wait_ink: black,
        stop_fill: CARLETON_RED.mix(black, 8),
        stop_fill_alt: CARLETON_RED.mix(black, 22),
        stop_ink: white,
        not_real: orange,
        not_real_ink: black,

        accent: white,
        accent_ink: black,
        plan: CARLETON_RED,
        plan_casing: black.alpha(235),
        street_route: CARLETON_RED,
        goal: CARLETON_RED,
        picked: CARLETON_RED.mix(white, 30),
        confirm: orange,
        confirm_ink: black,
        car_body: CARLETON_RED,
        marker_edge: white,
        selected_row: Rgba::hex(0x333333),
        key: Rgba::hex(0x2a2a2a),
        key_command: Rgba::hex(0x1c1c1c),
        key_down: Rgba::hex(0x444444),
        grid: GridColours {
            free: Rgba::hex(0x242424),
            occupied: Rgba::hex(0x9a9a9a),
            unknown: Rgba::hex(0x080808),
        },
        // Over the street map (9 Dec) the navigation map's free cells are the faintest
        // light, where the car may be sent, and its walls a dim red: no street is red,
        // and the plan's bright red on its black casing stays well apart.
        grid_over_streets: GridColours {
            free: white.alpha(16),
            occupied: Rgba::hex(0x742529).alpha(190),
            unknown: black.alpha(0),
        },
        grid_line: white.alpha(14),
        grid_line_over_streets: white.alpha(12),
        // The street map at night (9 Dec, Ben: "make it more like everything else with the
        // red and white or black background"): only greys, so the plan and the car are the
        // one red thing on it. Near-black land, buildings a step lighter, parks a hint of
        // green, water darker than the land with a hint of blue, and the roads light greys
        // that brighten with their class, the highway nearly white.
        streets: StreetColours {
            land: Rgba::hex(0x131313),
            green: Rgba::hex(0x1e2f25),
            campus: Rgba::hex(0x191919),
            water: Rgba::hex(0x010205),
            building: Rgba::hex(0x464646),
            waterway: Rgba::hex(0x010205),
            casing: Rgba::hex(0x0a0a0a),
            kerb: Rgba::hex(0x8a8a8a),
            asphalt: Rgba::hex(0x2e2e2e),
            label: Rgba::hex(0xe6e6e6),
            label_halo: black.alpha(235),
            path: Rgba::hex(0x4a4a4a),
            rail: Rgba::hex(0x4a4a4a),
            service: Rgba::hex(0x5c5c5c),
            minor: Rgba::hex(0x828282),
            medium: Rgba::hex(0xa4a4a4),
            major: Rgba::hex(0xc8c8c8),
            highway: Rgba::hex(0xf0f0f0),
        },

        illustrated: None,
        section: Rgba::hex(0x161616),
        idle_fill: Rgba::hex(0x8c8c8c),
        idle_ink: black,
        button: Rgba::hex(0x2a2a2a),
        button_down: Rgba::hex(0x3d3d3d),
        button_off: Rgba::hex(0x1a1a1a),
        scene: SceneColours {
            back: black,
            grid: Rgba::hex(0x1a1a1a),
            grid_major: Rgba::hex(0x303030),
            localizers: MOCHA.scene.localizers,
            plan: MOCHA.scene.plan,
            trail: Rgba::hex(0x7a7a7a),
            particle: MOCHA.scene.particle,
            ndt_map: MOCHA.scene.ndt_map,
            map_point: MOCHA.scene.map_point,
            ndt_cell: MOCHA.scene.ndt_cell,
            scan_on: green,
            scan_off: CARLETON_RED,
            nav2_cube: CARLETON_RED.alpha(235),
            nav2_cube_stale: CARLETON_RED.mix(black, 40).alpha(190),
            heights: [
                Rgba::hex(0x2a2a2a),
                teal.mix(black, 75),
                teal.mix(black, 60),
                teal.mix(black, 45),
                teal.mix(black, 30),
                teal.mix(black, 10),
            ],
        },
        style: Style::Arcade(Arcade {
            tick: white,
            number: white,
            needle: CARLETON_RED,
            redline: CARLETON_RED,
            readout: Rgba::hex(0x0c0c0c),
            readout_edge: white.alpha(150),
            segment_on: white,
            segment_off: white.alpha(26),
            silhouette: white.alpha(70),
        }),
    }
};

#[cfg(test)]
mod tests {
    use super::*;

    /// WCAG 2, AA: normal text.
    const TEXT_RATIO: f64 = 4.5;
    /// WCAG 2, AA: large text (the keyboard's letters) and shapes (the e-stop).
    const LARGE_RATIO: f64 = 3.0;

    fn check(theme: ThemeName, what: &str, fg: Rgba, back: Rgba, least: f64) -> Option<String> {
        let ratio = fg.over(back).contrast(back);
        (ratio < least).then(|| format!("{theme}: {what} is {ratio:.2} : 1, under {least}"))
    }

    /// Everything a panel's words sit on: the glass over the window's background (at
    /// both ends of its gradient).
    fn panel_backs(t: &Theme) -> [Rgba; 2] {
        [t.panel.over(t.background), t.panel.over(t.background_low)]
    }

    /// Everything the map's glass sits on: the land, each street colour, and Nav2's
    /// map over them; then the glass itself.
    fn overlay_backs(t: &Theme, glass: Rgba) -> Vec<Rgba> {
        let s = t.streets;
        let ground = [
            s.land,
            s.green,
            s.campus,
            s.water,
            s.building,
            s.waterway,
            s.path,
            s.rail,
            s.service,
            s.minor,
            s.medium,
            s.major,
            s.highway,
            t.grid.free,
            t.grid.occupied,
            t.grid.unknown,
        ];
        let over = t.grid_over_streets;
        ground
            .into_iter()
            .chain([over.free.over(s.land), over.occupied.over(s.land)])
            .map(|g| glass.over(g))
            .collect()
    }

    fn problems(name: ThemeName) -> Vec<String> {
        let t = name.theme();
        let mut out = Vec::new();
        let mut want = |what: &str, fg: Rgba, back: Rgba, least: f64| {
            out.extend(check(name, what, fg, back, least));
        };
        for back in panel_backs(t) {
            for (what, fg) in [
                ("text", t.text),
                ("caption", t.caption),
                ("dim", t.dim),
                ("good", t.good),
                ("warn", t.warn),
                ("bad", t.bad),
                ("not-real tag", t.not_real_text),
            ] {
                want(&format!("{what} on a panel"), fg, back, TEXT_RATIO);
            }
        }
        for glass in [t.overlay, t.overlay_strong] {
            for back in overlay_backs(t, glass) {
                for (what, fg) in [
                    ("text", t.text),
                    ("caption", t.caption),
                    ("dim", t.dim),
                    ("good", t.good),
                    ("warn", t.warn),
                ] {
                    want(&format!("{what} on the map's glass"), fg, back, TEXT_RATIO);
                }
            }
        }
        for (what, ink, fill) in [
            ("GO", t.go_ink, t.go_fill),
            ("WAIT", t.wait_ink, t.wait_fill),
            ("STOP", t.stop_ink, t.stop_fill),
            ("STOP, blinking", t.stop_ink, t.stop_fill_alt),
            ("SIMULATED", t.not_real_ink, t.not_real),
            ("Enter", t.accent_ink, t.accent),
            ("CONFIRM", t.confirm_ink, t.confirm),
        ] {
            want(&format!("{what}'s words"), ink, fill, TEXT_RATIO);
        }
        for (what, fill) in [
            ("the e-stop", t.stop_fill),
            ("the e-stop, pressed", t.stop_fill_alt),
            ("the GO panel", t.go_fill),
            ("the WAIT panel", t.wait_fill),
        ] {
            for back in [t.background, t.background_low] {
                want(&format!("{what} on the window"), fill, back, LARGE_RATIO);
            }
        }
        // The keyboard's keys: big letters, large text.
        let keyboard = t.overlay_strong.over(t.streets.land);
        for key in [t.key, t.key_command, t.key_down] {
            want("a key's letter", t.text, key.over(keyboard), LARGE_RATIO);
        }
        want(
            "a selected result",
            t.text,
            t.selected_row.over(keyboard),
            TEXT_RATIO,
        );
        // The map's marks on the street map.
        let land = t.streets.land;
        for (what, fg) in [
            ("the plan", t.plan),
            ("the search box's edge", t.accent),
            ("the goal", t.goal),
            ("the picked place", t.picked),
        ] {
            want(&format!("{what} on the land"), fg, land, LARGE_RATIO);
        }
        // The car: its edge on its body, and one of them on the land.
        want("the car's edge", t.marker_edge, t.car_body, LARGE_RATIO);
        let car = t.marker_edge.contrast(land).max(t.car_body.contrast(land));
        if car < LARGE_RATIO {
            out.push(format!("{name}: the car is {car:.2} : 1 on the land"));
        }
        out.extend(panel_problems(name));
        out.extend(scene_problems(name));
        out
    }

    /// The debug screen's panel and the hardware panel: words on the window itself, on a
    /// section's band, on each pill, on each button.
    fn panel_problems(name: ThemeName) -> Vec<String> {
        let t = name.theme();
        let mut out = Vec::new();
        let mut want = |what: &str, fg: Rgba, back: Rgba, least: f64| {
            out.extend(check(name, what, fg, back, least));
        };
        // hw_panel writes straight on the window.
        for back in [t.background, t.background_low] {
            for (what, fg) in [
                ("text", t.text),
                ("caption", t.caption),
                ("dim", t.dim),
                ("good", t.good),
                ("warn", t.warn),
                ("bad", t.bad),
                ("not-real banner", t.not_real_text),
            ] {
                want(&format!("{what} on the window"), fg, back, TEXT_RATIO);
            }
        }
        for (what, fg) in [("text", t.text), ("caption", t.caption), ("dim", t.dim)] {
            want(&format!("{what} on a section"), fg, t.section, TEXT_RATIO);
        }
        for tone in Tone::ALL {
            let p = t.pill(tone);
            want(
                &format!("a {tone:?} pill's word"),
                p.ink,
                p.fill,
                TEXT_RATIO,
            );
        }
        for (what, button) in [("a button", t.button), ("a held button", t.button_down)] {
            want(&format!("{what}'s label"), t.text, button, TEXT_RATIO);
        }
        // Greyed out: quieter, but its big letters still read.
        want("an off button's label", t.dim, t.button_off, LARGE_RATIO);
        // E-STOP and STOP: white on red, as the HUD's e-stop.
        for fill in [t.stop_fill, t.stop_fill_alt] {
            want("E-STOP's and STOP's label", t.stop_ink, fill, TEXT_RATIO);
        }
        out
    }

    /// The debug screen's 3D view: every mark on its background; the legend's glass over
    /// the scene.
    fn scene_problems(name: ThemeName) -> Vec<String> {
        let t = name.theme();
        let s = &t.scene;
        let mut out = Vec::new();
        let mut want = |what: &str, fg: Rgba, back: Rgba, least: f64| {
            out.extend(check(name, what, fg, back, least));
        };
        for (what, mark) in marks(s) {
            want(&format!("{what} on the 3D view"), mark, s.back, LARGE_RATIO);
        }
        for (what, fg) in [("scan on the map", s.scan_on), ("scan off it", s.scan_off)] {
            want(&format!("the {what} from above"), fg, s.back, LARGE_RATIO);
        }
        // The legends sit on glass over whatever the 3D view shows there.
        let scene = [s.back, s.grid, s.grid_major]
            .into_iter()
            .chain(s.heights)
            .map(|g| t.overlay.over(g));
        for back in scene {
            for (what, fg) in [
                ("text", t.text),
                ("caption", t.caption),
                ("dim", t.dim),
                ("warn", t.warn),
            ] {
                want(
                    &format!("{what} on the legend's glass"),
                    fg,
                    back,
                    TEXT_RATIO,
                );
            }
        }
        out
    }

    /// The marks that must be told apart on the debug screen: each localizer, the
    /// plan and the costmap's cubes.
    fn marks(s: &SceneColours) -> [(&'static str, Rgba); 7] {
        let l = s.localizers;
        [
            ("EKF local", l.local),
            ("EKF global", l.global),
            ("truth", l.truth),
            ("AMCL", l.amcl),
            ("NDT", l.ndt),
            ("the plan", s.plan),
            ("the costmap's cubes", s.nav2_cube.alpha(255)),
        ]
    }

    /// Shapes that need only to show, not to be read: a band, a dimmed cube, a road.
    const SHOWS: f64 = 1.15;

    /// The rest of each screen's colours, beyond words and pills: the map's lines and
    /// marks on its ground, the bars and buttons on the window, the 3D view's lines.
    fn screen_problems(name: ThemeName) -> Vec<String> {
        let t = name.theme();
        let (s, g, scene) = (t.streets, t.grid, t.scene);
        let mut out = Vec::new();
        let mut want = |what: &str, fg: Rgba, back: Rgba, least: f64| {
            out.extend(check(name, what, fg, back, least));
        };
        // The map window, with the streets and without (Nav2's map alone).
        want(
            "the street route on the land",
            t.street_route,
            s.land,
            LARGE_RATIO,
        );
        want(
            "a street's name on its halo",
            s.label,
            s.label_halo.over(s.land),
            TEXT_RATIO,
        );
        for (what, road) in [("a minor road", s.minor), ("a highway", s.highway)] {
            want(&format!("{what} on the land"), road, s.land, SHOWS);
        }
        for (what, back) in [("free", g.free), ("unknown", g.unknown)] {
            want(
                &format!("the plan on {what} cells"),
                t.plan,
                back,
                LARGE_RATIO,
            );
            want(
                &format!("the goal on {what} cells"),
                t.goal,
                back,
                LARGE_RATIO,
            );
        }
        want("a wall on free cells", g.occupied, g.free, LARGE_RATIO);
        want("free cells on unknown", g.free, g.unknown, SHOWS);
        // The HUD's bars, the panels' buttons, sections and edges, on the window.
        let window = t.background;
        for (what, fill) in [("green", t.good), ("amber", t.warn), ("red", t.bad)] {
            want(
                &format!("a {what} bar on its track"),
                fill,
                t.track,
                LARGE_RATIO,
            );
        }
        want("a button on the window", t.button, window, SHOWS);
        want("a section's band on the window", t.section, window, 1.05);
        // The 3D view's lines and dots.
        let back = scene.back;
        for (what, fg) in [
            ("the trail", scene.trail),
            ("AMCL's particles", scene.particle),
            ("NDT's map from above", scene.map_point),
            ("NDT's cells", scene.ndt_cell),
        ] {
            want(&format!("{what} on the 3D view"), fg, back, LARGE_RATIO);
        }
        want("the ground grid", scene.grid, back, 1.05);
        want(
            "the 5 m lines on the grid",
            scene.grid_major,
            scene.grid,
            1.05,
        );
        want("NDT's map in 3D", scene.ndt_map, back, SHOWS);
        want(
            "the costmap's stale cubes",
            scene.nav2_cube_stale,
            back,
            1.5,
        );
        out
    }

    /// Checked for `initial_d`, every screen's default. Mocha, Latte and calm don't pass
    /// it yet: the plan and the goal on Mocha's light free cells (1.2 : 1), and a few of
    /// Latte's (its trail, NDT's cells, its buttons).
    #[test]
    fn every_screens_lines_and_marks_show() {
        let all = screen_problems(ThemeName::InitialD);
        assert!(all.is_empty(), "{}", all.join("\n"));
    }

    #[test]
    fn every_theme_reads() {
        let all: Vec<String> = ThemeName::ALL.into_iter().flat_map(problems).collect();
        assert!(all.is_empty(), "{}", all.join("\n"));
    }

    #[test]
    fn red_amber_and_green_stay_apart() {
        // The status colours must be told apart by colour too, not only by their words:
        // red the reddest, green the greenest.
        for name in ThemeName::ALL {
            let t = name.theme();
            for (what, c) in [("bad", t.bad), ("stop", t.stop_fill)] {
                assert!(c.r > c.g && c.r > c.b, "{name}: {what} isn't red: {c:?}");
            }
            for (what, c) in [("good", t.good), ("go", t.go_fill)] {
                assert!(c.g > c.r && c.g > c.b, "{name}: {what} isn't green: {c:?}");
            }
            for (what, c) in [("warn", t.warn), ("wait", t.wait_fill)] {
                assert!(c.r > c.b && c.g > c.b, "{name}: {what} isn't amber: {c:?}");
            }
        }
    }

    /// Two marks this far apart in OKLab are plainly two colours (an eye notices 0.02).
    const APART: f64 = 0.10;
    /// A mark this far from every cube colour: the cubes are big fills, the marks lines
    /// and arrows over them.
    const APART_FROM_CUBES: f64 = 0.07;

    #[test]
    fn the_localizers_stay_apart() {
        let mut problems = Vec::new();
        for name in ThemeName::ALL {
            let s = &name.theme().scene;
            let marks = marks(s);
            for (i, (a, ca)) in marks.iter().enumerate() {
                for (b, cb) in &marks[i + 1..] {
                    let d = ca.difference(*cb);
                    if d < APART {
                        problems.push(format!("{name}: {a} and {b} are {d:.3} apart"));
                    }
                }
                for (band, cube) in s.heights.iter().enumerate() {
                    let d = ca.difference(*cube);
                    if d < APART_FROM_CUBES {
                        problems.push(format!("{name}: {a} and cube band {band}: {d:.3}"));
                    }
                }
            }
        }
        assert!(problems.is_empty(), "{}", problems.join("\n"));
    }

    #[test]
    fn the_localizers_keep_their_colours() {
        // Blue, green, orange, purple: the design's colours, by their strongest channel.
        for name in ThemeName::ALL {
            let s = &name.theme().scene;
            let l = s.localizers;
            assert!(
                l.local.b > l.local.r && l.local.b > l.local.g,
                "{name}: local"
            );
            assert!(
                l.global.g > l.global.r && l.global.g > l.global.b,
                "{name}: global"
            );
            assert!(l.amcl.r > l.amcl.g && l.amcl.g > l.amcl.b, "{name}: AMCL");
            assert!(l.ndt.r > l.ndt.g && l.ndt.b > l.ndt.g, "{name}: NDT");
            let red = s.nav2_cube;
            assert!(
                red.r > red.g && red.r > red.b,
                "{name}: the costmap's cubes"
            );
            assert!(
                s.plan.r > s.plan.b && s.plan.g > s.plan.b,
                "{name}: the plan"
            );
        }
    }

    #[test]
    fn the_cubes_climb_away_from_the_background() {
        for name in ThemeName::ALL {
            let s = &name.theme().scene;
            let steps: Vec<f64> = s.heights.iter().map(|h| h.contrast(s.back)).collect();
            assert!(
                steps.windows(2).all(|w| w[1] > w[0]),
                "{name}: the height ramp isn't a ramp: {steps:?}"
            );
        }
    }

    #[test]
    fn pills_take_their_tones_colours() {
        let t = &MOCHA;
        assert_eq!(
            t.pill(Tone::Stop),
            Pill {
                fill: t.stop_fill,
                ink: t.stop_ink
            }
        );
        assert_eq!(t.pill(Tone::Off).fill, t.section);
        assert_eq!(t.pill(Tone::Go).fill, t.go_fill);
    }

    /// The night map (Initial D, the car's default) reads at a glance (3 Dec): land,
    /// grass, water, buildings and roads each plainly apart (0.1 or more in OKLab), the
    /// roads lighter than the buildings, and the navigation map over the streets apart
    /// from the land and the roads it sits on.
    #[test]
    fn the_night_maps_layers_stay_apart() {
        let t = ThemeName::InitialD.theme();
        let s = t.streets;
        let layers = [
            ("land", s.land),
            ("grass", s.green),
            ("water", s.water),
            ("building", s.building),
            ("minor road", s.minor),
            ("major road", s.major),
        ];
        for (i, (a, ca)) in layers.iter().enumerate() {
            for (b, cb) in &layers[i + 1..] {
                let d = ca.difference(*cb);
                assert!(d >= 0.1, "{a} and {b} are only {d:.3} apart");
            }
        }
        for road in [s.service, s.minor, s.medium, s.major] {
            assert!(road.luminance() > s.building.luminance());
        }
        let over = t.grid_over_streets;
        for (what, back) in [
            ("land", s.land),
            ("building", s.building),
            ("minor road", s.minor),
        ] {
            let d = over.free.over(back).difference(back);
            assert!(d >= 0.02, "free cells vanish on {what}: {d:.3}");
            let d = over.occupied.over(back).difference(s.major);
            assert!(d >= 0.1, "walls on {what} look like a major road: {d:.3}");
        }
    }

    /// The illustrated map: what drives the car reads at a glance, and nothing can be
    /// taken for something else.
    #[test]
    fn the_campus_map_reads() {
        for theme in ThemeName::ALL.map(ThemeName::theme) {
            let Some(m) = theme.illustrated else {
                continue;
            };
            for back in [
                m.grass,
                m.grass_far,
                m.road,
                m.lot,
                m.water,
                m.wood,
                m.one_way,
            ] {
                // The route by its edge, the car by its outline, the names by their halo.
                assert!(m.route_edge.contrast(back) >= LARGE_RATIO, "{back:?}");
                assert!(m.car_edge.contrast(back) >= LARGE_RATIO, "{back:?}");
            }
            assert!(m.name.contrast(m.name_halo) >= TEXT_RATIO);
            assert!(m.sign_ink.contrast(m.sign) >= TEXT_RATIO);
            // Big bold letters.
            assert!(m.sign_ink.contrast(m.pin) >= LARGE_RATIO);
            assert!(m.arrow.contrast(m.route) >= LARGE_RATIO);
            // The car is the only Carleton red; the route is no water and no one-way road.
            for (a, b) in [
                (m.route, m.water),
                (m.route, m.one_way),
                (m.route, m.driven),
                (m.car, m.route),
                (m.grass, m.water),
                (m.grass, m.wood),
                (m.edge, m.grass),
                (m.house, m.wood),
            ] {
                assert!(a.difference(b) >= 0.07, "{a:?} {b:?} {}", a.difference(b));
            }
            // Every road has its edge on the ground it crosses.
            for back in [m.grass, m.grass_far, m.road] {
                assert!(m.edge.contrast(back) >= 1.5, "{back:?}");
            }
        }
    }

    /// The HUD's campus face: every word reads, and no two states look alike.
    #[test]
    fn the_campus_face_reads() {
        for theme in ThemeName::ALL.map(ThemeName::theme) {
            let Some(f) = theme.illustrated.map(|m| m.face) else {
                continue;
            };
            assert!(f.ink.contrast(f.card) >= TEXT_RATIO);
            assert!(f.caption.contrast(f.card) >= TEXT_RATIO);
            // The bar's one word is big and bold; the rest is on chips.
            assert!(f.bar_ink.contrast(f.bar) >= LARGE_RATIO);
            let states = [f.clear, f.reacting, f.held, f.quiet];
            for (i, a) in states.iter().enumerate() {
                assert!(a.ink.contrast(a.fill) >= TEXT_RATIO, "{a:?}");
                for b in &states[i + 1..] {
                    assert!(a.fill.difference(b.fill) >= 0.1, "{a:?} {b:?}");
                }
            }
            assert!(f.line.difference(f.reacting.fill) >= 0.2);
            for bar in [f.steer, f.throttle, f.held.fill] {
                assert!(bar.difference(f.track) >= 0.1, "{bar:?}");
            }
        }
    }

    #[test]
    fn differences_look_right() {
        assert!(Rgba::WHITE.difference(Rgba::WHITE) < 1e-9);
        assert!((Rgba::BLACK.difference(Rgba::WHITE) - 1.0).abs() < 1e-3);
        // Red and green: far apart; two near greys: hardly.
        assert!(Rgba::hex(0xff0000).difference(Rgba::hex(0x00ff00)) > 0.3);
        assert!(Rgba::hex(0x808080).difference(Rgba::hex(0x828282)) < 0.02);
    }

    #[test]
    fn contrast_matches_wcag() {
        assert!((Rgba::BLACK.contrast(Rgba::WHITE) - 21.0).abs() < 1e-9);
        assert!((Rgba::WHITE.contrast(Rgba::WHITE) - 1.0).abs() < 1e-9);
        // WebAIM's checker: #777777 on white is 4.48 : 1.
        assert!((Rgba::hex(0x777777).contrast(Rgba::WHITE) - 4.48).abs() < 0.01);
    }

    #[test]
    fn colours_mix_and_blend() {
        assert_eq!(
            Rgba::hex(0x123456),
            Rgba {
                r: 0x12,
                g: 0x34,
                b: 0x56,
                a: 255
            }
        );
        assert_eq!(Rgba::BLACK.mix(Rgba::WHITE, 50), Rgba::hex(0x808080));
        assert_eq!(Rgba::BLACK.mix(Rgba::WHITE, 0), Rgba::BLACK);
        assert_eq!(Rgba::BLACK.mix(Rgba::WHITE, 100), Rgba::WHITE);
        assert_eq!(Rgba::WHITE.alpha(0).over(Rgba::BLACK), Rgba::BLACK);
        assert_eq!(Rgba::WHITE.alpha(255).over(Rgba::BLACK), Rgba::WHITE);
    }

    #[test]
    fn names_read_and_round_trip() {
        for name in ThemeName::ALL {
            assert_eq!(name.as_str().parse::<ThemeName>(), Ok(name));
            assert_eq!(name.to_string(), name.as_str());
        }
        assert!("Mocha".parse::<ThemeName>().is_err());
        assert!("".parse::<ThemeName>().is_err());
        assert_eq!(ThemeName::default(), ThemeName::InitialD);
    }

    #[test]
    fn the_arcade_gauge_reads() {
        let mut problems = Vec::new();
        for name in ThemeName::ALL {
            let t = name.theme();
            let Style::Arcade(g) = t.style else { continue };
            let mut want = |what: &str, fg: Rgba, back: Rgba, least: f64| {
                problems.extend(check(name, what, fg, back, least));
            };
            let dial = t.panel.over(t.background);
            for (what, fg) in [("a tick", g.tick), ("the needle", g.needle)] {
                want(&format!("{what} on the dial"), fg, dial, LARGE_RATIO);
            }
            want("a number on the dial", g.number, dial, TEXT_RATIO);
            want("the redline on the dial", g.redline, dial, LARGE_RATIO);
            let readout = g.readout.over(dial);
            want("a lit segment", g.segment_on, readout, TEXT_RATIO);
            want("the gear's word", t.text, readout, TEXT_RATIO);
            want("the box's edge", g.readout_edge, dial, LARGE_RATIO);
            // The car behind: there, but faint even where no panel covers it, and
            // fainter under a panel; words still read on it.
            let open = g.silhouette.over(t.background);
            let under = t.panel.over(open);
            want("dim words over the car", t.dim, under, TEXT_RATIO);
            want("red words over the car", t.bad, under, TEXT_RATIO);
            // Words straight on the car (the hardware panel): as on a panel.
            let bare = g.silhouette_under(t.panel).over(t.background);
            want("dim words on the bare car", t.dim, bare, TEXT_RATIO);
            want("red words on the bare car", t.bad, bare, TEXT_RATIO);
            if bare.difference(under) > 0.02 {
                problems.push(format!(
                    "{name}: the bare car isn't as faint as under glass"
                ));
            }
            if bare.contrast(t.background) < 1.05 {
                problems.push(format!("{name}: the bare car doesn't show"));
            }
            // An unlit segment shows, faintly: well under a lit one.
            let off = g.segment_off.over(readout).contrast(readout);
            if !(1.1..2.0).contains(&off) {
                problems.push(format!("{name}: an unlit segment is {off:.2} : 1"));
            }
            let behind = open.contrast(t.background);
            if !(1.2..2.5).contains(&behind) {
                problems.push(format!("{name}: the car behind is {behind:.2} : 1"));
            }
        }
        assert!(problems.is_empty(), "{}", problems.join("\n"));
    }

    #[test]
    fn initial_d_is_black_white_and_carletons_red() {
        let t = &INITIAL_D;
        assert_eq!(t.background, Rgba::BLACK);
        assert_eq!(t.text, Rgba::WHITE);
        assert!(
            t.bad.difference(CARLETON_RED) < 0.1,
            "red words stay Carleton's red"
        );
        assert_eq!(CARLETON_RED, Rgba::hex(0xe91c24));
        let Style::Arcade(g) = t.style else {
            panic!("initial_d is the arcade style")
        };
        assert_eq!((g.needle, g.redline), (CARLETON_RED, CARLETON_RED));
        // Sharp: no glow, no shine.
        assert_eq!((t.glow_a.a, t.glow_b.a, t.glass_shine.a), (0, 0, 0));
        // The glass themes stay glass.
        for glass in [&MOCHA, &LATTE, &CALM] {
            assert_eq!(glass.style, Style::Glass);
        }
        assert_eq!("initial_d".parse::<ThemeName>(), Ok(ThemeName::InitialD));
    }

    #[test]
    fn initial_d_has_no_catppuccin_but_the_localizers() {
        // Its surfaces are plain greys, black to white: no Catppuccin blue-grey.
        let t = &INITIAL_D;
        let (s, g, scene) = (t.streets, t.grid, t.scene);
        let surfaces = [
            ("background", t.background),
            ("panel", t.panel),
            ("overlay", t.overlay),
            ("overlay_strong", t.overlay_strong),
            ("track", t.track),
            ("glass edge", t.glass_edge),
            ("section", t.section),
            ("button", t.button),
            ("button_down", t.button_down),
            ("button_off", t.button_off),
            ("key", t.key),
            ("selected_row", t.selected_row),
            ("idle_fill", t.idle_fill),
            ("caption", t.caption),
            ("dim", t.dim),
            ("land", s.land),
            ("building", s.building),
            ("minor road", s.minor),
            ("major road", s.major),
            ("label", s.label),
            ("free cells", g.free),
            ("walls", g.occupied),
            ("3D view", scene.back),
            ("3D grid", scene.grid),
            ("trail", scene.trail),
        ];
        for (what, c) in surfaces {
            assert!(
                c.r == c.g && c.g == c.b,
                "initial_d: {what} isn't grey: {c:?}"
            );
        }
        // The map's red marks and the cubes are Carleton's red.
        for (what, c) in [
            ("the plan", t.plan),
            ("the street route", t.street_route),
            ("the costmap's cubes", scene.nav2_cube.alpha(255)),
            ("the scan off the map", scene.scan_off),
        ] {
            assert_eq!(c, CARLETON_RED, "initial_d: {what}");
        }
    }

    #[test]
    fn the_estop_stays_unmistakable_in_initial_d() {
        // The e-stop's red is the screen's strongest red, plainly not amber or orange,
        // and stands out from the map's red roads and route by its fill and white words.
        let t = &INITIAL_D;
        for other in [t.warn, t.wait_fill, t.not_real, t.confirm] {
            let d = t.stop_fill.difference(other);
            assert!(
                d > 0.2,
                "initial_d: the e-stop is only {d:.2} from {other:?}"
            );
        }
        assert!(t.stop_fill.contrast(t.streets.highway) > 1.5);
        assert!(t.stop_ink.contrast(t.stop_fill) >= TEXT_RATIO);
    }

    #[test]
    fn arcade_corners_are_sharp() {
        let Style::Arcade(_) = INITIAL_D.style else {
            panic!("initial_d is the arcade style")
        };
        assert!((INITIAL_D.style.corner(14.0) - 4.0).abs() < 1e-6);
        assert!((INITIAL_D.style.corner(0.4) - 0.4 * 4.0 / 14.0).abs() < 1e-6);
        assert_eq!(MOCHA.style.corner(14.0), 14.0);
    }

    #[test]
    fn calm_is_mocha_until_ben_gives_its_colours() {
        assert_eq!(CALM, MOCHA);
    }
}

/// The little robot's colours (the easter egg, [`crate::robot`]), from the theme's own:
/// an amber body (the WAIT colour), grey treads, neck and eye shells, dark glass, a
/// white glint. Kept apart from [`Theme`]'s fields so a theme needs nothing new.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RobotColours {
    /// The treads.
    pub tread: Rgba,
    /// The treads' cleats.
    pub cleat: Rgba,
    /// The body.
    pub body: Rgba,
    /// The body's side, in shade.
    pub body_side: Rgba,
    /// The neck.
    pub neck: Rgba,
    /// The eye shells.
    pub eye: Rgba,
    /// The dark glass.
    pub lens: Rgba,
    /// The white glint.
    pub glint: Rgba,
    /// A thin edge round the map's robot, so it shows on any street colour.
    pub edge: Rgba,
}

impl RobotColours {
    /// The colour of one part.
    #[must_use]
    pub fn of(&self, part: crate::robot::Part) -> Rgba {
        use crate::robot::Part;
        match part {
            Part::Tread => self.tread,
            Part::Cleat => self.cleat,
            Part::Body => self.body,
            Part::BodySide => self.body_side,
            Part::Neck => self.neck,
            Part::Eye => self.eye,
            Part::Lens => self.lens,
            Part::Glint => self.glint,
        }
    }
}

impl Theme {
    /// The little robot's colours in this theme.
    #[must_use]
    pub fn robot(&self) -> RobotColours {
        // On the bright campus map it is a toy: yellow, and inked as the buildings are.
        let (body, edge) = if self.illustrated.is_some() {
            (Rgba::hex(0xf4b321), catppuccin::mocha::CRUST)
        } else {
            (self.wait_fill, catppuccin::mocha::CRUST.alpha(170))
        };
        RobotColours {
            tread: self.idle_fill.mix(Rgba::BLACK, 45),
            cleat: self.idle_fill,
            body,
            body_side: body.mix(Rgba::BLACK, 28),
            neck: self.idle_fill.mix(Rgba::BLACK, 15),
            eye: self.idle_fill.mix(Rgba::WHITE, 40),
            lens: catppuccin::mocha::CRUST,
            glint: Rgba::WHITE,
            edge,
        }
    }
}

#[cfg(test)]
mod robot_tests {
    use super::*;

    #[test]
    fn the_robot_shows_in_every_theme() {
        for name in ThemeName::ALL {
            let t = name.theme();
            let r = t.robot();
            // Its body stands out on the window and the map's land, by its ink on the
            // bright campus map; its glass on its shells; the glint on the glass.
            for back in [t.background, t.background_low, t.streets.land] {
                let c = match t.illustrated {
                    Some(_) => r.body.contrast(back).max(r.edge.contrast(back)),
                    None => r.body.contrast(back),
                };
                assert!(c >= 3.0, "{name}: the robot's body is {c:.2} : 1");
            }
            assert!(r.lens.contrast(r.eye) >= 3.0, "{name}: lens on eye");
            assert!(r.glint.contrast(r.lens) >= 3.0, "{name}: glint on lens");
            assert!(r.body.difference(r.body_side) > 0.05, "{name}: shade");
        }
    }
}
