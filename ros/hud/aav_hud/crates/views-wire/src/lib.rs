//! The frames on `aav_web`'s `/ws/views` WebSocket (the digital twin, step 8, section 10 of
//! `docs/designs/2026-12-03_digital-twin.md`): written by `aav_web` on the Orin, read by the
//! views in a browser (`aav_web_views`). No ROS, no Bevy, no file reads.
//!
//! | Frame | On the wire |
//! |---|---|
//! | [`Frame::Pose`] | text `{"t":"pose","x","y","yaw","v","stamp"}` |
//! | [`Frame::Plan`] | text `{"t":"plan","xy":[[x,y],...]}` |
//! | [`Frame::Things`] | text `{"t":"things","list":[{"id","kind","x","y","l","w","yaw"}]}` |
//! | [`Frame::Others`] | text `{"t":"others","list":[{"name","x","y","yaw"}]}`: the other virtual cars |
//! | [`Frame::Car`] | text `{"t":"car","id","own","name","domain","kind","colour","car_file","fake_parts","heard_s","relayed_from"}`: which car this socket follows (`aav_web`'s `/ws/car/<id>`; one `/api/cars` row) |
//! | [`Frame::Voxels`] | binary `[u8 kind=1][u32 n][n × (f32 x, f32 y, f32 z, u8 band)]`, little-endian |
//!
//! Everything is in `map`: metres, radians, m/s.

#![warn(missing_docs, clippy::must_use_candidate)]

use std::fmt;

use serde::{Deserialize, Serialize};

/// The most voxels in one frame: the nearest to the car are kept.
pub const MAX_VOXELS: usize = 3_000;
/// The plan's spacing on the wire, metres.
pub const PLAN_STEP: f64 = 0.5;
/// The binary frames' first byte for the voxels.
pub const VOXELS_KIND: u8 = 1;
/// Bytes one voxel takes on the wire.
const VOXEL_BYTES: usize = 13;

/// The car in `map`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, + left of `map`'s x.
    pub yaw: f64,
    /// m/s, forward.
    pub v: f64,
    /// s: the odometry's own stamp.
    pub stamp: f64,
}

/// `/plan` in `map`, a point every [`PLAN_STEP`].
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Plan {
    /// Each point, `[x, y]`.
    pub xy: Vec<[f64; 2]>,
}

/// One thing near the car (`/world/things`), moved into `map`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thing {
    /// Its tracking number, kept while it is listed.
    pub id: u32,
    /// `unknown`, or the camera's name for it (`person`, `car`...).
    pub kind: String,
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// Its length along `yaw`, m.
    pub l: f64,
    /// Its width across `yaw`, m.
    pub w: f64,
    /// rad: the way its box points.
    pub yaw: f64,
}

/// Every thing near the car.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Things {
    /// One for each thing.
    pub list: Vec<Thing>,
}

/// Another virtual car, where this car's Ravensim holds its body (the digital twin: the
/// world sim places each car's body in the others' Ravensim, `/vehicle/sim/entity_poses`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Other {
    /// Its name, as `tools/virtual_cars.py` gives it: `<follower>-<number>`.
    pub name: String,
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, + left of `map`'s x.
    pub yaw: f64,
}

impl Other {
    /// Its colour (sRGB bytes), as `tools/virtual_cars.py` gives car `n` (the number after
    /// the name's last `-`): Sasha Trubetskoy's list, in order; grey for another name.
    #[must_use]
    pub fn colour(&self) -> [u8; 3] {
        const COLOURS: [[u8; 3]; 10] = [
            [0x3c, 0xb4, 0x4b],
            [0xe6, 0x19, 0x4b],
            [0x43, 0x63, 0xd8],
            [0xf5, 0x82, 0x31],
            [0x91, 0x1e, 0xb4],
            [0x42, 0xd4, 0xf4],
            [0xf0, 0x32, 0xe6],
            [0xbf, 0xef, 0x45],
            [0x46, 0x99, 0x90],
            [0x9a, 0x63, 0x24],
        ];
        self.name
            .rsplit_once('-')
            .and_then(|(_, n)| n.parse::<usize>().ok())
            .and_then(|n| n.checked_sub(1))
            .and_then(|i| COLOURS.get(i).copied())
            .unwrap_or([0xa0, 0xa0, 0xa0])
    }
}

/// Every other virtual car this car's Ravensim holds.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Others {
    /// One for each car.
    pub list: Vec<Other>,
}

/// Whether a voxel is still or moving.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Band {
    /// Still: drawn grey.
    Still,
    /// Inside a moving thing: drawn orange.
    Moving,
}

impl Band {
    /// Its byte on the wire.
    #[must_use]
    pub const fn byte(self) -> u8 {
        match self {
            Self::Still => 0,
            Self::Moving => 1,
        }
    }

    /// From its byte; `None` for a byte that names no band.
    #[must_use]
    pub const fn from_byte(byte: u8) -> Option<Self> {
        match byte {
            0 => Some(Self::Still),
            1 => Some(Self::Moving),
            _ => None,
        }
    }
}

/// One cube of `/perception/voxels/cubes`, moved into `map`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Voxel {
    /// Its centre, m.
    pub at: [f32; 3],
    /// Still or moving.
    pub band: Band,
}

/// One car `aav_web` lists (`/api/cars`, and the `car` frame): the screens in the browser,
/// section 7 (`docs/designs/2026-12-05_screens-in-the-browser.md`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Car {
    /// Its id: the domain (`"61"`), or `"61@laptop"` for a relayed car (step 10).
    pub id: String,
    /// The page's own car (`aav_web`'s own domain): Drive and the Parts swaps only there.
    pub own: bool,
    /// Its `/system/car` name; "the real car" or "this page's car" while unheard.
    pub name: String,
    /// The domain it was heard on.
    pub domain: u8,
    /// `real` or `virtual`.
    pub kind: String,
    /// `#rrggbb`.
    pub colour: String,
    /// Its car file, as `/system/car` says; empty while unheard.
    pub car_file: String,
    /// A part on anything but real data.
    pub fake_parts: bool,
    /// Seconds since its `/system/car` or its pose was last heard; `None`: never.
    pub heard_s: Option<f64>,
    /// The laptop that relays it (step 10); `None`: heard on a domain `aav_web` joins.
    pub relayed_from: Option<String>,
}

/// Which map the browser streams its chunks from (`aav_web --maps`; the screens in the
/// browser, step 3): `/maps/<map>/chunks/...?rev=<rev>`. A new `rev` (a layer rebuilt) makes
/// the browser fetch again.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Maps {
    /// The map's folder name under `--maps` (`campus`).
    pub map: String,
    /// Its revision: the newest file's time and the whole folder's size (`<seconds>-<bytes>`).
    pub rev: String,
}

/// One frame of `/ws/views`.
#[derive(Clone, Debug, PartialEq)]
pub enum Frame {
    /// The car.
    Pose(Pose),
    /// The plan.
    Plan(Plan),
    /// The things.
    Things(Things),
    /// The cubes, at most [`MAX_VOXELS`].
    Voxels(Vec<Voxel>),
    /// The other virtual cars.
    Others(Others),
    /// Which car the socket follows (`/ws/car/<id>`): first, then on change.
    Car(Car),
    /// Which map the chunks come from (`--maps`): first, then on change.
    Maps(Maps),
}

/// A frame's kind: a new client gets the latest frame of each.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Kind {
    /// [`Frame::Pose`].
    Pose,
    /// [`Frame::Plan`].
    Plan,
    /// [`Frame::Things`].
    Things,
    /// [`Frame::Voxels`].
    Voxels,
    /// [`Frame::Others`].
    Others,
    /// [`Frame::Car`].
    Car,
    /// [`Frame::Maps`].
    Maps,
}

impl Kind {
    /// Every kind, in the order a new client gets them.
    pub const ALL: [Self; 7] = [
        Self::Car,
        Self::Maps,
        Self::Pose,
        Self::Plan,
        Self::Things,
        Self::Voxels,
        Self::Others,
    ];
}

/// A frame as it goes on the WebSocket.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Wire {
    /// A text message (JSON).
    Text(String),
    /// A binary message.
    Binary(Vec<u8>),
}

/// Why a frame doesn't read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum WireError {
    /// The JSON doesn't read, or isn't a frame.
    Json(String),
    /// The binary frame's first byte names no kind.
    UnknownKind(u8),
    /// The binary frame is shorter or longer than its count says.
    Length {
        /// The bytes its count needs.
        wanted: usize,
        /// The bytes it has.
        got: usize,
    },
    /// A voxel's band byte names no band.
    Band(u8),
}

impl fmt::Display for WireError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(why) => write!(f, "a text frame that doesn't read: {why}"),
            Self::UnknownKind(k) => write!(f, "a binary frame of kind {k}, not {VOXELS_KIND}"),
            Self::Length { wanted, got } => {
                write!(f, "a binary frame of {got} bytes, its count needs {wanted}")
            }
            Self::Band(b) => write!(f, "a voxel's band {b}, not 0 or 1"),
        }
    }
}

impl std::error::Error for WireError {}

/// The text frames as serde sees them: the tag `t` names the kind.
#[derive(Serialize, Deserialize)]
#[serde(tag = "t", rename_all = "lowercase")]
enum Text {
    Pose(Pose),
    Plan(Plan),
    Things(Things),
    Others(Others),
    Car(Car),
    Maps(Maps),
}

impl Frame {
    /// Its kind.
    #[must_use]
    pub const fn kind(&self) -> Kind {
        match self {
            Self::Pose(_) => Kind::Pose,
            Self::Plan(_) => Kind::Plan,
            Self::Things(_) => Kind::Things,
            Self::Voxels(_) => Kind::Voxels,
            Self::Others(_) => Kind::Others,
            Self::Car(_) => Kind::Car,
            Self::Maps(_) => Kind::Maps,
        }
    }

    /// As it goes on the WebSocket.
    #[must_use]
    pub fn to_wire(&self) -> Wire {
        let text = |t: &Text| Wire::Text(serde_json::to_string(t).unwrap_or_default());
        match self {
            Self::Pose(p) => text(&Text::Pose(*p)),
            Self::Plan(p) => text(&Text::Plan(p.clone())),
            Self::Things(t) => text(&Text::Things(t.clone())),
            Self::Voxels(v) => Wire::Binary(voxels_to_bytes(v)),
            Self::Others(o) => text(&Text::Others(o.clone())),
            Self::Car(c) => text(&Text::Car(c.clone())),
            Self::Maps(m) => text(&Text::Maps(m.clone())),
        }
    }

    /// A text message's frame.
    ///
    /// # Errors
    ///
    /// [`WireError::Json`] if it isn't one of the text frames.
    pub fn from_text(text: &str) -> Result<Self, WireError> {
        let t: Text = serde_json::from_str(text).map_err(|e| WireError::Json(e.to_string()))?;
        Ok(match t {
            Text::Pose(p) => Self::Pose(p),
            Text::Plan(p) => Self::Plan(p),
            Text::Things(t) => Self::Things(t),
            Text::Others(o) => Self::Others(o),
            Text::Car(c) => Self::Car(c),
            Text::Maps(m) => Self::Maps(m),
        })
    }

    /// A binary message's frame.
    ///
    /// # Errors
    ///
    /// [`WireError`] if its kind, length or a band is wrong.
    pub fn from_binary(bytes: &[u8]) -> Result<Self, WireError> {
        let (&kind, rest) = bytes
            .split_first()
            .ok_or(WireError::Length { wanted: 5, got: 0 })?;
        if kind != VOXELS_KIND {
            return Err(WireError::UnknownKind(kind));
        }
        let (count, body) = rest.split_at_checked(4).ok_or(WireError::Length {
            wanted: 5,
            got: bytes.len(),
        })?;
        let n = u32::from_le_bytes([count[0], count[1], count[2], count[3]]) as usize;
        let wanted = 5 + n.saturating_mul(VOXEL_BYTES);
        if bytes.len() != wanted {
            return Err(WireError::Length {
                wanted,
                got: bytes.len(),
            });
        }
        body.as_chunks::<VOXEL_BYTES>()
            .0
            .iter()
            .map(|v| {
                let f = |i: usize| f32::from_le_bytes([v[i], v[i + 1], v[i + 2], v[i + 3]]);
                let band = Band::from_byte(v[12]).ok_or(WireError::Band(v[12]))?;
                Ok(Voxel {
                    at: [f(0), f(4), f(8)],
                    band,
                })
            })
            .collect::<Result<_, _>>()
            .map(Self::Voxels)
    }
}

fn voxels_to_bytes(voxels: &[Voxel]) -> Vec<u8> {
    let n = voxels.len().min(MAX_VOXELS);
    let mut out = Vec::with_capacity(5 + n * VOXEL_BYTES);
    out.push(VOXELS_KIND);
    out.extend_from_slice(&(n as u32).to_le_bytes());
    for v in &voxels[..n] {
        v.at.iter()
            .for_each(|c| out.extend_from_slice(&c.to_le_bytes()));
        out.push(v.band.byte());
    }
    out
}

/// A line with a point every `step` metres along it (its first and last points kept).
#[must_use]
pub fn resample(line: &[[f64; 2]], step: f64) -> Vec<[f64; 2]> {
    let (Some(&first), Some(&last)) = (line.first(), line.last()) else {
        return Vec::new();
    };
    if step <= 0.0 || !step.is_finite() {
        return line.to_vec();
    }
    let mut out = vec![first];
    // How far past the last point kept the walk is, along the line.
    let mut carried = 0.0;
    for pair in line.windows(2) {
        let ([ax, ay], [bx, by]) = (pair[0], pair[1]);
        let length = (bx - ax).hypot(by - ay);
        let mut along = step - carried;
        while along <= length {
            let t = along / length;
            out.push([ax + t * (bx - ax), ay + t * (by - ay)]);
            along += step;
        }
        carried = length - (along - step);
    }
    if out.last() != Some(&last) {
        out.push(last);
    }
    out
}

/// The `max` voxels nearest the car (in the plane), nearest first.
#[must_use]
pub fn nearest_first(mut voxels: Vec<Voxel>, car: [f64; 2], max: usize) -> Vec<Voxel> {
    let d = |v: &Voxel| {
        let (dx, dy) = (f64::from(v.at[0]) - car[0], f64::from(v.at[1]) - car[1]);
        dx * dx + dy * dy
    };
    voxels.sort_by(|a, b| d(a).total_cmp(&d(b)));
    voxels.truncate(max);
    voxels
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_car_frame_is_an_api_cars_row() {
        let car = Frame::Car(Car {
            id: "61".into(),
            own: false,
            name: "mppi-1".into(),
            domain: 61,
            kind: "virtual".into(),
            colour: "#e6194b".into(),
            car_file: "virtual.yaml".into(),
            fake_parts: true,
            heard_s: Some(0.5),
            relayed_from: None,
        });
        let Wire::Text(text) = car.to_wire() else {
            panic!("the car is text");
        };
        assert!(text.starts_with(r#"{"t":"car","id":"61","own":false,"name":"mppi-1""#));
        assert!(text.ends_with(r#""heard_s":0.5,"relayed_from":null}"#));
        assert_eq!(Frame::from_text(&text), Ok(car));
        assert_eq!(
            Kind::ALL[0],
            Kind::Car,
            "a new client hears which car first"
        );
    }

    #[test]
    fn the_maps_frame_is_the_designs() {
        let maps = Frame::Maps(Maps {
            map: "campus".into(),
            rev: "1733300000-48213".into(),
        });
        let Wire::Text(text) = maps.to_wire() else {
            panic!("the maps frame is text");
        };
        assert_eq!(
            text,
            r#"{"t":"maps","map":"campus","rev":"1733300000-48213"}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(maps));
    }

    #[test]
    fn the_text_frames_are_the_designs() {
        let pose = Frame::Pose(Pose {
            x: 1.5,
            y: -2.0,
            yaw: 0.25,
            v: 3.0,
            stamp: 12.5,
        });
        let Wire::Text(text) = pose.to_wire() else {
            panic!("the pose is text");
        };
        assert_eq!(
            text,
            r#"{"t":"pose","x":1.5,"y":-2.0,"yaw":0.25,"v":3.0,"stamp":12.5}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(pose));
        let plan = Frame::Plan(Plan {
            xy: vec![[0.0, 0.0], [0.5, 0.0]],
        });
        let Wire::Text(text) = plan.to_wire() else {
            panic!("the plan is text");
        };
        assert_eq!(text, r#"{"t":"plan","xy":[[0.0,0.0],[0.5,0.0]]}"#);
        let things = Frame::Things(Things {
            list: vec![Thing {
                id: 7,
                kind: "person".into(),
                x: 1.0,
                y: 2.0,
                l: 0.5,
                w: 0.5,
                yaw: 0.0,
            }],
        });
        let Wire::Text(text) = things.to_wire() else {
            panic!("the things are text");
        };
        assert!(text.starts_with(r#"{"t":"things","list":[{"id":7,"kind":"person","x":1.0"#));
        assert_eq!(Frame::from_text(&text), Ok(things));
        let others = Frame::Others(Others {
            list: vec![Other {
                name: "mpc_lag_rs-2".into(),
                x: 3.0,
                y: 4.0,
                yaw: 1.0,
            }],
        });
        let Wire::Text(text) = others.to_wire() else {
            panic!("the others are text");
        };
        assert_eq!(
            text,
            r#"{"t":"others","list":[{"name":"mpc_lag_rs-2","x":3.0,"y":4.0,"yaw":1.0}]}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(others));
        assert!(Frame::from_text(r#"{"t":"moon"}"#).is_err());
        assert!(Frame::from_text("not json").is_err());
    }

    #[test]
    fn each_other_car_has_its_virtual_cars_colour() {
        let car = |name: &str| Other {
            name: name.into(),
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };
        assert_eq!(car("mppi_lag-1").colour(), [0x3c, 0xb4, 0x4b]);
        assert_eq!(car("mpc_lag_rs-4").colour(), [0xf5, 0x82, 0x31]);
        assert_eq!(car("box").colour(), [0xa0, 0xa0, 0xa0]);
        assert_eq!(car("x-0").colour(), [0xa0, 0xa0, 0xa0]);
        assert_eq!(car("x-11").colour(), [0xa0, 0xa0, 0xa0]);
    }

    #[test]
    fn the_voxels_are_binary_and_little_endian() {
        let voxels = vec![
            Voxel {
                at: [1.0, 2.0, 0.5],
                band: Band::Still,
            },
            Voxel {
                at: [-3.0, 4.0, 1.25],
                band: Band::Moving,
            },
        ];
        let Wire::Binary(bytes) = Frame::Voxels(voxels.clone()).to_wire() else {
            panic!("the voxels are binary");
        };
        assert_eq!(bytes.len(), 5 + 2 * 13);
        assert_eq!(bytes[0], 1);
        assert_eq!(&bytes[1..5], &2u32.to_le_bytes());
        assert_eq!(&bytes[5..9], &1.0f32.to_le_bytes());
        assert_eq!(bytes[17], 0);
        assert_eq!(bytes[30], 1);
        assert_eq!(Frame::from_binary(&bytes), Ok(Frame::Voxels(voxels)));
        assert_eq!(
            Frame::from_binary(&[2, 0, 0, 0, 0]),
            Err(WireError::UnknownKind(2))
        );
        assert!(matches!(
            Frame::from_binary(&bytes[..20]),
            Err(WireError::Length { .. })
        ));
        let mut bad = bytes.clone();
        bad[17] = 9;
        assert_eq!(Frame::from_binary(&bad), Err(WireError::Band(9)));
        assert!(Frame::from_binary(&[]).is_err());
    }

    #[test]
    fn at_most_3000_voxels_nearest_first() {
        let many: Vec<Voxel> = (0..5_000)
            .rev()
            .map(|i| Voxel {
                at: [i as f32 * 0.1, 0.0, 0.5],
                band: Band::Still,
            })
            .collect();
        let kept = nearest_first(many, [0.0, 0.0], MAX_VOXELS);
        assert_eq!(kept.len(), MAX_VOXELS);
        assert_eq!(kept[0].at[0], 0.0);
        assert!(kept.windows(2).all(|w| w[0].at[0] <= w[1].at[0]));
        // Even unsorted, the wire never carries more than 3,000.
        let too_many = vec![
            Voxel {
                at: [0.0; 3],
                band: Band::Still
            };
            4_000
        ];
        let Wire::Binary(bytes) = Frame::Voxels(too_many).to_wire() else {
            panic!("binary");
        };
        assert_eq!(bytes.len(), 5 + MAX_VOXELS * 13);
    }

    #[test]
    fn the_plan_gets_a_point_every_half_metre() {
        let line = [[0.0, 0.0], [1.2, 0.0], [1.2, 1.0]];
        let out = resample(&line, PLAN_STEP);
        assert_eq!(out.first(), Some(&[0.0, 0.0]));
        assert_eq!(out.last(), Some(&[1.2, 1.0]));
        for pair in out.windows(2).take(out.len() - 2) {
            let d = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
            assert!(d <= 0.5 + 1e-9, "{d}");
        }
        // 2.2 m long: 0, 0.5, 1.0, (1.2, 0.3), (1.2, 0.8), the end.
        assert_eq!(out.len(), 6, "{out:?}");
        assert!((out[3][1] - 0.3).abs() < 1e-9);
        assert!(resample(&[], 0.5).is_empty());
        assert_eq!(resample(&[[1.0, 1.0]], 0.5), vec![[1.0, 1.0]]);
    }
}
