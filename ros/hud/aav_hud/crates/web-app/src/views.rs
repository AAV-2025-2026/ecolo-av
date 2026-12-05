//! The views in a browser (the digital twin, step 8; `--views`): what `/ws/views` sends,
//! with no ROS. `views_ros` hands each message in; this moves it into `map`, holds each
//! kind to its rate, keeps the latest of each for a new client, and passes it on to every
//! client. The frames are views-wire's (section 10 of `docs/designs/2026-12-03_digital-twin.md`).
//!
//! | Frame | From | Rate here |
//! |---|---|---|
//! | pose | `/localization/odom/global` (map) | at most 10 Hz |
//! | plan | `/plan` (map), a point every 0.5 m | on change |
//! | things | `/world/things` (odom), moved into map with the two odometries | at most 10 Hz |
//! | voxels | `/perception/voxels/cubes` (base_link), placed with the global pose | at most 5 Hz (the rest dropped), 3,000 nearest |
//! | others | `/vehicle/sim/entities` and `/vehicle/sim/entity_poses` (map): the other virtual cars' bodies in this car's Ravensim | at most 10 Hz |

use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex, PoisonError},
    time::{Duration, Instant},
};

use tokio::sync::broadcast;
use views_wire::{Band, Frame, Kind, Other, Others, Plan, Pose, Thing, Things, Voxel, Wire};

/// The pose's and the things' least gap: 10 Hz.
pub const POSE_EVERY: Duration = Duration::from_millis(100);
/// The voxels' least gap: 5 Hz.
pub const VOXELS_EVERY: Duration = Duration::from_millis(200);
/// A thing slower than this is still: its cubes are grey (m/s).
pub const MOVING: f64 = 0.5;
/// How many frames a slow client may fall behind before it skips to the newest.
const BACKLOG: usize = 64;

/// A pose on the plane: metres and radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Planar {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Planar {
    /// A point in this pose's frame, in the frame the pose is given in.
    #[must_use]
    pub fn apply(&self, x: f64, y: f64) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        [self.x + x * c - y * s, self.y + x * s + y * c]
    }
}

/// The car in odom and on the map, newest of each: odom -> map.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Odometries {
    pub odom: Option<Planar>,
    pub map: Option<Planar>,
}

impl Odometries {
    /// An odom point on the map; `None` until both odometries are heard.
    #[must_use]
    pub fn odom_to_map(&self, p: [f64; 2]) -> Option<[f64; 2]> {
        let (odom, map) = (self.odom?, self.map?);
        let (dx, dy) = (p[0] - odom.x, p[1] - odom.y);
        let turn = map.yaw - odom.yaw;
        let (s, c) = turn.sin_cos();
        Some([map.x + dx * c - dy * s, map.y + dx * s + dy * c])
    }

    /// The turn from odom to map (rad); `None` until both are heard.
    #[must_use]
    pub fn turn(&self) -> Option<f64> {
        Some(self.map?.yaw - self.odom?.yaw)
    }
}

/// One `/world/things` entry as heard (odom).
#[derive(Clone, Debug, PartialEq)]
pub struct HeardThing {
    pub id: u32,
    pub kind: String,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
    pub length: f64,
    pub width: f64,
}

/// A moving thing's box on the map, to band the cubes inside it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct MovingBox {
    centre: [f64; 2],
    half: [f64; 2],
}

/// The things moved onto the map, and the boxes of the moving ones.
fn things_on_map(things: &[HeardThing], odoms: &Odometries) -> Option<(Things, Vec<MovingBox>)> {
    let turn = odoms.turn()?;
    let mut moving = Vec::new();
    let list = things
        .iter()
        .filter_map(|t| {
            let [x, y] = odoms.odom_to_map([t.x, t.y])?;
            let speed = t.vx.hypot(t.vy);
            // Its box lies along odom's axes (aav_things_rs); a moving one points its way.
            let yaw = if speed >= MOVING {
                t.vy.atan2(t.vx) + turn
            } else {
                turn
            };
            if speed >= MOVING {
                // Axis-aligned on the map, big enough for the box turned any way.
                let r = t.length.hypot(t.width) / 2.0;
                moving.push(MovingBox {
                    centre: [x, y],
                    half: [r, r],
                });
            }
            Some(Thing {
                id: t.id,
                kind: t.kind.clone(),
                x,
                y,
                l: t.length,
                w: t.width,
                yaw,
            })
        })
        .collect();
    Some((Things { list }, moving))
}

/// The cubes (base_link) onto the map, banded, the 3,000 nearest the car first.
fn voxels_on_map(points: &[[f32; 3]], car: Planar, moving: &[MovingBox]) -> Vec<Voxel> {
    let voxels = points
        .iter()
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .map(|p| {
            let [x, y] = car.apply(f64::from(p[0]), f64::from(p[1]));
            let inside = moving.iter().any(|b| {
                (x - b.centre[0]).abs() <= b.half[0] && (y - b.centre[1]).abs() <= b.half[1]
            });
            Voxel {
                at: [x as f32, y as f32, p[2]],
                band: if inside { Band::Moving } else { Band::Still },
            }
        })
        .collect();
    views_wire::nearest_first(voxels, [car.x, car.y], views_wire::MAX_VOXELS)
}

/// One message from ROS, as `views_ros` hands it in.
#[derive(Clone, Debug, PartialEq)]
pub enum Heard {
    /// `/localization/odom/global`: the car on the map, its speed, its stamp.
    Global { pose: Planar, v: f64, stamp: f64 },
    /// `/localization/odom/local`: the car in odom.
    Local(Planar),
    /// `/plan`: map points.
    Plan(Vec<[f64; 2]>),
    /// `/world/things` (odom).
    Things(Vec<HeardThing>),
    /// `/perception/voxels/cubes`: base_link points.
    Voxels(Vec<[f32; 3]>),
    /// The other virtual cars placed in this car's Ravensim (map): each its name and pose.
    Others(Vec<(String, Planar)>),
}

/// The frames' state: what came, when each kind last went out, and the latest of each.
pub struct Views {
    odoms: Odometries,
    moving: Vec<MovingBox>,
    sent: BTreeMap<Kind, Instant>,
    latest: Arc<Mutex<BTreeMap<Kind, Wire>>>,
    clients: broadcast::Sender<Wire>,
}

impl Default for Views {
    fn default() -> Self {
        Self::new()
    }
}

impl Views {
    #[must_use]
    pub fn new() -> Self {
        Self {
            odoms: Odometries::default(),
            moving: Vec::new(),
            sent: BTreeMap::new(),
            latest: Arc::default(),
            clients: broadcast::channel(BACKLOG).0,
        }
    }

    /// What a new client is handed: the latest of each kind, then every frame after.
    #[must_use]
    pub fn door(&self) -> Door {
        Door {
            latest: Arc::clone(&self.latest),
            clients: self.clients.clone(),
        }
    }

    /// Whether `kind` may go out at `now`, held to its rate.
    fn due(&mut self, kind: Kind, every: Duration, now: Instant) -> bool {
        match self.sent.get(&kind) {
            Some(last) if now.duration_since(*last) < every => false,
            _ => {
                self.sent.insert(kind, now);
                true
            }
        }
    }

    /// One message in; the frame it makes, if one goes out now.
    pub fn hear(&mut self, heard: Heard, now: Instant) -> Option<Frame> {
        let frame = match heard {
            Heard::Global { pose, v, stamp } => {
                self.odoms.map = Some(pose);
                self.due(Kind::Pose, POSE_EVERY, now)
                    .then_some(Frame::Pose(Pose {
                        x: pose.x,
                        y: pose.y,
                        yaw: pose.yaw,
                        v,
                        stamp,
                    }))?
            }
            Heard::Local(pose) => {
                self.odoms.odom = Some(pose);
                return None;
            }
            Heard::Plan(xy) => Frame::Plan(Plan {
                xy: views_wire::resample(&xy, views_wire::PLAN_STEP),
            }),
            Heard::Things(things) => {
                let (things, moving) = things_on_map(&things, &self.odoms)?;
                self.moving = moving;
                self.due(Kind::Things, POSE_EVERY, now)
                    .then_some(Frame::Things(things))?
            }
            Heard::Voxels(points) => {
                let car = self.odoms.map?;
                if !self.due(Kind::Voxels, VOXELS_EVERY, now) {
                    return None;
                }
                Frame::Voxels(voxels_on_map(&points, car, &self.moving))
            }
            Heard::Others(cars) => {
                if !self.due(Kind::Others, POSE_EVERY, now) {
                    return None;
                }
                let list = cars
                    .into_iter()
                    .map(|(name, p)| Other {
                        name,
                        x: p.x,
                        y: p.y,
                        yaw: p.yaw,
                    })
                    .collect();
                Frame::Others(Others { list })
            }
        };
        let wire = frame.to_wire();
        self.latest
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .insert(frame.kind(), wire.clone());
        // No client listening is fine: the latest is kept for the next one.
        let _ = self.clients.send(wire);
        Some(frame)
    }
}

/// A new client's way in: the latest frames, and a receiver for the rest.
#[derive(Clone)]
pub struct Door {
    latest: Arc<Mutex<BTreeMap<Kind, Wire>>>,
    clients: broadcast::Sender<Wire>,
}

impl Door {
    /// The latest frame of each kind (pose, plan, things, voxels), and every one after.
    /// Subscribed first, so nothing falls between the two.
    #[must_use]
    pub fn open(&self) -> (Vec<Wire>, broadcast::Receiver<Wire>) {
        let rx = self.clients.subscribe();
        let latest = self.latest.lock().unwrap_or_else(PoisonError::into_inner);
        (
            Kind::ALL
                .iter()
                .filter_map(|k| latest.get(k).cloned())
                .collect(),
            rx,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn global(x: f64, y: f64, yaw: f64) -> Heard {
        Heard::Global {
            pose: Planar { x, y, yaw },
            v: 1.0,
            stamp: 5.0,
        }
    }

    #[test]
    fn the_other_cars_go_out_at_most_10_hz_and_a_new_client_gets_them() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let heard = |x: f64| {
            Heard::Others(vec![(
                "mppi_lag-3".to_owned(),
                Planar {
                    x,
                    y: 2.0,
                    yaw: 0.5,
                },
            )])
        };
        let Some(Frame::Others(o)) = v.hear(heard(1.0), t0) else {
            panic!("the others");
        };
        assert_eq!(o.list[0].name, "mppi_lag-3");
        assert_eq!((o.list[0].x, o.list[0].y, o.list[0].yaw), (1.0, 2.0, 0.5));
        assert!(v.hear(heard(1.1), t0 + Duration::from_millis(50)).is_none());
        assert!(v.hear(heard(1.2), t0 + POSE_EVERY).is_some());
        let (latest, _) = v.door().open();
        assert_eq!(latest.len(), 1);
    }

    #[test]
    fn each_frame_has_the_designs_shape() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let Some(Frame::Pose(p)) = v.hear(global(10.0, 20.0, 0.5), t0) else {
            panic!("a pose");
        };
        assert_eq!((p.x, p.y, p.yaw, p.v, p.stamp), (10.0, 20.0, 0.5, 1.0, 5.0));
        let Wire::Text(text) = Frame::Pose(p).to_wire() else {
            panic!("text");
        };
        assert!(text.starts_with(r#"{"t":"pose","x":10.0,"y":20.0"#));
        let Some(Frame::Plan(plan)) = v.hear(Heard::Plan(vec![[0.0, 0.0], [2.0, 0.0]]), t0) else {
            panic!("a plan");
        };
        assert_eq!(plan.xy.len(), 5, "every 0.5 m: {:?}", plan.xy);
        v.hear(
            Heard::Local(Planar {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
            }),
            t0,
        );
        let thing = HeardThing {
            id: 3,
            kind: "person".into(),
            x: 1.0,
            y: 0.0,
            vx: 0.0,
            vy: 1.0,
            length: 0.6,
            width: 0.6,
        };
        let Some(Frame::Things(things)) = v.hear(Heard::Things(vec![thing]), t0) else {
            panic!("things");
        };
        // odom (0,0,0) is map (10,20,0.5): 1 m along odom x is 1 m along yaw 0.5.
        let t = &things.list[0];
        assert!((t.x - (10.0 + 0.5f64.cos())).abs() < 1e-9);
        assert!((t.y - (20.0 + 0.5f64.sin())).abs() < 1e-9);
        assert!((t.yaw - (std::f64::consts::FRAC_PI_2 + 0.5)).abs() < 1e-9);
        let Some(Frame::Voxels(cubes)) =
            v.hear(Heard::Voxels(vec![[1.0, 0.0, 0.5], [30.0, 0.0, 1.0]]), t0)
        else {
            panic!("voxels");
        };
        // The cube at base_link (1, 0) is the moving person's: band 1.
        assert_eq!(cubes[0].band, Band::Moving);
        assert_eq!(cubes[1].band, Band::Still);
        assert!(matches!(
            Frame::Voxels(cubes).to_wire(),
            Wire::Binary(b) if b[0] == 1
        ));
    }

    #[test]
    fn a_new_client_gets_the_latest_of_each() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let door = v.door();
        assert!(door.open().0.is_empty(), "nothing heard yet");
        v.hear(global(1.0, 0.0, 0.0), t0);
        v.hear(global(2.0, 0.0, 0.0), t0 + Duration::from_millis(150));
        v.hear(Heard::Plan(vec![[0.0, 0.0], [1.0, 0.0]]), t0);
        let (first, mut rx) = door.open();
        assert_eq!(first.len(), 2, "the pose and the plan");
        let Ok(Frame::Pose(p)) = (match &first[0] {
            Wire::Text(t) => Frame::from_text(t),
            Wire::Binary(b) => Frame::from_binary(b),
        }) else {
            panic!("the pose first");
        };
        assert_eq!(p.x, 2.0, "the latest pose, not the first");
        v.hear(global(3.0, 0.0, 0.0), t0 + Duration::from_millis(300));
        assert!(matches!(rx.try_recv(), Ok(Wire::Text(t)) if t.contains("\"x\":3.0")));
    }

    #[test]
    fn voxels_at_most_5_hz_and_3000_cubes() {
        let mut v = Views::new();
        let t0 = Instant::now();
        assert!(
            v.hear(Heard::Voxels(vec![[1.0, 0.0, 0.5]]), t0).is_none(),
            "no pose yet: no map"
        );
        v.hear(global(0.0, 0.0, 0.0), t0);
        let cloud: Vec<[f32; 3]> = (0..5_000).map(|i| [i as f32 * 0.01, 0.0, 0.5]).collect();
        let mut sent = 0;
        // Ten clouds a second for one second: five go out.
        for i in 0..10 {
            let at = t0 + Duration::from_millis(i * 100);
            if let Some(Frame::Voxels(c)) = v.hear(Heard::Voxels(cloud.clone()), at) {
                assert_eq!(c.len(), views_wire::MAX_VOXELS);
                assert!(c[0].at[0] <= c[1].at[0], "nearest first");
                sent += 1;
            }
        }
        assert_eq!(sent, 5);
        // The pose too, at most 10 Hz.
        assert!(v
            .hear(global(0.0, 0.0, 0.0), t0 + Duration::from_millis(50))
            .is_none());
    }
}
