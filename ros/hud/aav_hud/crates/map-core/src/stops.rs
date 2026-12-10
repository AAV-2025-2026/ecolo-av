//! Where the car stops for a place someone tapped: never on a building or the grass, but
//! on the road beside it, in its own lane, facing the way that lane is driven.
//!
//! | Tapped | The car stops |
//! |---|---|
//! | a road | there, in the right lane |
//! | free ground on the navigation map (a parking lot) | exactly there |
//! | a campus building | on the nearest named campus road to its walls |
//! | anything else | on the nearest road, if one is close; else nowhere ([`NoStop`]) |
//!
//! The navigation map (`/map`) has the last word: a stop is only ever on a free cell of
//! it, when there is one. Big roads (Bronson Avenue, Colonel By Drive) are never picked
//! for a building: someone must tap them.

use std::fmt;

use crate::{
    campus::{Campus, Road, Site, Way, Ways},
    geom::Point,
    grid::{Cell, Grid},
    streets::RoadClass,
};

/// A building farther than this from every road has no stop, metres.
const BUILDING_REACH_M: f32 = 90.0;
/// A tap off the road goes to one within this, metres.
const GROUND_REACH_M: f32 = 40.0;
/// A tap this far off the edge of a road is still on it: a finger is wide, metres.
const EDGE_M: f32 = 1.5;
/// A one-way road wider than this has more than one lane, metres.
const ONE_LANE_M: f32 = 5.5;
/// A road is looked at in pieces this long, metres.
const PIECE_M: f32 = 5.0;
/// From this many percent a cell of the navigation map is not free.
const NOT_FREE: u8 = 50;

/// Where the car would stop.
#[derive(Debug, Clone, PartialEq)]
pub struct Stop {
    /// The spot, map metres.
    pub at: Point,
    /// The way its lane is driven there (rad); None off the roads: face from the car.
    pub yaw: Option<f64>,
    /// The road's name, if it is on one that has a name.
    pub road: Option<String>,
}

/// Why there is nowhere to stop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoStop {
    /// No road near enough that the navigation map calls free.
    NoRoad,
    /// A building, and no lane map to find its road with.
    NoLaneMap,
}

impl fmt::Display for NoStop {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NoRoad => "No road here to stop on: tap a road",
            Self::NoLaneMap => "No lane map: tap the road itself",
        })
    }
}

/// What someone tapped, and where the car would stop for it.
#[derive(Debug, Clone, PartialEq)]
pub struct Target {
    /// What to call it: the building, the road, the lot.
    pub title: String,
    /// Carleton's code for the building: HS.
    pub code: Option<String>,
    /// Where the pin goes when there is no stop.
    pub tapped: Point,
    /// Where the car stops, or why it can't.
    pub stop: Result<Stop, NoStop>,
}

impl Target {
    /// Where the pin stands: where the car would stop.
    #[must_use]
    pub fn pin(&self) -> Point {
        self.stop.as_ref().map_or(self.tapped, |s| s.at)
    }

    /// One line on where the car stops: "Stops on Campus Avenue".
    #[must_use]
    pub fn stops(&self) -> Option<String> {
        let stop = self.stop.as_ref().ok()?;
        Some(match &stop.road {
            Some(road) if *road == self.title => "Stops here, in its lane".to_owned(),
            Some(road) => format!("Stops on {road}"),
            None if stop.yaw.is_some() => "Stops on the road there".to_owned(),
            None => "Stops here".to_owned(),
        })
    }
}

/// What was under the finger.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Under {
    /// The ground.
    Ground,
    /// A building, and its way when the map knows it.
    Building(Option<Way>),
}

/// The target of a tap at `tapped`. `car`: where the car is, to pick a two-way road's
/// side; `grid`: the navigation map; `street`: the name the street map writes there.
#[must_use]
pub fn target(
    campus: &Campus,
    tapped: Point,
    under: Under,
    street: Option<&str>,
    car: Option<Point>,
    grid: Option<&Grid>,
) -> Target {
    if let Under::Building(Some(way)) = under {
        if let Some((site, building)) = campus.site(way).zip(campus.building(way)) {
            return Target {
                title: building.name.clone(),
                code: building.code.clone(),
                tapped: site.centre(),
                stop: stop_for(campus, site, car, grid),
            };
        }
    }
    let on_building = under != Under::Ground;
    let p = to_f32(tapped);
    let roads = campus.lanes.as_ref().map_or(&[][..], |l| &l.roads);
    let here = (!on_building)
        .then(|| near(roads, &[vec![p]], car, |r| r.width_m / 2.0 + EDGE_M, grid))
        .flatten();
    let lot = campus.lots.iter().find(|l| inside(&l.ring, p));
    let free = !on_building && grid.is_some_and(|g| is_free(g, tapped));
    let stop = if let Some(on_the_road) = here {
        Ok(on_the_road)
    } else if free || (!on_building && grid.is_none()) {
        // With no map at all the goal is refused later, with its own reason.
        Ok(Stop {
            at: tapped,
            yaw: None,
            road: None,
        })
    } else {
        let quiet = |r: &Road| {
            if r.class >= RoadClass::Major {
                0.0
            } else {
                GROUND_REACH_M
            }
        };
        near(roads, &[vec![p]], car, quiet, grid).ok_or(NoStop::NoRoad)
    };
    let road = stop.as_ref().ok().and_then(|s| s.road.clone());
    let title = match (lot, on_building) {
        (_, true) => "Building".to_owned(),
        (Some(lot), _) if road.is_none() => match &lot.name {
            Some(name) => format!("Parking lot {name}"),
            None => "Parking lot".to_owned(),
        },
        _ => road
            .or_else(|| street.map(str::to_owned))
            .unwrap_or_else(|| "This spot".to_owned()),
    };
    Target {
        title,
        code: None,
        tapped,
        stop,
    }
}

/// Where the car stops for a campus building: on the nearest named campus road to its
/// walls.
fn stop_for(
    campus: &Campus,
    site: &Site,
    car: Option<Point>,
    grid: Option<&Grid>,
) -> Result<Stop, NoStop> {
    let lanes = campus.lanes.as_ref().ok_or(NoStop::NoLaneMap)?;
    let reach = |r: &Road| {
        if r.name.is_none() || r.class >= RoadClass::Major {
            0.0
        } else {
            BUILDING_REACH_M
        }
    };
    near(&lanes.roads, &site.walls, car, reach, grid).ok_or(NoStop::NoRoad)
}

/// The nearest stop on a road to some lines, at most `reach` of that road from them.
fn near(
    roads: &[Road],
    lines: &[Vec<[f32; 2]>],
    car: Option<Point>,
    reach: impl Fn(&Road) -> f32,
    grid: Option<&Grid>,
) -> Option<Stop> {
    let mut found: Vec<(f32, &Road, [f32; 2], [f32; 2])> = Vec::new();
    for road in roads {
        let reach = reach(road);
        if reach <= 0.0 {
            continue;
        }
        // The nearest spot of each short piece, so a blocked one leaves the next best.
        for w in road.points.windows(2).flat_map(pieces) {
            let nearest = lines
                .iter()
                .flat_map(|line| line.iter().map(|&p| nearest_on(p, w[0], w[1])))
                .chain(lines.iter().flat_map(|line| {
                    line.windows(2)
                        .flat_map(|wall| w.iter().map(|&end| (distance(end, wall), end)))
                }))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((d, at)) = nearest.filter(|(d, _)| *d <= reach) {
                let way = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
                found.push((d, road, at, way));
            }
        }
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    found
        .into_iter()
        .filter_map(|(_, road, at, way)| in_lane(road, at, way, car))
        .find(|stop| grid.is_none_or(|g| is_free(g, stop.at)))
}

/// A stretch of road in pieces of at most [`PIECE_M`].
fn pieces(w: &[[f32; 2]]) -> impl Iterator<Item = [[f32; 2]; 2]> {
    let ([ax, ay], [bx, by]) = (w[0], w[1]);
    let n = ((bx - ax).hypot(by - ay) / PIECE_M).ceil().max(1.0);
    let at = move |i: f32| [ax + (bx - ax) * i / n, ay + (by - ay) * i / n];
    (0..n as usize).map(move |i| [at(i as f32), at(i as f32 + 1.0)])
}

/// The stop in the right lane of `road` at `at`, where the road runs along `way`.
fn in_lane(road: &Road, at: [f32; 2], way: [f32; 2], car: Option<Point>) -> Option<Stop> {
    let at = to_f64(at);
    let way = to_f64(way);
    let length = way.length();
    if length <= 1e-6 {
        return None;
    }
    let mut way = way * (1.0 / length);
    // A two-way road: the side that drives on from where the car is.
    if road.ways == Ways::Both && car.is_some_and(|c| way.dot(at - c) < 0.0) {
        way = way * -1.0;
    }
    let width = f64::from(road.width_m);
    let aside = match road.ways {
        Ways::One | Ways::Half if road.width_m <= ONE_LANE_M => 0.0,
        _ => width / 4.0,
    };
    let right = Point::new(way.y, -way.x);
    Some(Stop {
        at: at + right * aside,
        yaw: Some(way.y.atan2(way.x)),
        road: road.name.clone(),
    })
}

/// Whether the navigation map says the car may be here.
fn is_free(grid: &Grid, p: Point) -> bool {
    matches!(grid.at(p), Some(Cell::Occupancy(v)) if v < NOT_FREE)
}

/// How far `p` is from a stretch of road, and the spot on it.
fn nearest_on(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> (f32, [f32; 2]) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let at = [a[0] + dx * t, a[1] + dy * t];
    ((p[0] - at[0]).hypot(p[1] - at[1]), at)
}

fn distance(p: [f32; 2], wall: &[[f32; 2]]) -> f32 {
    nearest_on(p, wall[0], wall[1]).0
}

/// Whether a ring goes round a point.
fn inside(ring: &[[f32; 2]], p: [f32; 2]) -> bool {
    let last = ring.len().saturating_sub(1);
    (0..ring.len())
        .filter(|&i| {
            let (a, b) = (ring[i], ring[if i == 0 { last } else { i - 1 }]);
            (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
        })
        .count()
        % 2
        == 1
}

fn to_f32(p: Point) -> [f32; 2] {
    [p.x as f32, p.y as f32]
}

fn to_f64(p: [f32; 2]) -> Point {
    Point::new(p[0].into(), p[1].into())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;
    use crate::{
        campus::{LaneMap, Lot},
        geom::Pose,
        grid::GridInfo,
        streets::{Extent, Solid, TileShapes},
    };

    const MACKENZIE: Way = Way(1);

    fn road(name: Option<&str>, class: RoadClass, ways: Ways, points: &[[f32; 2]]) -> Road {
        Road {
            name: name.map(str::to_owned),
            class,
            width_m: 8.0,
            ways,
            points: points.to_vec(),
        }
    }

    /// A building 20 m square round (0, 0); a lane with no name 15 m south of it, Campus
    /// Avenue (one way, north) 30 m east, Bronson Avenue 20 m west, a lot to the north.
    fn campus() -> Campus {
        let square = [[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]];
        let mut walls = square.to_vec();
        walls.push(square[0]);
        let roof = [0, 1, 2, 0, 2, 3].map(|i: usize| square[i]).to_vec();
        let mut c = Campus::named(MACKENZIE, "ME", "Mackenzie Building");
        c.add_sites(&TileShapes {
            solids: vec![Solid::new(Some(MACKENZIE), None, vec![walls], roof)],
            ..TileShapes::default()
        });
        c.lots.push(Lot {
            name: Some("P5".into()),
            ring: vec![[-20.0, 40.0], [20.0, 40.0], [20.0, 80.0], [-20.0, 80.0]],
        });
        c.lanes = Some(LaneMap {
            roads: vec![
                road(
                    None,
                    RoadClass::Service,
                    Ways::Both,
                    &[[-50.0, -25.0], [50.0, -25.0]],
                ),
                road(
                    Some("Campus Avenue"),
                    RoadClass::Medium,
                    Ways::One,
                    &[[40.0, -100.0], [40.0, 100.0]],
                ),
                road(
                    Some("Bronson Avenue"),
                    RoadClass::Major,
                    Ways::Half,
                    &[[-30.0, 100.0], [-30.0, -100.0]],
                ),
            ],
            covers: Extent {
                min: [-200.0; 2],
                max: [200.0; 2],
            },
        });
        c
    }

    /// 1 m cells from (-200, -200); `free` says which.
    fn grid(free: impl Fn(f64, f64) -> bool) -> Grid {
        let info = GridInfo {
            resolution: 1.0,
            width: 400,
            height: 400,
            origin: Pose::new(-200.0, -200.0, 0.0),
        };
        let cells = (0..400 * 400)
            .map(|i| {
                let (x, y) = (f64::from(i % 400) - 199.5, f64::from(i / 400) - 199.5);
                if free(x, y) {
                    0
                } else {
                    100
                }
            })
            .collect();
        Grid::new(info, "map".into(), cells).expect("a grid")
    }

    fn tap(p: (f64, f64), under: Under, car: (f64, f64), grid: &Grid) -> Target {
        let car = Some(Point::new(car.0, car.1));
        target(
            &campus(),
            Point::new(p.0, p.1),
            under,
            None,
            car,
            Some(grid),
        )
    }

    #[test]
    fn a_building_stops_on_its_named_road_never_inside() {
        let all = grid(|_, _| true);
        let t = tap(
            (3.0, 3.0),
            Under::Building(Some(MACKENZIE)),
            (0.0, -90.0),
            &all,
        );
        assert_eq!(t.title, "Mackenzie Building");
        assert_eq!(t.code.as_deref(), Some("ME"));
        let stop = t.stop.clone().expect("a stop");
        // Not the nameless lane, though nearer; not Bronson. The right lane, driving north.
        assert_eq!(stop.road.as_deref(), Some("Campus Avenue"));
        assert!((stop.at.x - 42.0).abs() < 1e-3, "{stop:?}");
        assert!((stop.yaw.expect("a way") - FRAC_PI_2).abs() < 1e-6);
        assert_eq!(t.stops().as_deref(), Some("Stops on Campus Avenue"));
        assert_eq!(t.pin(), stop.at);
    }

    #[test]
    fn a_blocked_road_is_no_stop() {
        let nothing = grid(|_, _| false);
        let building = Under::Building(Some(MACKENZIE));
        let t = tap((0.0, 0.0), building, (0.0, -90.0), &nothing);
        assert_eq!(t.stop, Err(NoStop::NoRoad));
        assert_eq!(t.title, "Mackenzie Building");
        assert_eq!(t.stops(), None);
        // Half the road blocked: the nearest part that is free.
        let north = grid(|_, y| y > 0.0);
        let t = tap((0.0, 0.0), building, (0.0, -90.0), &north);
        assert!(t.stop.expect("a stop").at.y >= 0.0);
    }

    #[test]
    fn no_lane_map_no_stop_for_a_building() {
        let mut c = campus();
        c.lanes = None;
        let under = Under::Building(Some(MACKENZIE));
        let t = target(&c, Point::default(), under, None, None, None);
        assert_eq!(t.stop, Err(NoStop::NoLaneMap));
    }

    #[test]
    fn a_road_stops_in_the_lane_that_drives_on_from_the_car() {
        let all = grid(|_, _| true);
        let west = tap((20.0, -24.0), Under::Ground, (100.0, -25.0), &all);
        let stop = west.stop.expect("a stop");
        // Driving west, the right lane is the north one.
        assert!((stop.yaw.expect("a way").abs() - PI).abs() < 1e-6);
        assert!((stop.at.y + 23.0).abs() < 1e-3);
        assert_eq!(west.title, "This spot");
        let east = tap((20.0, -24.0), Under::Ground, (-100.0, -25.0), &all);
        let stop = east.stop.expect("a stop");
        assert!(stop.yaw.expect("a way").abs() < 1e-6);
        assert!((stop.at.y + 27.0).abs() < 1e-3);
        let t = tap((41.0, 50.0), Under::Ground, (40.0, 0.0), &all);
        assert_eq!(t.title, "Campus Avenue");
        assert_eq!(t.stops().as_deref(), Some("Stops here, in its lane"));
    }

    #[test]
    fn free_ground_is_exactly_there_and_grass_goes_to_the_road() {
        let all = grid(|_, _| true);
        let t = tap((0.0, 60.0), Under::Ground, (0.0, 0.0), &all);
        assert_eq!(t.title, "Parking lot P5");
        let stop = t.stop.expect("a stop");
        assert_eq!((stop.at, stop.yaw), (Point::new(0.0, 60.0), None));

        // Only the roads are free, as on the campus's map.
        let roads = grid(|x, y| (x - 40.0).abs() < 4.5 || (y + 25.0).abs() < 4.5);
        let grass = tap((60.0, 50.0), Under::Ground, (40.0, 0.0), &roads);
        assert_eq!(
            grass.stop.expect("a stop").road.as_deref(),
            Some("Campus Avenue")
        );
        let far = tap((150.0, 150.0), Under::Ground, (40.0, 0.0), &roads);
        assert_eq!(far.stop, Err(NoStop::NoRoad));
        assert_eq!(far.pin(), Point::new(150.0, 150.0));
    }

    #[test]
    fn some_other_building_is_never_the_stop_itself() {
        let all = grid(|_, _| true);
        let t = tap((60.0, 50.0), Under::Building(None), (40.0, 0.0), &all);
        assert_eq!(
            t.stop.expect("a stop").road.as_deref(),
            Some("Campus Avenue")
        );
        let t = tap((150.0, 150.0), Under::Building(None), (40.0, 0.0), &all);
        assert_eq!(t.stop, Err(NoStop::NoRoad));
    }
}
