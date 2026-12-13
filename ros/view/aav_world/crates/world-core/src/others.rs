//! The other cars' bodies (section 6, step 5): each virtual car's Ravensim gets every other
//! virtual car's body, so its lidar and cameras see them and it brakes for them.
//!
//! ```text
//!   world sim:  mppi_lag-1's truth (61) ──> spawn once, then place at 10 Hz ──> Ravensim on 62
//!               mpc_lag_rs-2's truth (62) ─> spawn once, then place at 10 Hz ──> Ravensim on 61
//! ```
//!
//! Each body is `model://car` (`aav_sim_models/models/car`), named after its car, placed at
//! that car's `/vehicle/sim/truth` (where it really is, not where it thinks it is) with a
//! zero twist, so it holds there until the next place. **Never into a real car**: an order
//! only ever goes to a domain whose car announced itself VIRTUAL, on 61-80; the real car
//! (42) gets nothing and is never placed anywhere (Alternative H, not built).

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    cars::{Kind, Registry},
    pose::{Heard, Pose, Track},
};

/// The body every other car gets.
pub const MODEL: &str = "model://car";
/// How often the bodies are placed, seconds: 10 Hz.
pub const PLACE_EVERY: f64 = 0.1;
/// The simulator's own car: never a body's name.
pub const OWN_CAR: &str = "aav";

/// One thing to ask of one virtual car's Ravensim.
#[derive(Clone, Debug, PartialEq)]
pub enum Order {
    /// `spawn_entity`: `model://car` named `name`, at `pose`, `z` m up (the ground there).
    Spawn {
        into: u8,
        name: String,
        pose: Pose,
        z: f64,
    },
    /// `set_entity_state`: the body `name` at `pose`, `z` m up, twist zero.
    Place {
        into: u8,
        name: String,
        pose: Pose,
        z: f64,
    },
}

impl Order {
    /// The domain the order goes to.
    pub fn into(&self) -> u8 {
        match self {
            Order::Spawn { into, .. } | Order::Place { into, .. } => *into,
        }
    }

    /// The body's name.
    pub fn name(&self) -> &str {
        match self {
            Order::Spawn { name, .. } | Order::Place { name, .. } => name,
        }
    }
}

/// Which bodies are where, and every virtual car's truth.
#[derive(Clone, Debug, Default)]
pub struct Others {
    /// Each virtual car's truth, by domain, and its last height (m: the ground under it).
    truths: BTreeMap<u8, (Track, f64)>,
    /// (into, name): spawned and not lost since.
    spawned: BTreeSet<(u8, String)>,
    /// When the bodies were last placed.
    last: Option<f64>,
}

impl Others {
    /// `/vehicle/sim/truth` from a domain, and its height `z`. Only a virtual car's domain
    /// has one.
    pub fn hear_truth(&mut self, domain: u8, heard: Heard, z: f64) {
        if Kind::of_domain(domain) == Some(Kind::Virtual) {
            let (track, height) = self.truths.entry(domain).or_default();
            track.push(heard);
            *height = z;
        }
    }

    /// A Ravensim said no to a body (it restarted, or never had it): spawn it again next.
    pub fn lost(&mut self, into: u8, name: &str) {
        self.spawned.remove(&(into, name.to_owned()));
    }

    /// The orders due now: at most every [`PLACE_EVERY`]. Each virtual car with a fresh
    /// truth goes into every other virtual car: a spawn the first time, a place after.
    pub fn orders(&mut self, cars: &Registry, now: f64) -> Vec<Order> {
        // A millisecond's slack: the window's frames don't fall exactly on 100 ms.
        if self.last.is_some_and(|t| now - t < PLACE_EVERY - 1e-3) {
            return Vec::new();
        }
        self.last = Some(now);
        // Only cars that said VIRTUAL, on a virtual car's domain (the registry checks both).
        let virtual_cars: Vec<_> = cars
            .cars()
            .filter(|c| c.kind == Kind::Virtual && Kind::of_domain(c.domain) == Some(Kind::Virtual))
            .collect();
        let mut orders = Vec::new();
        for body in &virtual_cars {
            if body.name == OWN_CAR {
                continue;
            }
            let Some((track, z)) = self.truths.get(&body.domain) else {
                continue;
            };
            // A silent car's body stays where it was last put.
            if track.is_stale(now) {
                continue;
            }
            let Some(pose) = track.at(now) else {
                continue;
            };
            for target in virtual_cars.iter().filter(|t| t.domain != body.domain) {
                let key = (target.domain, body.name.clone());
                let order = if self.spawned.contains(&key) {
                    Order::Place {
                        into: target.domain,
                        name: body.name.clone(),
                        pose,
                        z: *z,
                    }
                } else {
                    self.spawned.insert(key);
                    Order::Spawn {
                        into: target.domain,
                        name: body.name.clone(),
                        pose,
                        z: *z,
                    }
                };
                orders.push(order);
            }
        }
        orders
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cars::Announcement;

    fn announce(cars: &mut Registry, name: &str, kind: u8, domain: u8) {
        cars.hear_car(
            domain,
            Announcement {
                name: name.into(),
                colour: "#3cb44b".into(),
                kind,
                domain,
                car_file: String::new(),
            },
        )
        .unwrap();
    }

    fn at(x: f64, t: f64) -> Heard {
        Heard {
            pose: Pose {
                x,
                y: 0.0,
                yaw: 0.0,
            },
            stamp: t,
            arrived: t,
        }
    }

    fn three_cars() -> (Registry, Others) {
        let mut cars = Registry::default();
        announce(&mut cars, "orin", 0, 42);
        announce(&mut cars, "mppi-1", 1, 61);
        announce(&mut cars, "mpc-2", 1, 62);
        let mut others = Others::default();
        for t in [0.0, 0.05] {
            others.hear_truth(61, at(10.0 + t, t), 0.0);
            others.hear_truth(62, at(20.0 + t, t), 0.0);
            // The real car has no truth topic; one heard there is dropped.
            others.hear_truth(42, at(99.0, t), 0.0);
        }
        (cars, others)
    }

    #[test]
    fn never_writes_into_a_real_car() {
        let (cars, mut others) = three_cars();
        for step in 0..30 {
            let now = 0.05 + f64::from(step) * PLACE_EVERY;
            others.hear_truth(61, at(10.0 + now, now), 0.0);
            others.hear_truth(62, at(20.0 + now, now), 0.0);
            let orders = others.orders(&cars, now);
            assert!(!orders.is_empty());
            assert!(orders.iter().all(|o| o.into() != 42), "{orders:?}");
            assert!(
                orders.iter().all(|o| o.name() != "orin"),
                "the real car is no body"
            );
        }
    }

    #[test]
    fn each_virtual_car_gets_the_others_body_spawned_once_then_placed() {
        let (cars, mut others) = three_cars();
        let first = others.orders(&cars, 0.05);
        assert_eq!(first.len(), 2);
        assert!(first.contains(&Order::Spawn {
            into: 62,
            name: "mppi-1".into(),
            pose: Pose {
                x: 10.05,
                y: 0.0,
                yaw: 0.0
            },
            z: 0.0,
        }));
        assert!(first
            .iter()
            .any(|o| matches!(o, Order::Spawn { into: 61, name, .. } if name == "mpc-2")));
        // Never its own body.
        assert!(first.iter().all(|o| match o.into() {
            61 => o.name() != "mppi-1",
            62 => o.name() != "mpc-2",
            _ => false,
        }));
        // Too soon: nothing. At 10 Hz: places, no second spawn.
        assert!(others.orders(&cars, 0.1).is_empty());
        let next = others.orders(&cars, 0.16);
        assert_eq!(next.len(), 2);
        assert!(next.iter().all(|o| matches!(o, Order::Place { .. })));
    }

    #[test]
    fn a_lost_body_is_spawned_again() {
        let (cars, mut others) = three_cars();
        others.orders(&cars, 0.05);
        others.lost(61, "mpc-2");
        let again = others.orders(&cars, 0.2);
        assert!(again
            .iter()
            .any(|o| matches!(o, Order::Spawn { into: 61, .. })));
        assert!(again
            .iter()
            .any(|o| matches!(o, Order::Place { into: 62, .. })));
    }

    #[test]
    fn a_silent_cars_body_stays_put() {
        let (cars, mut others) = three_cars();
        others.orders(&cars, 0.05);
        // Both truths stopped at 0.05 s: long after, nothing is placed.
        assert!(others.orders(&cars, 30.0).is_empty());
    }
}
