//! Others' bodies into a virtual car's Ravensim (section 3; was `world-core` `others`).
//!
//! ```text
//!  /world/virtual/bodies ──> Placing ──> Spawn  (once per body, its model by kind)
//!                                   ├──> Place  (10 Hz: pose AND twist, so it moves between)
//!                                   └──> Delete (a body gone from the list)
//! ```
//!
//! | Kind | Model |
//! |---|---|
//! | car | `model://car`, at the body's `base_link` (our car's shape) |
//! | person, cyclist | `model://post` (0.5 x 0.5 x 1.8 m, `sim_check`'s stand-in person) |
//! | cone | `model://cone` |
//! | other | `model://obstacle` |
//! | drone | `model://drone` (the sample quad's outline), at its height (RavenBody step 8) |

use std::collections::BTreeSet;

use crate::body::{Body, BodyKind, State};
use crate::link::{base_of, CarShape};

/// Ravensim's model for a kind, or `None` (not placed).
#[must_use]
pub fn model(kind: BodyKind) -> Option<&'static str> {
    match kind {
        BodyKind::Car => Some("model://car"),
        BodyKind::Person | BodyKind::Cyclist => Some("model://post"),
        BodyKind::Cone => Some("model://cone"),
        BodyKind::Other => Some("model://obstacle"),
        BodyKind::Drone => Some("model://drone"),
    }
}

/// The entity's name in Ravensim: `peer_` and the id, every character but letters, digits,
/// `-` and `_` made `_`.
#[must_use]
pub fn entity_name(id: &str) -> String {
    let clean: String = id
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    format!("peer_{clean}")
}

/// Where a model goes: its origin's pose and twist (map frame).
fn placed(body: &Body, car: CarShape) -> State {
    match body.kind {
        BodyKind::Car => {
            let (x, y, yaw) = base_of(&body.state, car);
            // The model's origin moves as the body's centre less w x r: close enough at
            // 10 Hz for a car's turn rate; the next place corrects it.
            State {
                x,
                y,
                yaw,
                ..body.state
            }
        }
        _ => body.state,
    }
}

/// One call to Ravensim.
#[derive(Clone, Debug, PartialEq)]
pub enum Order {
    /// `spawn_entity`: `model` named `name` at `state`.
    Spawn {
        name: String,
        model: &'static str,
        state: State,
    },
    /// `set_entity_state`: `name` at `state`, its twist too.
    Place { name: String, state: State },
    /// `delete_entity`.
    Delete { name: String },
}

/// Which bodies are in this Ravensim.
#[derive(Clone, Debug)]
pub struct Placing {
    car: CarShape,
    /// Entity name -> spawned (and not lost since).
    spawned: BTreeSet<String>,
    /// Entity names asked to spawn and not yet answered: not asked again until lost.
    asked: BTreeSet<String>,
}

impl Placing {
    /// `car`: the shape of `model://car` (ours, `vehicle.yaml`).
    #[must_use]
    pub fn new(car: CarShape) -> Self {
        Self {
            car,
            spawned: BTreeSet::new(),
            asked: BTreeSet::new(),
        }
    }

    /// Ravensim said no (it restarted, or never had it): spawn it again next time.
    pub fn lost(&mut self, name: &str) {
        self.spawned.remove(name);
        self.asked.remove(name);
    }

    /// The orders for the bodies heard now: a spawn the first time, a place after, a delete
    /// for each one no longer heard.
    pub fn orders(&mut self, bodies: &[Body]) -> Vec<Order> {
        let mut orders = Vec::new();
        let mut now = BTreeSet::new();
        for body in bodies {
            let Some(model) = model(body.kind) else {
                continue;
            };
            let name = entity_name(&body.id);
            now.insert(name.clone());
            let state = placed(body, self.car);
            if self.spawned.contains(&name) {
                orders.push(Order::Place { name, state });
            } else {
                self.spawned.insert(name.clone());
                self.asked.insert(name.clone());
                orders.push(Order::Spawn { name, model, state });
            }
        }
        let gone: Vec<String> = self.spawned.difference(&now).cloned().collect();
        for name in gone {
            self.spawned.remove(&name);
            self.asked.remove(&name);
            orders.push(Order::Delete { name });
        }
        orders
    }

    /// How many bodies are in.
    #[must_use]
    pub fn count(&self) -> usize {
        self.spawned.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{Shape, Size};

    const CAR: CarShape = CarShape {
        size: Size {
            length: 2.121,
            width: 1.015,
            height: 1.72,
        },
        rear_overhang: 0.40,
    };

    fn body(id: &str, kind: BodyKind, x: f64) -> Body {
        Body {
            id: id.into(),
            kind,
            shape: Shape::Box,
            size: Size::PERSON,
            state: State {
                vx: 1.2,
                ..State::at(x, 0.0, 0.0)
            },
            colour: String::new(),
        }
    }

    #[test]
    fn spawn_once_then_place_with_the_twist_then_delete() {
        let mut p = Placing::new(CAR);
        let walker = [body("laptop/crowd/walker-1", BodyKind::Person, 5.0)];
        let first = p.orders(&walker);
        assert!(matches!(
            &first[..],
            [Order::Spawn {
                model: "model://post",
                ..
            }]
        ));
        let second = p.orders(&walker);
        match &second[..] {
            [Order::Place { state, .. }] => assert!((state.vx - 1.2).abs() < 1e-9),
            other => panic!("{other:?}"),
        }
        let gone = p.orders(&[]);
        assert_eq!(
            gone,
            vec![Order::Delete {
                name: "peer_laptop_crowd_walker-1".into()
            }]
        );
        assert_eq!(p.count(), 0);
    }

    #[test]
    fn a_lost_body_is_spawned_again() {
        let mut p = Placing::new(CAR);
        let car = [body("laptop/mpc-2/car", BodyKind::Car, 10.0)];
        let _ = p.orders(&car);
        p.lost("peer_laptop_mpc-2_car");
        assert!(matches!(
            &p.orders(&car)[..],
            [Order::Spawn {
                model: "model://car",
                ..
            }]
        ));
    }

    #[test]
    fn a_car_goes_in_at_its_rear_axle_and_a_drone_at_its_height() {
        let mut p = Placing::new(CAR);
        let mut drone = body("team/drone-1", BodyKind::Drone, 0.0);
        drone.state.z = 3.0;
        let bodies = [body("laptop/mpc-2/car", BodyKind::Car, 10.0), drone];
        match &p.orders(&bodies)[..] {
            [Order::Spawn {
                model: "model://car",
                state: car,
                ..
            }, Order::Spawn {
                model: "model://drone",
                state: flying,
                ..
            }] => {
                assert!((car.x - (10.0 - CAR.centre_ahead())).abs() < 1e-9);
                assert!((flying.z - 3.0).abs() < 1e-9);
            }
            other => panic!("{other:?}"),
        }
    }
}
