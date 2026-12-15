//! Every car the world sim knows, by domain (section 3, who's who). A car is found **only**
//! by its `/system/car` (`aav_interfaces/CarInfo`): a pose or a parts list from a domain
//! with no car announced is dropped. The domain rule is the launch's (`cars.py`): the real
//! car only on 42, a virtual car only on 61-80.

use std::{collections::BTreeMap, fmt, ops::RangeInclusive};

use crate::{
    colour::{self, Rgb},
    pose::{Heard, Track},
};

/// The real car's domain.
pub const REAL_DOMAIN: u8 = 42;
/// The world domain: every peer's bodies (`/world/bodies`, `/world/peers`), across
/// computers (`docs/designs/2026-12-14_p2p-world.md`, DQ2).
pub const WORLD_DOMAIN: u8 = 101;
/// The virtual cars' domains.
pub const VIRTUAL_DOMAINS: RangeInclusive<u8> = 61..=80;
/// `SensorSource.REAL`: a part on real data. Any other source (SIM, BENCH, REPLAY,
/// STANDS) is fake, and the car gets a red outline (section 9).
pub const SOURCE_REAL: u8 = 0;

/// Which car a domain holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The real car, only on [`REAL_DOMAIN`].
    Real,
    /// A virtual car on a laptop, only on [`VIRTUAL_DOMAINS`].
    Virtual,
    /// The world domain ([`WORLD_DOMAIN`], the peer-to-peer world): bodies and peer notes
    /// only, no car's stack. Never a car's kind: [`Kind::of_domain`] and
    /// [`Kind::from_code`] never give it.
    World,
}

impl Kind {
    /// `CarInfo.REAL_CAR` (0) or `CarInfo.VIRTUAL_CAR` (1).
    pub fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Kind::Real),
            1 => Some(Kind::Virtual),
            _ => None,
        }
    }

    /// The kind of car a domain may hold; `None`: the world sim doesn't watch it.
    pub fn of_domain(domain: u8) -> Option<Self> {
        if domain == REAL_DOMAIN {
            Some(Kind::Real)
        } else if VIRTUAL_DOMAINS.contains(&domain) {
            Some(Kind::Virtual)
        } else {
            None
        }
    }

    /// For the screen.
    pub fn word(self) -> &'static str {
        match self {
            Kind::Real => "real",
            Kind::Virtual => "virtual",
            Kind::World => "world",
        }
    }
}

/// Every domain the world sim watches: 42, then 61-80.
pub fn watched_domains() -> impl Iterator<Item = u8> {
    std::iter::once(REAL_DOMAIN).chain(VIRTUAL_DOMAINS)
}

/// One `/system/car` message, as heard.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Announcement {
    pub name: String,
    pub colour: String,
    /// `CarInfo.kind`.
    pub kind: u8,
    /// `CarInfo.domain`: the domain the car says it is on.
    pub domain: u8,
    pub car_file: String,
}

/// One slot and the part in it, from `/system/parts`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Part {
    pub slot: String,
    pub part: String,
    /// A `SensorSource` value: [`SOURCE_REAL`], SIM...
    pub source: u8,
}

/// Why an announcement wasn't taken.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The world sim doesn't watch this domain.
    NotWatched(u8),
    /// `kind` is neither REAL_CAR nor VIRTUAL_CAR.
    UnknownKind(u8),
    /// The message says one domain, but was heard on another.
    WrongDomain { says: u8, heard_on: u8 },
    /// A real car off 42, or a virtual car off 61-80.
    KindNotHere { kind: Kind, domain: u8 },
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Refusal::NotWatched(d) => write!(f, "domain {d} isn't watched (42, 61-80)"),
            Refusal::UnknownKind(k) => write!(f, "kind {k} is neither REAL_CAR nor VIRTUAL_CAR"),
            Refusal::WrongDomain { says, heard_on } => {
                write!(f, "heard on domain {heard_on}, but it says {says}")
            }
            Refusal::KindNotHere { kind, domain } => {
                write!(f, "a {} car can't be on domain {domain}", kind.word())
            }
        }
    }
}

/// One car, as the world sim knows it.
#[derive(Clone, Debug, PartialEq)]
pub struct Car {
    pub name: String,
    pub colour: Rgb,
    pub kind: Kind,
    pub domain: u8,
    pub car_file: String,
    /// Its last two poses on the map.
    pub track: Track,
    /// Its slots and parts; empty until `/system/parts` is heard.
    pub parts: Vec<Part>,
    /// Another car heard on the same domain, in words: the domain is drawn red.
    pub clash: Option<String>,
}

impl Car {
    /// A part on anything but real data (section 9's red outline).
    pub fn has_fake_part(&self) -> bool {
        self.parts.iter().any(|p| p.source != SOURCE_REAL)
    }

    /// The words over the car: its name and domain.
    pub fn label(&self) -> String {
        format!("{} ({})", self.name, self.domain)
    }
}

/// Every car, by domain.
#[derive(Clone, Debug, Default)]
pub struct Registry {
    cars: BTreeMap<u8, Car>,
}

impl Registry {
    /// A `/system/car` heard on `heard_on`. The first car on a domain stays; another name
    /// there marks a clash.
    ///
    /// # Errors
    ///
    /// A [`Refusal`] when the domain is not watched, the kind is unknown, or the car is on the
    /// wrong domain for its kind.
    pub fn hear_car(&mut self, heard_on: u8, said: Announcement) -> Result<&Car, Refusal> {
        let allowed = Kind::of_domain(heard_on).ok_or(Refusal::NotWatched(heard_on))?;
        let kind = Kind::from_code(said.kind).ok_or(Refusal::UnknownKind(said.kind))?;
        if said.domain != heard_on {
            return Err(Refusal::WrongDomain {
                says: said.domain,
                heard_on,
            });
        }
        if kind != allowed {
            return Err(Refusal::KindNotHere {
                kind,
                domain: heard_on,
            });
        }
        Ok(self.take(heard_on, kind, said))
    }

    /// A `/system/car` heard on the domain of the screen's own car (`aav_web`'s own
    /// `ROS_DOMAIN_ID`, the screens in the browser, R7): on 42 or 61-80 the domain rule as
    /// [`Registry::hear_car`]; on any other (a test run's: 94, 117, 140...) either kind,
    /// as long as it says the domain it was heard on.
    ///
    /// # Errors
    ///
    /// A [`Refusal`] when the kind is unknown or the car is on the wrong domain for its kind.
    pub fn hear_own_car(&mut self, heard_on: u8, said: Announcement) -> Result<&Car, Refusal> {
        if Kind::of_domain(heard_on).is_some() {
            return self.hear_car(heard_on, said);
        }
        let kind = Kind::from_code(said.kind).ok_or(Refusal::UnknownKind(said.kind))?;
        if said.domain != heard_on {
            return Err(Refusal::WrongDomain {
                says: said.domain,
                heard_on,
            });
        }
        Ok(self.take(heard_on, kind, said))
    }

    /// The car on `heard_on` as announced: the first stays; another name marks a clash.
    fn take(&mut self, heard_on: u8, kind: Kind, said: Announcement) -> &Car {
        let car = self.cars.entry(heard_on).or_insert_with(|| Car {
            name: said.name.clone(),
            colour: colour::or_grey(&said.colour),
            kind,
            domain: heard_on,
            car_file: said.car_file.clone(),
            track: Track::default(),
            parts: Vec::new(),
            clash: None,
        });
        if car.name != said.name {
            car.clash = Some(format!(
                "domain {heard_on} has two cars: '{}' and '{}'",
                car.name, said.name
            ));
        }
        car
    }

    /// A pose on the map from `domain`. `false`: no car announced there, so it is dropped.
    pub fn hear_pose(&mut self, domain: u8, heard: Heard) -> bool {
        self.cars
            .get_mut(&domain)
            .map(|car| car.track.push(heard))
            .is_some()
    }

    /// `/system/parts` from `domain`. `false`: no car announced there, so it is dropped.
    pub fn hear_parts(&mut self, domain: u8, parts: Vec<Part>) -> bool {
        self.cars
            .get_mut(&domain)
            .map(|car| car.parts = parts)
            .is_some()
    }

    /// The car on a domain.
    pub fn car(&self, domain: u8) -> Option<&Car> {
        self.cars.get(&domain)
    }

    /// Every car, by domain: the real car first.
    pub fn cars(&self) -> impl Iterator<Item = &Car> {
        self.cars.values()
    }

    pub fn is_empty(&self) -> bool {
        self.cars.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pose::Pose;

    fn announcement(name: &str, kind: u8, domain: u8) -> Announcement {
        Announcement {
            name: name.into(),
            colour: "#e6194b".into(),
            kind,
            domain,
            car_file: "virtual.yaml".into(),
        }
    }

    fn pose_at(x: f64, t: f64) -> Heard {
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

    #[test]
    fn a_car_is_found_only_by_its_system_car() {
        let mut cars = Registry::default();
        // Poses and parts on a domain with no /system/car: no car.
        assert!(!cars.hear_pose(61, pose_at(1.0, 0.0)));
        assert!(!cars.hear_parts(61, Vec::new()));
        assert!(cars.is_empty());
        let car = cars.hear_car(61, announcement("twin-1", 1, 61)).unwrap();
        assert_eq!(car.name, "twin-1");
        assert_eq!(car.colour, [230, 25, 75]);
        assert_eq!(car.label(), "twin-1 (61)");
        assert!(cars.hear_pose(61, pose_at(1.0, 0.0)));
        assert_eq!(cars.car(61).unwrap().track.last().unwrap().x, 1.0);
        // The pose heard before the car stays dropped: it is not kept for later.
        assert_eq!(cars.cars().count(), 1);
    }

    #[test]
    fn the_domain_rule() {
        let mut cars = Registry::default();
        assert!(cars.hear_car(42, announcement("orin", 0, 42)).is_ok());
        assert_eq!(
            cars.hear_car(62, announcement("orin", 0, 62)).unwrap_err(),
            Refusal::KindNotHere {
                kind: Kind::Real,
                domain: 62
            }
        );
        assert_eq!(
            cars.hear_car(42, announcement("x", 1, 42)).unwrap_err(),
            Refusal::KindNotHere {
                kind: Kind::Virtual,
                domain: 42
            }
        );
        assert_eq!(
            cars.hear_car(140, announcement("x", 1, 140)).unwrap_err(),
            Refusal::NotWatched(140)
        );
        assert_eq!(
            cars.hear_car(61, announcement("x", 1, 62)).unwrap_err(),
            Refusal::WrongDomain {
                says: 62,
                heard_on: 61
            }
        );
        assert_eq!(
            cars.hear_car(61, announcement("x", 7, 61)).unwrap_err(),
            Refusal::UnknownKind(7)
        );
        assert_eq!(watched_domains().count(), 21);
    }

    #[test]
    fn the_screens_own_car_is_taken_on_a_test_domain() {
        let mut cars = Registry::default();
        assert!(cars.hear_car(140, announcement("t", 1, 140)).is_err());
        let car = cars.hear_own_car(140, announcement("t", 1, 140)).unwrap();
        assert_eq!((car.kind, car.domain), (Kind::Virtual, 140));
        assert!(cars.hear_own_car(117, announcement("car", 0, 117)).is_ok());
        assert_eq!(
            cars.hear_own_car(94, announcement("x", 1, 95)).unwrap_err(),
            Refusal::WrongDomain {
                says: 95,
                heard_on: 94
            }
        );
        // On 42 and 61-80 the rule stays.
        assert!(cars.hear_own_car(62, announcement("orin", 0, 62)).is_err());
    }

    #[test]
    fn two_cars_on_one_domain_clash() {
        let mut cars = Registry::default();
        cars.hear_car(61, announcement("twin-1", 1, 61)).unwrap();
        assert_eq!(cars.car(61).unwrap().clash, None);
        let car = cars.hear_car(61, announcement("mpc-1", 1, 61)).unwrap();
        assert_eq!(car.name, "twin-1");
        assert!(car.clash.as_deref().unwrap().contains("'mpc-1'"));
    }

    #[test]
    fn a_fake_part_outlines_the_car() {
        let mut cars = Registry::default();
        cars.hear_car(61, announcement("twin-1", 1, 61)).unwrap();
        let part = |source| Part {
            slot: "gps".into(),
            part: "real".into(),
            source,
        };
        cars.hear_parts(61, vec![part(SOURCE_REAL)]);
        assert!(!cars.car(61).unwrap().has_fake_part());
        cars.hear_parts(61, vec![part(SOURCE_REAL), part(1)]);
        assert!(cars.car(61).unwrap().has_fake_part());
    }
}
