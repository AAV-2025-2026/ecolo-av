//! Who a car is: its name, colour and kind, from its car file (`config/cars/*.yaml`).
//!
//! The same reading as `aav_description`'s `cars.py`, which the launch files use to check
//! the domain before anything starts.

use std::fmt;

use serde_json::Value;
use thiserror::Error;

/// A real car or a virtual one: `CarInfo.msg`'s `kind`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The real car, only on ROS domain 42.
    Real,
    /// A virtual car on a laptop, fed by its own Ravensim, only on 61-80.
    Virtual,
}

impl Kind {
    /// `CarInfo.REAL_CAR` (0) or `CarInfo.VIRTUAL_CAR` (1).
    pub fn code(self) -> u8 {
        match self {
            Kind::Real => 0,
            Kind::Virtual => 1,
        }
    }

    fn parse(word: &str) -> Option<Self> {
        match word {
            "real" => Some(Kind::Real),
            "virtual" => Some(Kind::Virtual),
            _ => None,
        }
    }
}

impl fmt::Display for Kind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Kind::Real => "real",
            Kind::Virtual => "virtual",
        })
    }
}

/// What is wrong with a car file, or with the domain.
#[derive(Debug, Error, PartialEq, Eq)]
pub enum CarError {
    #[error("not YAML: {0}")]
    Yaml(String),
    #[error("not a car file (a YAML map with name, colour and kind)")]
    NotAMap,
    #[error("no {0}")]
    Missing(&'static str),
    #[error("colour '{0}' is not #rrggbb")]
    Colour(String),
    #[error("kind '{0}': pick real or virtual")]
    Kind(String),
    #[error("ROS_DOMAIN_ID={0}: not a domain (0-232)")]
    Domain(String),
    #[error("{0}")]
    Slot(String),
}

/// Who a car is, as `/system/car` says it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Car {
    pub name: String,
    pub colour: String,
    pub kind: Kind,
}

impl Car {
    /// Reads who the car is from a car file's text. Other keys (its slots) are left for
    /// later steps.
    ///
    /// # Errors
    ///
    /// A [`CarError`] when the text is not YAML or not a map, or `name`, `colour` or `kind` is
    /// missing or not one we know.
    pub fn from_yaml(text: &str) -> Result<Self, CarError> {
        let doc: Value = serde_saphyr::from_str(text).map_err(|e| CarError::Yaml(e.to_string()))?;
        let map = doc.as_object().ok_or(CarError::NotAMap)?;
        let field = |key: &'static str| {
            map.get(key)
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .ok_or(CarError::Missing(key))
        };
        let name = field("name")?;
        let colour = field("colour")?;
        let kind = field("kind")?;
        if !is_colour(&colour) {
            return Err(CarError::Colour(colour));
        }
        let kind = Kind::parse(&kind).ok_or(CarError::Kind(kind))?;
        Ok(Car { name, colour, kind })
    }

    /// The error to log when another car announces itself on this car's domain: two cars
    /// started at the same moment both passed the launch's check. None for this car's own
    /// announcement.
    pub fn clash(&self, domain: u8, other: &str) -> Option<String> {
        (other != self.name).then(|| {
            format!(
                "domain {domain} has two cars: '{}' (this one) and '{other}'; stop one",
                self.name
            )
        })
    }
}

fn is_colour(text: &str) -> bool {
    text.len() == 7 && text.starts_with('#') && text.chars().skip(1).all(|c| c.is_ascii_hexdigit())
}

/// The domain from `ROS_DOMAIN_ID`'s value: ROS's default, 0, when unset or empty.
///
/// # Errors
///
/// [`CarError::Domain`] when the value is not a number from 0 to 232.
pub fn domain_from_env(value: Option<&str>) -> Result<u8, CarError> {
    match value.map(str::trim) {
        None | Some("") => Ok(0),
        Some(text) => text
            .parse::<u8>()
            .ok()
            .filter(|d| *d <= 232)
            .ok_or_else(|| CarError::Domain(text.to_owned())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const VIRTUAL: &str = "name: mppi-1\ncolour: '#3cb44b'\nkind: virtual\nslots:\n  \
                           follower: {part: mppi}\n";

    #[test]
    fn car_info_from_a_car_file() {
        let car = Car::from_yaml(VIRTUAL).expect("a good car file");
        assert_eq!(car.name, "mppi-1");
        assert_eq!(car.colour, "#3cb44b");
        assert_eq!(car.kind, Kind::Virtual);
        assert_eq!(car.kind.code(), 1);
        let real = Car::from_yaml("name: orin\ncolour: '#e6194b'\nkind: real\n");
        assert_eq!(real.map(|c| c.kind.code()), Ok(0));
    }

    #[test]
    fn a_car_file_missing_who_it_is_is_refused() {
        let cases = [
            ("colour: '#3cb44b'\nkind: real\n", CarError::Missing("name")),
            ("name: a\nkind: real\n", CarError::Missing("colour")),
            ("name: a\ncolour: '#3cb44b'\n", CarError::Missing("kind")),
            (
                "name: a\ncolour: green\nkind: real\n",
                CarError::Colour("green".into()),
            ),
            (
                "name: a\ncolour: '#3cb44b'\nkind: boat\n",
                CarError::Kind("boat".into()),
            ),
            ("- a list\n", CarError::NotAMap),
        ];
        for (text, why) in cases {
            assert_eq!(Car::from_yaml(text), Err(why), "{text}");
        }
        assert!(matches!(Car::from_yaml(":\n- ["), Err(CarError::Yaml(_))));
    }

    #[test]
    fn the_domain_comes_from_the_environment() {
        assert_eq!(domain_from_env(None), Ok(0));
        assert_eq!(domain_from_env(Some(" 61 ")), Ok(61));
        assert_eq!(
            domain_from_env(Some("233")),
            Err(CarError::Domain("233".into()))
        );
        assert_eq!(
            domain_from_env(Some("x")),
            Err(CarError::Domain("x".into()))
        );
    }

    #[test]
    fn only_another_cars_name_is_a_clash() {
        let car = Car::from_yaml(VIRTUAL).expect("a good car file");
        assert_eq!(car.clash(61, "mppi-1"), None);
        assert_eq!(
            car.clash(61, "mpc-1").as_deref(),
            Some("domain 61 has two cars: 'mppi-1' (this one) and 'mpc-1'; stop one")
        );
    }
}
