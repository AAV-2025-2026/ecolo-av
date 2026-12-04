//! A car's slots, from its car file (`config/cars/*.yaml`, `slots:`), and how to start
//! one slot's part alone.
//!
//! `aav_description`'s `car_file.py` checks a car file before the launch starts anything;
//! this reads the same file again for the parts keeper, with the checks a keeper needs
//! (each slot's part allowed, a launch file to start it).
//!
//! | Key | Means |
//! |---|---|
//! | `part` | the part in the slot at the start |
//! | `allowed` | the parts it may take |
//! | `switch` | the launch switch its part's launch file reads (`gps_part`) |
//! | `values` | a part's switch value, where it isn't the part's own name |
//! | `launch` | `<package>/<file>.launch.py`: the part's nodes alone |
//! | `topics` | what the part publishes (full names) |
//! | `ready_topic` | its first message here says the part runs; none: its first publisher does |

use std::collections::BTreeMap;
use std::fmt;

use serde_yaml_ng::Value;

use crate::car::CarError;

/// The part that runs nothing: no process to start, nothing to wait for.
pub const OFF: &str = "off";

/// The topics of a sensor slot start here: its part says where its data comes from on
/// `/system/source`, and a new one must say so before its slot is LIVE.
pub const SENSOR_AREA: &str = "/sensors/";

/// One slot of a car file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Slot {
    pub name: String,
    pub part: String,
    pub allowed: Vec<String>,
    pub switch: String,
    pub values: BTreeMap<String, String>,
    /// `(package, file)`, from `launch: <package>/<file>.launch.py`; None on a real car's
    /// slot that names none.
    pub launch: Option<(String, String)>,
    pub topics: Vec<String>,
    pub ready_topic: Option<String>,
}

impl Slot {
    /// Whether `part` is one this slot may take.
    pub fn allows(&self, part: &str) -> bool {
        self.allowed.iter().any(|p| p == part)
    }

    /// The switch's value for `part`: `values:`'s, else the part's own name.
    pub fn value<'a>(&'a self, part: &'a str) -> &'a str {
        self.values.get(part).map_or(part, String::as_str)
    }

    /// The part whose switch value is `value`, if any.
    pub fn part_for_value(&self, value: &str) -> Option<&str> {
        self.allowed
            .iter()
            .map(String::as_str)
            .find(|p| self.value(p) == value)
    }

    /// Whether this slot is a sensor's: its topics are under `/sensors/`.
    pub fn is_sensor(&self) -> bool {
        self.topics.iter().any(|t| t.starts_with(SENSOR_AREA))
    }

    /// What a new `part` must do before the slot is LIVE.
    pub fn needs(&self, part: &str) -> Needs {
        if part == OFF {
            return Needs::NOTHING;
        }
        Needs {
            announcement: self.is_sensor(),
            ready: match &self.ready_topic {
                Some(topic) => Ready::Message(topic.clone()),
                None => Ready::Publisher,
            },
        }
    }

    /// The arguments to `ros2` that start `part` alone: `launch <package> <file>`, then
    /// `given` (the launch's own arguments for this slot) with the switch set for `part`.
    /// An empty value is left out: `ros2 launch` refuses `name:=`, and the part's launch
    /// file then takes its own default (empty for each such argument: aav_bringup's
    /// test_car_file_launch.py checks). None when the slot names no launch file.
    pub fn command(&self, part: &str, given: &[(String, String)]) -> Option<Vec<String>> {
        let (package, file) = self.launch.as_ref()?;
        let mut out = vec!["launch".to_owned(), package.clone(), file.clone()];
        out.extend(
            given
                .iter()
                .filter(|(name, value)| *name != self.switch && !value.is_empty())
                .map(|(name, value)| format!("{name}:={value}")),
        );
        out.push(format!("{}:={}", self.switch, self.value(part)));
        Some(out)
    }
}

/// What tells the keeper a new part runs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Needs {
    /// Its announcement on `/system/source` (a sensor's part).
    pub announcement: bool,
    pub ready: Ready,
}

impl Needs {
    /// `off`: nothing to wait for.
    pub const NOTHING: Needs = Needs {
        announcement: false,
        ready: Ready::Now,
    };
}

/// The sign that a new part sends.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Ready {
    /// Its first message on this topic.
    Message(String),
    /// A node publishing one of the slot's topics (a follower sends only while it follows).
    Publisher,
    /// At once (`off`).
    Now,
}

impl fmt::Display for Slot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {}", self.name, self.part)
    }
}

/// Reads the slots of a car file's text, in the file's order. A file with no `slots:` has
/// none.
pub fn slots_from_yaml(text: &str) -> Result<Vec<Slot>, CarError> {
    let doc: Value = serde_yaml_ng::from_str(text).map_err(|e| CarError::Yaml(e.to_string()))?;
    let map = doc.as_mapping().ok_or(CarError::NotAMap)?;
    let Some(slots) = map.get("slots") else {
        return Ok(Vec::new());
    };
    let slots = slots
        .as_mapping()
        .ok_or_else(|| CarError::Slot("slots is not a map of slot names".into()))?;
    slots
        .iter()
        .map(|(name, spec)| {
            let name = name
                .as_str()
                .ok_or_else(|| CarError::Slot("a slot's name is not text".into()))?;
            slot(name, spec)
        })
        .collect()
}

fn text(value: &Value) -> Option<String> {
    match value {
        Value::String(s) => Some(s.trim().to_owned()),
        Value::Bool(b) => Some(b.to_string()),
        Value::Number(n) => Some(n.to_string()),
        _ => None,
    }
    .filter(|s| !s.is_empty())
}

fn slot(name: &str, spec: &Value) -> Result<Slot, CarError> {
    let bad = |why: &str| CarError::Slot(format!("slot {name}: {why}"));
    let spec = spec.as_mapping().ok_or_else(|| bad("not a map"))?;
    let field = |key: &str| spec.get(key).and_then(text);
    let list = |key: &str| -> Result<Vec<String>, CarError> {
        spec.get(key)
            .and_then(Value::as_sequence)
            .map(|items| items.iter().filter_map(text).collect::<Vec<_>>())
            .filter(|items| !items.is_empty())
            .ok_or_else(|| bad(&format!("no {key}")))
    };
    let part = field("part").ok_or_else(|| bad("no part"))?;
    let allowed = list("allowed")?;
    if !allowed.contains(&part) {
        return Err(bad(&format!(
            "part '{part}' is not one of {}",
            allowed.join(", ")
        )));
    }
    let switch = field("switch").ok_or_else(|| bad("no switch"))?;
    let values = spec
        .get("values")
        .and_then(Value::as_mapping)
        .map(|m| {
            m.iter()
                .filter_map(|(k, v)| Some((text(k)?, text(v)?)))
                .collect()
        })
        .unwrap_or_default();
    let launch = match field("launch") {
        None => None,
        Some(path) => Some(
            path.split_once('/')
                .filter(|(p, f)| !p.is_empty() && f.ends_with(".launch.py"))
                .map(|(p, f)| (p.to_owned(), f.to_owned()))
                .ok_or_else(|| {
                    bad(&format!(
                        "launch '{path}' is not <package>/<file>.launch.py"
                    ))
                })?,
        ),
    };
    let topics = list("topics")?;
    let ready_topic = field("ready_topic");
    Ok(Slot {
        name: name.to_owned(),
        part,
        allowed,
        switch,
        values,
        launch,
        topics,
        ready_topic,
    })
}

/// The launch's own arguments for each slot it left to the keeper, from the keeper's
/// `arguments` parameter: one entry per argument, `"<slot> <name>:=<value>"`.
pub fn slot_arguments(
    entries: &[String],
) -> Result<BTreeMap<String, Vec<(String, String)>>, CarError> {
    let mut out: BTreeMap<String, Vec<(String, String)>> = BTreeMap::new();
    for entry in entries.iter().map(|e| e.trim()).filter(|e| !e.is_empty()) {
        let parsed = entry.split_once(' ').and_then(|(slot, rest)| {
            let (name, value) = rest.trim_start().split_once(":=")?;
            Some((slot, name.trim(), value))
        });
        match parsed {
            Some((slot, name, value)) if !name.is_empty() => out
                .entry(slot.to_owned())
                .or_default()
                .push((name.to_owned(), value.to_owned())),
            _ => {
                return Err(CarError::Slot(format!(
                    "argument '{entry}' is not '<slot> <name>:=<value>'"
                )))
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) const VIRTUAL: &str =
        include_str!("../../../../aav_description/config/cars/virtual.yaml");
    const REAL: &str = include_str!("../../../../aav_description/config/cars/real.yaml");

    #[test]
    fn the_default_virtual_car_file_reads() {
        let slots = slots_from_yaml(VIRTUAL).expect("reads");
        let names: Vec<&str> = slots.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["follower", "gps", "localization"]);
        let gps = &slots[1];
        assert_eq!(gps.part, "real");
        assert_eq!(gps.allowed, ["real", "world", "off"]);
        assert_eq!(
            gps.launch,
            Some(("aav_sim_models".into(), "part_gps.launch.py".into()))
        );
        assert!(gps.is_sensor() && !slots[0].is_sensor());
        assert_eq!(slots[2].value("gps_ekf"), "false");
        assert_eq!(slots[2].part_for_value("false"), Some("gps_ekf"));
        assert_eq!(slots[2].part_for_value("true"), None);
    }

    #[test]
    fn the_real_car_file_reads_too() {
        let slots = slots_from_yaml(REAL).expect("reads");
        assert_eq!(slots.len(), 5);
        assert!(slots.iter().any(|s| s.name == "imu" && s.launch.is_none()));
    }

    #[test]
    fn a_sensor_waits_for_its_announcement_and_a_follower_for_its_publisher() {
        let slots = slots_from_yaml(VIRTUAL).expect("reads");
        assert_eq!(
            slots[1].needs("world"),
            Needs {
                announcement: true,
                ready: Ready::Message("/sensors/gps/fix".into())
            }
        );
        assert_eq!(slots[1].needs(OFF), Needs::NOTHING);
        assert_eq!(
            slots[0].needs("mpc_lag_rs"),
            Needs {
                announcement: false,
                ready: Ready::Publisher
            }
        );
    }

    #[test]
    fn the_command_starts_the_part_with_the_launchs_own_arguments() {
        let slots = slots_from_yaml(VIRTUAL).expect("reads");
        let given = vec![
            ("gps_part".to_owned(), "real".to_owned()),
            ("use_sim_time".to_owned(), "true".to_owned()),
            ("lane_map".to_owned(), String::new()),
        ];
        assert_eq!(
            slots[1].command("world", &given),
            Some(
                [
                    "launch",
                    "aav_sim_models",
                    "part_gps.launch.py",
                    "use_sim_time:=true",
                    "gps_part:=world"
                ]
                .map(str::to_owned)
                .to_vec()
            )
        );
        let real = slots_from_yaml(REAL).expect("reads");
        assert_eq!(
            real[2].command("real", &[]),
            None,
            "the real imu names no launch"
        );
    }

    #[test]
    fn a_bad_slot_is_refused() {
        let cases = [
            "slots: [a]\n",
            "slots:\n  gps: {part: x, allowed: [real], switch: s, topics: [/t]}\n",
            "slots:\n  gps: {part: real, allowed: [real], topics: [/t]}\n",
            "slots:\n  gps: {part: real, allowed: [real], switch: s}\n",
            "slots:\n  gps: {part: real, allowed: [real], switch: s, topics: [/t], launch: x}\n",
        ];
        for text in cases {
            assert!(
                matches!(slots_from_yaml(text), Err(CarError::Slot(_))),
                "{text}"
            );
        }
        assert_eq!(slots_from_yaml("name: a\n"), Ok(Vec::new()));
    }

    #[test]
    fn the_launchs_arguments_per_slot() {
        let entries = [
            "gps use_sim_time:=true",
            "follower lane_map:=",
            "follower tracker:=mppi_lag",
            "  ",
        ]
        .map(str::to_owned);
        let args = slot_arguments(&entries).expect("reads");
        assert_eq!(args["gps"], [("use_sim_time".into(), "true".into())]);
        assert_eq!(args["follower"].len(), 2);
        assert_eq!(args["follower"][0], ("lane_map".into(), String::new()));
        assert!(slot_arguments(&["gps".to_owned()]).is_err());
        assert!(slot_arguments(&["gps x".to_owned()]).is_err());
    }
}
