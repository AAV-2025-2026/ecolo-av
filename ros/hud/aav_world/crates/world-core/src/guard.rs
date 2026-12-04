//! What the world sim may make in each domain (section 6). The ROS side makes every
//! context, node and subscription from a [`Plan`], and only from one, so these rules are
//! the whole of what it can do there:
//!
//! | | the real car (42) | a virtual car (61-80) |
//! |---|---|---|
//! | discovery | SUBNET: over the car's WiFi | LOCALHOST: this computer only |
//! | publishers, service clients | **none** | the other cars' bodies (step 5): `spawn_entity`, `set_entity_state` |
//! | rosout, parameter services | **off** | off |
//! | subscriptions | **best-effort only**: a slow WiFi reader never holds back the car's publishers | best-effort; the latched two reliable; Ravensim's truth |
//!
//! The attached car's lidar and voxels are subscribed only while it is attached (only
//! they cross the WiFi; the rest is poses at 10 Hz).

use std::fmt;

use crate::cars::Kind;

/// Who's who (`aav_interfaces/CarInfo`), latched.
pub const CAR: &str = "/system/car";
/// Each slot's part (`aav_interfaces/Parts`), latched.
pub const PARTS: &str = "/system/parts";
/// The car on the map (`nav_msgs/Odometry`, EKF global).
pub const POSE: &str = "/localization/odom/global";
/// The attached car's lidar (`sensor_msgs/PointCloud2`).
pub const LIDAR: &str = "/sensors/lidar/points";
/// The attached car's voxels (`sensor_msgs/PointCloud2`, base_link).
pub const VOXELS: &str = "/perception/voxels/cubes";
/// A virtual car's real place (`nav_msgs/Odometry`, map): where its body goes in the others.
pub const TRUTH: &str = "/vehicle/sim/truth";
/// Ravensim's service: put another car's body in (`simulation_interfaces/SpawnEntity`).
pub const SPAWN: &str = "/vehicle/sim/spawn_entity";
/// Ravensim's service: move it (`simulation_interfaces/SetEntityState`).
pub const SET_STATE: &str = "/vehicle/sim/set_entity_state";

/// How far discovery reaches: `ROS_AUTOMATIC_DISCOVERY_RANGE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Discovery {
    /// This computer only.
    Localhost,
    /// The network it's on.
    Subnet,
}

impl Discovery {
    /// The value of `ROS_AUTOMATIC_DISCOVERY_RANGE`.
    pub fn env_value(self) -> &'static str {
        match self {
            Discovery::Localhost => "LOCALHOST",
            Discovery::Subnet => "SUBNET",
        }
    }
}

/// A subscription's reliability.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reliability {
    BestEffort,
    Reliable,
}

/// A subscription's durability: latched topics are transient-local.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Durability {
    Volatile,
    TransientLocal,
}

/// One subscription the world sim makes in a domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Subscription {
    pub topic: &'static str,
    pub reliability: Reliability,
    pub durability: Durability,
    /// Only while this car is attached.
    pub attached_only: bool,
}

/// Everything the world sim makes in one domain.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Plan {
    pub domain: u8,
    pub kind: Kind,
    pub discovery: Discovery,
    /// The node logs to `/rosout` (a publisher).
    pub rosout: bool,
    /// The node serves its parameters (six services).
    pub parameter_services: bool,
    /// Topics the world sim publishes here.
    pub publishers: Vec<&'static str>,
    /// Services the world sim calls here (a request is a write).
    pub clients: Vec<&'static str>,
    pub subscriptions: Vec<Subscription>,
}

/// Why a plan was refused.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GuardError {
    /// The world sim watches only 42 and 61-80.
    NotWatched(u8),
    /// A rule for the real car's domain broken: in words.
    WritesIntoRealCar(String),
}

impl fmt::Display for GuardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GuardError::NotWatched(d) => write!(f, "domain {d} isn't watched (42, 61-80)"),
            GuardError::WritesIntoRealCar(why) => write!(f, "the real car's domain: {why}"),
        }
    }
}

/// The plan for a watched domain: 42 is the real car's, 61-80 virtual cars'.
pub fn plan(domain: u8) -> Result<Plan, GuardError> {
    let kind = Kind::of_domain(domain).ok_or(GuardError::NotWatched(domain))?;
    let discovery = match kind {
        Kind::Real => Discovery::Subnet,
        Kind::Virtual => Discovery::Localhost,
    };
    let plan = Plan::for_kind(kind, domain, discovery);
    plan.check()?;
    Ok(plan)
}

impl Plan {
    /// A kind's rules on any domain. [`plan`] is the one to use; this is for tests, which
    /// keep the real car's rules on a test domain on this computer.
    pub fn for_kind(kind: Kind, domain: u8, discovery: Discovery) -> Self {
        // A latched topic. On the real car's domain even these are best-effort: a
        // best-effort reader never gets the message kept from before it joined (measured
        // 3 Dec, Cyclone DDS: the design's DQ5 row), so car_announcer says both again
        // every 2 s.
        let latched_reliability = match kind {
            Kind::Real => Reliability::BestEffort,
            Kind::Virtual => Reliability::Reliable,
        };
        let latched = |topic| Subscription {
            topic,
            reliability: latched_reliability,
            durability: Durability::TransientLocal,
            attached_only: false,
        };
        let stream = |topic, attached_only| Subscription {
            topic,
            reliability: Reliability::BestEffort,
            durability: Durability::Volatile,
            attached_only,
        };
        let mut subscriptions = vec![
            latched(CAR),
            latched(PARTS),
            stream(POSE, false),
            stream(LIDAR, true),
            stream(VOXELS, true),
        ];
        // Only a virtual car is given the others' bodies (step 5): never the real car.
        let clients = match kind {
            Kind::Real => Vec::new(),
            Kind::Virtual => {
                subscriptions.push(stream(TRUTH, false));
                vec![SPAWN, SET_STATE]
            }
        };
        Self {
            domain,
            kind,
            discovery,
            rosout: false,
            parameter_services: false,
            publishers: Vec::new(),
            clients,
            subscriptions,
        }
    }

    /// The subscriptions to hold: those for every car, and the attached car's own.
    pub fn subscriptions(&self, attached: bool) -> impl Iterator<Item = &Subscription> {
        self.subscriptions
            .iter()
            .filter(move |s| attached || !s.attached_only)
    }

    /// The real car's rules: nothing written into its domain, nothing that can hold it back.
    pub fn check(&self) -> Result<(), GuardError> {
        if self.kind != Kind::Real {
            return Ok(());
        }
        let broken = |why: String| Err(GuardError::WritesIntoRealCar(why));
        if let Some(topic) = self.publishers.first() {
            return broken(format!("a publisher on {topic}"));
        }
        if let Some(service) = self.clients.first() {
            return broken(format!("a client of {service}"));
        }
        if self.rosout {
            return broken("/rosout on (a publisher)".to_owned());
        }
        if self.parameter_services {
            return broken("parameter services on".to_owned());
        }
        if let Some(s) = self
            .subscriptions
            .iter()
            .find(|s| s.reliability != Reliability::BestEffort)
        {
            return broken(format!(
                "{} is reliable: it could hold the car back",
                s.topic
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_real_car_context_has_no_publishers_and_only_best_effort_subscriptions() {
        let plan = plan(42).unwrap();
        assert_eq!(plan.kind, Kind::Real);
        assert_eq!(plan.discovery, Discovery::Subnet);
        assert!(plan.publishers.is_empty());
        assert!(
            plan.clients.is_empty(),
            "no other car's body goes into the real car"
        );
        assert!(!plan.rosout, "rosout is a publisher");
        assert!(!plan.parameter_services);
        for attached in [false, true] {
            assert!(plan
                .subscriptions(attached)
                .all(|s| s.reliability == Reliability::BestEffort));
        }
        // On a test domain, the same rules.
        let test = Plan::for_kind(Kind::Real, 140, Discovery::Localhost);
        assert_eq!(test.publishers, plan.publishers);
        assert_eq!(test.subscriptions, plan.subscriptions);
    }

    #[test]
    fn the_guard_refuses_anything_written_into_the_real_car() {
        let ok = plan(42).unwrap();
        let mut publisher = ok.clone();
        publisher.publishers.push("/world/others");
        assert!(publisher.check().is_err());
        let mut rosout = ok.clone();
        rosout.rosout = true;
        assert!(rosout.check().is_err());
        let mut client = ok.clone();
        client.clients.push(SET_STATE);
        assert!(client.check().is_err());
        let mut parameters = ok.clone();
        parameters.parameter_services = true;
        assert!(parameters.check().is_err());
        let mut reliable = ok;
        reliable.subscriptions[2].reliability = Reliability::Reliable;
        assert!(reliable.check().is_err());
    }

    #[test]
    fn virtual_cars_stay_on_this_computer() {
        for domain in 61..=80 {
            let plan = plan(domain).unwrap();
            assert_eq!(plan.kind, Kind::Virtual);
            assert_eq!(plan.discovery, Discovery::Localhost);
        }
        assert_eq!(plan(140), Err(GuardError::NotWatched(140)));
        assert_eq!(plan(0), Err(GuardError::NotWatched(0)));
    }

    #[test]
    fn only_the_attached_car_sends_its_lidar() {
        let plan = plan(61).unwrap();
        let topics =
            |attached| -> Vec<_> { plan.subscriptions(attached).map(|s| s.topic).collect() };
        assert_eq!(topics(false), vec![CAR, PARTS, POSE, TRUTH]);
        assert_eq!(topics(true), vec![CAR, PARTS, POSE, LIDAR, VOXELS, TRUTH]);
        assert_eq!(plan.clients, vec![SPAWN, SET_STATE]);
    }
}
