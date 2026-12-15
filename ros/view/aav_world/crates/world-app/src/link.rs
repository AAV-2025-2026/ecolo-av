//! What the world sim hears from the domains, with no ROS: [`News`], and [`Watch`], which
//! the ROS side (`ros.rs`) and pretend data (`pretend.rs`) both are.

use std::{sync::OnceLock, time::Instant};

use world_core::{
    cars::{Announcement, Part},
    pose::Heard,
    world::Seen,
};
use world_view::feed::Update;

/// One thing heard on one domain.
#[derive(Debug)]
pub enum News {
    /// `/system/car`.
    Car(Announcement),
    /// `/system/parts`.
    Parts(Vec<Part>),
    /// `/localization/odom/global`: the car on the map.
    Pose(Heard),
    /// `/world/peers` (the world domain): a peer, its kind, slow, leaving.
    Peer {
        peer: String,
        kind: u8,
        slow: bool,
        leaving: bool,
    },
    /// `/world/bodies` (the world domain): one peer's bodies.
    Bodies { peer: String, bodies: Vec<Seen> },
    /// The attached car's news for the scene (its voxels).
    View(Update),
    /// The attached car's lidar, on the map, metres.
    Lidar(Vec<[f32; 3]>),
    /// A line for the console.
    Note(String),
}

/// Where the news comes from: every watched domain.
pub trait Watch: Send + Sync {
    /// A short label: "ROS, WATCH ONLY" or "PRETEND".
    fn label(&self) -> &'static str;

    /// Everything heard since the last call, with its domain. Never blocks.
    fn drain(&mut self) -> Vec<(u8, News)>;

    /// Attaches to one car's domain (its lidar and voxels start), or to none.
    ///
    /// # Errors
    ///
    /// Why, in words, when the domain cannot be attached.
    fn attach(&mut self, domain: Option<u8>) -> Result<(), String>;
}

/// Seconds since the program started: the one clock poses arrive by.
pub fn clock() -> f64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_secs_f64()
}
