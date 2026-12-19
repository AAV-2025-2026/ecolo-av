//! Our own simulator's core: Gazebo's job, in Rust, with no ROS and no Bevy.
//!
//! | Module | Holds |
//! |---|---|
//! | [`world`] | the worlds Gazebo reads (`*.sdf`, `model://`, OBJ meshes), as triangles |
//! | [`scene`] | what a ray can hit: a bounding volume tree, and objects placed while running |
//! | [`car`] | the car: the [`car::CarModel`] trait, Gazebo's twist follower, the actuator model |
//! | `shared_car` (feature `shared`) | `SharedCar`: the shared car-model crate behind the [`car::CarModel`] trait |
//! | [`lidar`] | the roof lidar and the radar stand-in, by ray casting, packed as Gazebo's |
//! | [`contact`] | what a vehicle touches: walls stop it, people are hits, cones slide (our own simple physics) |
//! | [`ground`] | the ground under each wheel: slopes tilt the car, a kerb too high stops it |
//! | [`jacks`] | the car on stands: which wheels spin, what the odometry reads, when it may come down |
//! | [`geo`] | the datum, and world positions as latitude and longitude |
//! | [`sim`] | the loop: step the car, and which stream speaks when; the camera plug-in |
//! | [`lockstep`] | the cameras' gate: the simulated time waits for a slow picture (software rendering) |
//! | [`vehicle`] | the vehicle a Ravensim moves, by the car file's `physics:`: our car (the car model), a two-wheeled robot |
//! | [`diff_drive`] | a two-wheeled robot: a twist, within its limits, as a unicycle |
//! | [`urdf`] | a robot's URDF: its body, wheels and Gazebo sensors, with their noise |
//! | [`noise`] | seeded noise, so the same seed gives the same sensor streams; random walks and Gauss-Markov biases |
//! | [`sensors`] | sensor components (`sensor_noise:=plain\|measured`): the IMU's and the GPS's measured noise, rate, mount error and seed (the GPS's sky rays find the world's buildings) |
//! | [`node`] | the `simulator` node's decisions without ROS: parameter checks, its services' answers, stamps, its pace |
//! | [`lifeline`] | ending with the parent: a stop that hangs, or a launch that died, still ends the process |
//! | [`math`] | vectors, rotations, poses |
//!
//! Units: m, m/s, rad, s. Frames: REP-103 and REP-105, the world = the map (x east, y
//! north), `base_link` on the ground under the rear axle.
// The Rust API Guidelines, kept (TODO 176): every public item documented, its errors
// too, and a pure function's value never dropped.
#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

pub mod car;
pub mod contact;
pub mod diff_drive;
pub mod drone;
pub mod geo;
pub mod ground;
pub mod jacks;
pub mod lidar;
pub mod lifeline;
pub mod lockstep;
pub mod math;
pub mod node;
pub mod noise;
pub mod scene;
pub mod sensors;
#[cfg(feature = "shared")]
pub mod shared_car;
pub mod sim;
pub mod springs;
pub mod urdf;
pub mod vehicle;
pub mod world;
