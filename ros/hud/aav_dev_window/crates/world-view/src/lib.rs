//! The developer window's world, as a library (the digital twin, step 4): the 3D scene
//! ([`scene3d`]), the panels ([`panels`]), the chunks ([`chunks`]) and the feed ([`feed`]),
//! with the logic they draw from. The developer window (`dev_window`) and the world sim
//! (`aav_world`) both draw with it.
//!
//! Only `scene3d` and `panels` use Bevy and egui; the other modules are logic with their
//! own tests (`cargo test -p world-view`).

pub mod car_frames;
pub mod chunks;
pub mod diagnostics;
pub mod events;
pub mod feed;
pub mod lanes;
pub mod map_nav;
pub mod pages;
pub mod panels;
pub mod plots;
pub mod pretend;
pub mod radar;
pub mod scene;
pub mod scene3d;
