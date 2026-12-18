//! Ravensim's Rapier physics (RavenBody step 8; the physics design's step 5,
//! `docs/designs/2026-12-06_physics-and-sensor-parts.md`): bodies the vehicle pushes.
//! Behind `rapier:=true` (`physics:=true` in the launch), **off by default**.
//!
//! ```text
//!  each 1 ms step:  the car model moves the vehicle (as without physics)
//!                   └─▶ the carrier (a kinematic box, the vehicle's body) goes where it went
//!                       └─▶ Rapier steps: a cone in its way is pushed, slides, falls
//!                           └─▶ Ravensim puts each pushed body back in the scene (50 Hz)
//! ```
//!
//! | Thing | Moved by |
//! |---|---|
//! | the vehicle (x, y, yaw) | the car model, as always: physics never changes how it drives |
//! | the carrier | follows the vehicle: Rapier's kinematic, position-based body, so contacts are pushes |
//! | pushable bodies (`<static>false</static>` with a mass, the cone: 1 kg) | Rapier, dynamic |
//! | the ground | a flat floor at z = 0 |
//!
//! Gravity is `World::gravity` (9.81), the same number the IMU feels. Not yet (the design's
//! later parts): the chassis' ride on springs, the world's walls as colliders, people as
//! kinematic bodies, contact events out of the node. Units: m, kg, s; REP-103 axes.

use rapier3d_f64::prelude::*;
use sim_core::math::{Pose as SimPose, Rot3 as SimRot, Vec3 as SimVec};
use sim_core::sim::{Body, PhysicsPlugin};

/// The floor's half thickness, m (a thin box whose top is z = 0).
const FLOOR_HALF: f64 = 0.5;
/// The floor's half size, m: 5 km across, the campus with room.
const FLOOR_SIZE: f64 = 2500.0;

/// Rapier's world beside a Ravensim.
pub struct Rapier {
    world: PhysicsWorld,
    carrier: RigidBodyHandle,
    /// Each pushable body's name, handle, and its box's centre above its origin.
    pushed: Vec<(String, RigidBodyHandle, SimVec)>,
}

fn vector(v: SimVec) -> Vector {
    Vector::new(v.x, v.y, v.z)
}

fn rotation(r: &SimRot) -> Rotation {
    let [x, y, z, w] = r.quaternion();
    Rotation::from_xyzw(x, y, z, w).normalize()
}

fn pose(p: &SimPose) -> Pose {
    Pose::from_parts(vector(p.position), rotation(&p.rotation))
}

fn sim_pose(p: &Pose) -> SimPose {
    // The quaternion into roll, pitch, yaw (ZYX), as sim-core's Rot3 is built.
    let q = p.rotation;
    let roll = (2.0 * (q.w * q.x + q.y * q.z)).atan2(1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    let pitch = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    SimPose::new(
        SimVec::new(p.translation.x, p.translation.y, p.translation.z),
        SimRot::from_rpy(roll, pitch, yaw),
    )
}

impl Rapier {
    /// A world under `gravity` (m/s², down) with a floor, and the vehicle's `body` as the
    /// carrier, standing at the origin.
    #[must_use]
    pub fn new(gravity: f64, body: Body) -> Self {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::new(0.0, 0.0, -gravity);
        world.colliders.insert(
            ColliderBuilder::cuboid(FLOOR_SIZE, FLOOR_SIZE, FLOOR_HALF)
                .translation(Vector::new(0.0, 0.0, -FLOOR_HALF))
                .friction(0.7)
                .build(),
        );
        let carrier = world
            .bodies
            .insert(RigidBodyBuilder::kinematic_position_based().build());
        // The body's box from base_link: rear_overhang behind it, on the ground.
        let centre = Vector::new(
            body.length / 2.0 - body.rear_overhang,
            0.0,
            body.height / 2.0,
        );
        let shape = ColliderBuilder::cuboid(body.length / 2.0, body.width / 2.0, body.height / 2.0)
            .translation(centre)
            .friction(0.5)
            .build();
        world
            .colliders
            .insert_with_parent(shape, carrier, &mut world.bodies);
        Self {
            world,
            carrier,
            pushed: Vec::new(),
        }
    }

    /// Where a pushed body's origin is now, if there is one of that name.
    #[must_use]
    pub fn pose_of(&self, name: &str) -> Option<SimPose> {
        let (_, handle, centre) = self.pushed.iter().find(|(n, _, _)| n == name)?;
        let body = self.world.bodies.get(*handle)?;
        Some(origin_of(body.position(), *centre))
    }
}

/// The origin of a body whose box centre is at `at`, `centre` above (in its own frame).
fn origin_of(at: &Pose, centre: SimVec) -> SimPose {
    let p = sim_pose(at);
    let offset = p.rotation.apply(centre);
    SimPose::new(p.position - offset, p.rotation)
}

impl PhysicsPlugin for Rapier {
    fn add_pushable(&mut self, name: &str, size: SimVec, centre: SimVec, at: &SimPose, mass: f64) {
        self.remove(name);
        let offset = at.rotation.apply(centre);
        let placed = SimPose::new(at.position + offset, at.rotation);
        let handle = self.world.bodies.insert(
            RigidBodyBuilder::dynamic()
                .pose(pose(&placed))
                .ccd_enabled(true)
                .build(),
        );
        let half = |v: f64| (v / 2.0).max(0.01);
        let shape = ColliderBuilder::cuboid(half(size.x), half(size.y), half(size.z))
            .mass(mass.max(0.01))
            .friction(0.6)
            .build();
        self.world
            .colliders
            .insert_with_parent(shape, handle, &mut self.world.bodies);
        self.pushed.push((name.to_string(), handle, centre));
    }

    fn remove(&mut self, name: &str) -> bool {
        let Some(i) = self.pushed.iter().position(|(n, _, _)| n == name) else {
            return false;
        };
        let (_, handle, _) = self.pushed.remove(i);
        self.world.remove_body_with_colliders(handle, true);
        true
    }

    fn step(&mut self, carrier: &SimPose, dt: f64) -> Vec<(String, SimPose)> {
        if let Some(body) = self.world.bodies.get_mut(self.carrier) {
            body.set_next_kinematic_position(pose(carrier));
        }
        self.world.integration_parameters.dt = dt;
        self.world.step();
        self.pushed
            .iter()
            .filter_map(|(name, handle, centre)| {
                let body = self.world.bodies.get(*handle)?;
                Some((name.clone(), origin_of(body.position(), *centre)))
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::world::GRAVITY;

    const CAR: Body = Body {
        length: 2.0,
        width: 1.0,
        rear_overhang: 0.2,
        height: 1.5,
    };
    const CONE: SimVec = SimVec {
        x: 0.3,
        y: 0.3,
        z: 0.7,
    };
    const CONE_CENTRE: SimVec = SimVec {
        x: 0.0,
        y: 0.0,
        z: 0.35,
    };

    fn at(x: f64, y: f64, z: f64) -> SimPose {
        SimPose::new(SimVec::new(x, y, z), SimRot::IDENTITY)
    }

    #[test]
    fn a_free_box_falls_at_g() {
        let mut r = Rapier::new(GRAVITY, CAR);
        r.add_pushable("box", CONE, CONE_CENTRE, &at(50.0, 0.0, 20.0), 1.0);
        let far = at(-50.0, 0.0, 0.0);
        let dt = 0.001;
        for _ in 0..1000 {
            r.step(&far, dt);
        }
        let z = r.pose_of("box").map(|p| p.position.z).unwrap_or(f64::NAN);
        // Under 1 s from 20 m: z = 20 - g/2 (Rapier's integrator: within 1 cm).
        assert!((z - (20.0 - GRAVITY / 2.0)).abs() < 0.02, "fell to {z}");
    }

    #[test]
    fn a_cone_stands_still_on_the_floor() {
        let mut r = Rapier::new(GRAVITY, CAR);
        r.add_pushable("cone", CONE, CONE_CENTRE, &at(5.0, 0.0, 0.0), 1.0);
        for _ in 0..2000 {
            r.step(&at(-20.0, 0.0, 0.0), 0.001);
        }
        let p = r.pose_of("cone").map_or(SimVec::default(), |p| p.position);
        assert!(p.z.abs() < 0.02 && (p.x - 5.0).abs() < 0.01, "{p:?}");
    }

    #[test]
    fn the_carrier_pushes_a_cone_out_of_its_way() {
        let mut r = Rapier::new(GRAVITY, CAR);
        r.add_pushable("cone", CONE, CONE_CENTRE, &at(4.0, 0.0, 0.0), 1.0);
        // The car's front is 1.8 m ahead of base_link: it reaches the cone at x = 2.05.
        let dt = 0.001;
        let mut x = 0.0;
        for _ in 0..3000 {
            x += 2.0 * dt;
            r.step(&at(x, 0.0, 0.0), dt);
        }
        let cone = r.pose_of("cone").map_or(SimVec::default(), |p| p.position);
        assert!(cone.x > 6.0, "pushed only to {cone:?}, the car at {x}");
        assert!(r.remove("cone") && !r.remove("cone"), "gone once removed");
    }

    #[test]
    fn the_same_run_twice_is_the_same() {
        let run = || {
            let mut r = Rapier::new(GRAVITY, CAR);
            r.add_pushable("a", CONE, CONE_CENTRE, &at(3.0, 0.2, 0.0), 1.0);
            r.add_pushable("b", CONE, CONE_CENTRE, &at(3.5, -0.3, 0.0), 1.0);
            let mut x = 0.0;
            for _ in 0..2000 {
                x += 2.5 * 0.001;
                r.step(&at(x, 0.0, 0.0), 0.001);
            }
            (r.pose_of("a"), r.pose_of("b"))
        };
        assert_eq!(run(), run());
    }
}
