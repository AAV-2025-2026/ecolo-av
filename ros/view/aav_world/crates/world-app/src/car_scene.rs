//! One car scene for every car the world sim draws (the digital twin, step 5), written with
//! Bevy 0.20's `bsn!` (bevy_scene): the body, four wheels, the seat, the sensor mast and a
//! name tag, from `vehicle.yaml`'s numbers (world-view `car_shape`). Each car overrides its
//! colour and its name; everything else is the one scene.
//!
//! The world stays in ROS's axes (z up, x forward), as the rest of the world sim draws it;
//! the scene's root is the car's `base_link`, on the ground under the rear axle.

use bevy::prelude::*;
use world_view::feed::CarShape;

/// A car's body in the scene: the root of its car scene, on its domain.
#[derive(Component, Default, Clone)]
pub struct CarBody {
    pub domain: u8,
}

/// Where a car's name is drawn (egui draws the words at this entity's place).
#[derive(Component, Default, Clone)]
pub struct NameTag(pub String);

/// The meshes and the shared materials every car scene uses: made once.
#[derive(Resource, Clone)]
pub struct CarLook {
    pub shape: CarShape,
    chassis: Handle<Mesh>,
    seat: Handle<Mesh>,
    wheel: Handle<Mesh>,
    mast: Handle<Mesh>,
    lidar: Handle<Mesh>,
    tyre: Handle<StandardMaterial>,
    metal: Handle<StandardMaterial>,
}

/// Unlit, as the rest of the scene: the colours read the same from every side.
fn flat(colour: Color) -> StandardMaterial {
    StandardMaterial {
        base_color: colour,
        unlit: true,
        ..default()
    }
}

/// How high the chassis starts: the measured ground clearance (vehicle.yaml's comment).
const CLEARANCE: f32 = 0.22;
/// The chassis' own height, m: the rest of the body height is the seat and the mast.
const CHASSIS: f32 = 0.4;

impl CarLook {
    /// The meshes from the car's measurements.
    pub fn new(
        shape: CarShape,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
    ) -> Self {
        let radius = shape.wheel_diameter / 2.0;
        Self {
            shape,
            chassis: meshes.add(Cuboid::new(shape.length, shape.width, CHASSIS)),
            seat: meshes.add(Cuboid::new(0.9, shape.width * 0.9, 0.6)),
            // Bevy's cylinder stands along y: the wheels' axle is y (left) already.
            wheel: meshes.add(Cylinder::new(radius, shape.wheel_width)),
            mast: meshes.add(Cylinder::new(0.03, 1.0)),
            lidar: meshes.add(Cylinder::new(0.06, 0.08)),
            tyre: materials.add(flat(Color::srgb(0.06, 0.06, 0.06))),
            metal: materials.add(flat(Color::srgb(0.6, 0.6, 0.62))),
        }
    }
}

/// One part of the car: a mesh, a material and its place on the car.
fn part(mesh: Handle<Mesh>, paint: Handle<StandardMaterial>, at: Transform) -> impl Scene {
    bsn! { Mesh3d({mesh}) Paint({paint}) at }
}

/// The car's materials: all standard ones.
type Paint = MeshMaterial3d<StandardMaterial>;

/// The car scene: `paint` and `name` are each car's own; the rest is the one car.
pub fn car(look: &CarLook, domain: u8, name: &str, paint: Handle<StandardMaterial>) -> impl Scene {
    let s = look.shape;
    let radius = s.wheel_diameter / 2.0;
    let middle = s.length / 2.0 - s.rear_overhang;
    let chassis = Transform::from_xyz(middle, 0.0, CLEARANCE + CHASSIS / 2.0);
    let seat = Transform::from_xyz(0.45, 0.0, CLEARANCE + CHASSIS + 0.3);
    let wheel = |x: f32, side: f32| Transform::from_xyz(x, side * s.track / 2.0, radius);
    let [lx, ly, lz] = s.lidar;
    let mast_foot = CLEARANCE + CHASSIS;
    let upright = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    let mast = Transform::from_xyz(lx, ly, (mast_foot + lz) / 2.0)
        .with_rotation(upright)
        .with_scale(Vec3::new(1.0, lz - mast_foot, 1.0));
    let lidar = Transform::from_xyz(lx, ly, lz).with_rotation(upright);
    let tag = Transform::from_xyz(middle, 0.0, s.height + 1.2);
    let look = look.clone();
    let (body, tag_name) = (CarBody { domain }, NameTag(name.to_owned()));
    let name = Name::new(name.to_owned());
    bsn! {
        body
        name
        Transform
        Visibility
        Children [
            @part(look.chassis.clone(), paint.clone(), chassis)
            --
            @part(look.seat.clone(), look.tyre.clone(), seat)
            --
            @part(look.wheel.clone(), look.tyre.clone(), wheel(0.0, 1.0))
            --
            @part(look.wheel.clone(), look.tyre.clone(), wheel(0.0, -1.0))
            --
            @part(look.wheel.clone(), look.tyre.clone(), wheel(s.wheelbase, 1.0))
            --
            @part(look.wheel.clone(), look.tyre.clone(), wheel(s.wheelbase, -1.0))
            --
            @part(look.mast.clone(), look.metal.clone(), mast)
            --
            @part(look.lidar.clone(), look.tyre.clone(), lidar)
            --
            tag_name
            tag
        ]
    }
}

/// A car's own paint: its colour, unlit.
pub fn paint(colour: Color, materials: &mut Assets<StandardMaterial>) -> Handle<StandardMaterial> {
    materials.add(flat(colour))
}
