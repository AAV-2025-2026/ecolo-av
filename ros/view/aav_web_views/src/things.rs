//! The things in the world view (Ben, 6 Dec: the sim's people and cones showed as boxes
//! in DEBUG but not in WORLD): each thing the feed lists, from the same `things` frame as
//! DEBUG's boxes, drawn as a plain solid where it is, and gone once the list drops it.
//!
//! | Kind (the camera's name) | Drawn as |
//! |---|---|
//! | `person` | a capsule, 1.75 m tall, its width the box's (0.25 to 0.35 m round) |
//! | a name with `cone` in it | a traffic cone, 0.7 m, orange |
//! | `car`, `truck`, `bus`, `motorcycle` | a plain body its box's size, 1.5 m high; none within [`ON_A_CAR`] of a car already drawn (that car, seen by its own lidar) |
//! | anything else, unnamed too | a post (both sides 1 m or less) or a block its box's size, 1.2 m high |
//!
//! Left out, as DEBUG leaves them: a thing whose middle the map's cells explain (a wall's
//! or a sign's cluster). The world alone fetches the cells for this test only, never
//! drawing them (`world_view::panel`).

use bevy::{camera::visibility::RenderLayers, prelude::*};
use views_wire::Thing;

/// m: a thing this near a car already drawn is that car (the lidar sees the other
/// virtual car's body as a thing).
pub const ON_A_CAR: f64 = 2.5;
/// m: a person's height.
const PERSON_HEIGHT: f32 = 1.75;
/// m: a traffic cone's height and its base's radius.
const CONE: (f32, f32) = (0.7, 0.2);
/// m: the largest side a post has; bigger is a block.
const POST_SIDE: f64 = 1.0;
/// m: a post's or a block's height.
const BLOCK_HEIGHT: f32 = 1.2;

/// What a thing is drawn as.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Look {
    /// A person: a capsule of this radius.
    Person { radius: f32 },
    /// A traffic cone.
    Cone,
    /// A vehicle: a plain body, length and width.
    Vehicle { length: f32, width: f32 },
    /// Something small and unnamed: a post of this radius.
    Post { radius: f32 },
    /// Something bigger: a block, length and width.
    Block { length: f32, width: f32 },
}

impl Look {
    /// A thing's look, from its kind and its box.
    #[must_use]
    pub fn of(thing: &Thing) -> Self {
        let kind = thing.kind.to_ascii_lowercase();
        let (l, w) = (thing.l.max(0.2), thing.w.max(0.2));
        match kind.as_str() {
            "person" | "pedestrian" => Self::Person {
                radius: (l.min(w) as f32 / 2.0).clamp(0.25, 0.35),
            },
            "car" | "truck" | "bus" | "motorcycle" => Self::Vehicle {
                length: l as f32,
                width: w as f32,
            },
            k if k.contains("cone") => Self::Cone,
            _ if l.max(w) <= POST_SIDE => Self::Post {
                radius: (l.max(w) as f32 / 2.0).max(0.1),
            },
            _ => Self::Block {
                length: l as f32,
                width: w as f32,
            },
        }
    }

    /// Its key: one mesh and one material per key, shared by every thing that has it.
    fn key(self) -> String {
        match self {
            Self::Person { radius } => format!("person {radius:.2}"),
            Self::Cone => "cone".to_owned(),
            Self::Vehicle { length, width } => format!("vehicle {length:.1} {width:.1}"),
            Self::Post { radius } => format!("post {radius:.2}"),
            Self::Block { length, width } => format!("block {length:.1} {width:.1}"),
        }
    }
}

/// The things to draw: those not on a car already drawn (`cars`, x and y) and, where
/// `explained` knows the map, not the map's own.
#[must_use]
pub fn to_draw<'a>(
    things: &'a [Thing],
    cars: &[[f64; 2]],
    explained: impl Fn(&Thing) -> bool,
) -> Vec<&'a Thing> {
    things
        .iter()
        .filter(|t| {
            !cars
                .iter()
                .any(|c| (c[0] - t.x).hypot(c[1] - t.y) < ON_A_CAR)
        })
        .filter(|t| !explained(t))
        .collect()
}

/// The world view's things, by their tracking number; their meshes and materials by look.
#[derive(Resource, Default)]
pub struct Drawn {
    by_id: std::collections::BTreeMap<u32, (Entity, String)>,
    parts: std::collections::BTreeMap<String, (Handle<Mesh>, Handle<StandardMaterial>)>,
}

/// The mesh (in ROS's axes: z up, its foot at 0), its height off the ground and its
/// material, for one look.
fn part(
    look: Look,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) -> (Handle<Mesh>, Handle<StandardMaterial>) {
    let matte = |colour: Color| StandardMaterial {
        base_color: colour,
        perceptual_roughness: 0.8,
        ..default()
    };
    let (mesh, material): (Mesh, StandardMaterial) = match look {
        Look::Person { radius } => (
            Capsule3d::new(radius, PERSON_HEIGHT - 2.0 * radius).into(),
            matte(Color::srgb(0.16, 0.22, 0.38)),
        ),
        Look::Cone => (
            Cone {
                radius: CONE.1,
                height: CONE.0,
            }
            .into(),
            matte(Color::srgb(0.95, 0.42, 0.08)),
        ),
        Look::Vehicle { length, width } => (
            Cuboid::new(length, 1.5, width).into(),
            StandardMaterial {
                base_color: Color::srgb(0.55, 0.57, 0.6),
                perceptual_roughness: 0.4,
                ..default()
            },
        ),
        Look::Post { radius } => (
            Cylinder::new(radius, BLOCK_HEIGHT).into(),
            matte(Color::srgb(0.62, 0.6, 0.55)),
        ),
        Look::Block { length, width } => (
            Cuboid::new(length, BLOCK_HEIGHT, width).into(),
            matte(Color::srgb(0.62, 0.6, 0.55)),
        ),
    };
    (meshes.add(mesh), materials.add(material))
}

/// How high a look's middle stands (Bevy's shapes are centred, their axis y).
fn middle(look: Look) -> f32 {
    match look {
        Look::Person { .. } => PERSON_HEIGHT / 2.0,
        Look::Cone => CONE.0 / 2.0,
        Look::Vehicle { .. } => 0.75,
        Look::Post { .. } | Look::Block { .. } => BLOCK_HEIGHT / 2.0,
    }
}

/// Where the things go: the turn from ROS's axes into the scene's, and the view's layer.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    /// ROS's axes (z up) into the scene's.
    pub turn: Quat,
    /// The world view's render layer.
    pub layer: usize,
}

/// Places, adds and takes away the world view's things, each where the feed's list says,
/// every frame.
pub fn sync(
    commands: &mut Commands,
    drawn: &mut Drawn,
    things: &[&Thing],
    place: Place,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    placed: &mut Query<&mut Transform>,
) {
    let looks: Vec<(u32, Look, Transform)> = things
        .iter()
        .map(|t| {
            let look = Look::of(t);
            // Stood up: Bevy's shapes have their axis along y, ROS's up is z.
            let at = Transform::from_rotation(place.turn)
                * Transform::from_xyz(t.x as f32, t.y as f32, middle(look)).with_rotation(
                    Quat::from_rotation_z(t.yaw as f32)
                        * Quat::from_rotation_x(std::f32::consts::FRAC_PI_2),
                );
            (t.id, look, at)
        })
        .collect();
    let gone: Vec<u32> = drawn
        .by_id
        .iter()
        .filter(|(id, (_, key))| {
            !looks
                .iter()
                .any(|(i, look, _)| i == *id && look.key() == *key)
        })
        .map(|(id, _)| *id)
        .collect();
    for id in gone {
        if let Some((e, _)) = drawn.by_id.remove(&id) {
            commands.entity(e).despawn();
        }
    }
    for (id, look, at) in looks {
        if let Some((e, _)) = drawn.by_id.get(&id) {
            if let Ok(mut t) = placed.get_mut(*e) {
                *t = at;
            }
            continue;
        }
        let key = look.key();
        let (mesh, material) = drawn
            .parts
            .entry(key.clone())
            .or_insert_with(|| part(look, meshes, materials))
            .clone();
        let e = commands
            .spawn((
                Mesh3d(mesh),
                MeshMaterial3d(material),
                at,
                RenderLayers::layer(place.layer),
                Name::new(format!("thing {id}")),
            ))
            .id();
        drawn.by_id.insert(id, (e, key));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn thing(id: u32, kind: &str, x: f64, l: f64, w: f64) -> Thing {
        Thing {
            id,
            kind: kind.to_owned(),
            x,
            y: 0.0,
            l,
            w,
            yaw: 0.0,
            speed: 0.0,
        }
    }

    #[test]
    fn each_kind_has_its_simple_shape() {
        assert!(matches!(
            Look::of(&thing(1, "person", 0.0, 0.5, 0.4)),
            Look::Person { radius } if (radius - 0.25).abs() < 1e-6
        ));
        assert_eq!(
            Look::of(&thing(2, "traffic cone", 0.0, 0.3, 0.3)),
            Look::Cone
        );
        assert!(matches!(
            Look::of(&thing(3, "car", 0.0, 4.5, 1.8)),
            Look::Vehicle { .. }
        ));
        assert!(matches!(
            Look::of(&thing(4, "unknown", 0.0, 0.6, 0.4)),
            Look::Post { radius } if (radius - 0.3).abs() < 1e-6
        ));
        assert!(matches!(
            Look::of(&thing(5, "", 0.0, 2.0, 1.0)),
            Look::Block { .. }
        ));
    }

    #[test]
    fn a_thing_on_a_drawn_car_or_on_the_map_is_left_out() {
        let things = [
            thing(1, "person", 10.0, 0.5, 0.5),
            thing(2, "car", 0.5, 4.0, 1.8),
            thing(3, "", 20.0, 0.5, 0.5),
        ];
        let drawn = to_draw(&things, &[[0.0, 0.0]], |t| t.x > 15.0);
        assert_eq!(drawn.iter().map(|t| t.id).collect::<Vec<_>>(), [1]);
        // With no cars and no map, every thing listed is drawn: only where it is listed.
        assert_eq!(to_draw(&things, &[], |_| false).len(), 3);
        assert!(to_draw(&[], &[], |_| false).is_empty());
    }
}
