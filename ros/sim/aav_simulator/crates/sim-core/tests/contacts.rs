//! Contacts in the loop (RavenBody, 0.8 row 4): a wall stops the car and is never passed,
//! a person touched is a hit and stops, a cone touched slides away and stops at a wall or
//! knocks another cone; and nothing touched changes nothing.

use sim_core::car::{CarState, Command, TwistFollower};
use sim_core::contact::{Contact, ContactKind, ModelKind, WORLD};
use sim_core::math::{Pose, Rot3, Vec3};
use sim_core::scene::Mesh;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{
    Body, Geometry, Mounts, Output, Rates, SensorNoise, Settings, Simulator, Velocity,
};
use sim_core::world::World;

/// Our car's size, no lidar or radar (quick); the front bumper 1.8 m ahead of base_link.
fn settings() -> Settings {
    Settings {
        step_ns: 1_000_000,
        geometry: Geometry {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
        },
        mounts: Mounts {
            imu: Pose::IDENTITY,
            gps: Pose::IDENTITY,
            lidar: Pose::IDENTITY,
            radar: Pose::IDENTITY,
        },
        rates: Rates::default(),
        noise: SensorNoise::default(),
        profile: NoiseProfile::Plain,
        components: Components::default(),
        lidar: None,
        radar: None,
        seed: 1,
        threads: 1,
        world_file: None,
        body: Some(Body {
            length: 2.0,
            width: 1.0,
            rear_overhang: 0.2,
            height: 1.5,
        }),
        ground_step: Some(0.1),
    }
}

fn simulator(world: World) -> Simulator {
    let car = Box::new(TwistFollower::new(1.561, 0.5));
    let mut sim = Simulator::new(settings(), world, car, (0.0, 0.0, 0.0));
    sim.start();
    sim
}

fn go(speed: f64) -> Command {
    Command::Twist {
        speed,
        yaw_rate: 0.0,
    }
}

/// Step `steps` times; every contact said, and the car's state after each step.
fn drive(sim: &mut Simulator, command: &Command, steps: usize) -> (Vec<Contact>, Vec<CarState>) {
    let mut contacts = Vec::new();
    let mut states = Vec::new();
    for _ in 0..steps {
        for o in sim.step(command) {
            if let Output::Contact(c) = o {
                contacts.push(c);
            }
        }
        states.push(sim.car());
    }
    (contacts, states)
}

fn cone() -> Mesh {
    // models/cone: a 0.3 m square post, 0.7 m tall, its origin on the ground.
    Mesh::cuboid(Vec3::new(0.3, 0.3, 0.7))
        .transformed(&Pose::new(Vec3::new(0.0, 0.0, 0.35), Rot3::IDENTITY))
}

fn place_cone(sim: &mut Simulator, name: &str, x: f64, y: f64) {
    sim.set_model_kind(name, ModelKind::Pushed { mass: 1.0 });
    sim.place_model(
        name,
        cone(),
        &Pose::new(Vec3::new(x, y, 0.0), Rot3::IDENTITY),
        Velocity::default(),
    );
}

#[test]
fn the_car_stands_at_a_wall_and_never_goes_through() {
    let mut world = World::flat(400.0);
    // A 0.2 m wall whose near face is at x = 10.
    world.scene.place(
        "wall",
        &Mesh::cuboid(Vec3::new(0.2, 10.0, 2.0)),
        &Pose::new(Vec3::new(10.1, 0.0, 1.0), Rot3::IDENTITY),
    );
    let mut sim = simulator(world);
    // 3 m/s at it, then 10 s more of pushing.
    let (contacts, states) = drive(&mut sim, &go(3.0), 15_000);
    let front = |s: &CarState| s.x + 1.8;
    let furthest = states.iter().map(front).fold(f64::MIN, f64::max);
    assert!(
        furthest <= 10.0,
        "never through: the bumper reached {furthest}"
    );
    let s = sim.car();
    assert!(
        front(&s) > 9.98,
        "it stands at the wall: the bumper at {}",
        front(&s)
    );
    assert_eq!(s.speed, 0.0, "its speed into the wall is gone");
    assert_eq!(contacts.len(), 1, "one contact, however long it pushes");
    let c = &contacts[0];
    assert_eq!((c.other.as_str(), c.kind), ("wall", ContactKind::Wall));
    assert!((c.x - 10.0).abs() < 0.01, "where: {c:?}");
    assert!((c.speed - 3.0).abs() < 0.1, "at 3 m/s: {c:?}");
    assert_eq!(c.impulse, 0.0);
}

#[test]
fn a_kerb_too_high_is_the_world() {
    let mut world = World::flat(400.0);
    world.scene.place(
        "kerb",
        &Mesh::cuboid(Vec3::new(10.0, 10.0, 0.3)),
        &Pose::new(Vec3::new(15.0, 0.0, 0.15), Rot3::IDENTITY),
    );
    let mut s = settings();
    s.body = None; // only the wheels feel it
    let car = Box::new(TwistFollower::new(1.561, 0.5));
    let mut sim = Simulator::new(s, world, car, (0.0, 0.0, 0.0));
    sim.start();
    let (contacts, _) = drive(&mut sim, &go(1.0), 12_000);
    assert_eq!(contacts.len(), 1);
    assert_eq!(contacts[0].other, WORLD);
    assert_eq!(contacts[0].kind, ContactKind::Wall);
}

#[test]
fn a_person_touched_is_a_hit_and_stops_where_they_were() {
    let mut sim = simulator(World::flat(400.0));
    let post = Mesh::cuboid(Vec3::new(0.5, 0.5, 1.8))
        .transformed(&Pose::new(Vec3::new(0.0, 0.0, 0.9), Rot3::IDENTITY));
    sim.set_model_kind("walker-1", ModelKind::Person);
    // Crossing at x = 6, from 2 m right, at 1 m/s: in the lane as the car arrives.
    let start = Pose::new(Vec3::new(6.0, -2.0, 0.0), Rot3::from_yaw(0.0));
    let walk = Velocity {
        x: 0.0,
        y: 1.0,
        yaw_rate: 0.0,
    };
    sim.place_model("walker-1", post.clone(), &start, walk);
    let mut contacts = Vec::new();
    let mut moved = None;
    for _ in 0..8000 {
        for o in sim.step(&go(2.0)) {
            match o {
                Output::Contact(c) => contacts.push(c),
                Output::Moved { name, pose } if name == "walker-1" => moved = Some(pose),
                _ => {}
            }
        }
    }
    assert_eq!(contacts.len(), 1, "{contacts:?}");
    assert_eq!(contacts[0].kind, ContactKind::Person);
    assert_eq!(contacts[0].other, "walker-1");
    assert!(
        contacts[0].speed > 1.0,
        "the car was moving: {:?}",
        contacts[0]
    );
    assert!(sim.is_struck("walker-1"));
    assert!(
        sim.mover("walker-1").is_none(),
        "the person stopped walking"
    );
    let at = moved.expect("the person's pose said once stopped");
    assert!(
        at.position.y < 1.0,
        "stopped in the lane, not walked on: {at:?}"
    );
    // Told to walk on, they stay.
    let later = Pose::new(Vec3::new(6.0, 5.0, 0.0), Rot3::IDENTITY);
    sim.place_model("walker-1", post, &later, walk);
    assert!(sim.mover("walker-1").is_none());
    assert!(sim.car().speed.abs() < 1e-9, "the car stands");
}

#[test]
fn a_cone_touched_slides_away_and_the_car_drives_on() {
    let mut sim = simulator(World::flat(400.0));
    place_cone(&mut sim, "course_cone_1", 6.0, 0.3);
    let (contacts, states) = drive(&mut sim, &go(1.5), 8000);
    assert_eq!(contacts.len(), 1, "{contacts:?}");
    let c = &contacts[0];
    assert_eq!(
        (c.other.as_str(), c.kind),
        ("course_cone_1", ContactKind::Pushed)
    );
    assert!(c.impulse > 0.0, "{c:?}");
    let (x, _, speed) = sim.pushed("course_cone_1").expect("a pushed thing");
    assert!(x > 6.3, "the cone moved on: x = {x}");
    assert!(speed >= 0.0);
    // The car drove on at its speed: a cone doesn't stop it.
    let s = states.last().expect("states");
    assert!(s.x > 10.0, "x = {}", s.x);
    assert!((s.speed - 1.5).abs() < 1e-9);
}

#[test]
fn a_cone_pushed_aside_slides_then_stops() {
    let mut sim = simulator(World::flat(400.0));
    // At the car's left front corner: pushed forward and to the left.
    place_cone(&mut sim, "cone", 5.0, 0.6);
    drive(&mut sim, &go(2.0), 3000);
    let (_, _, sliding) = sim.pushed("cone").expect("pushed");
    // Then back the car away and let it rest.
    drive(&mut sim, &go(-1.0), 4000);
    let (x, y, speed) = sim.pushed("cone").expect("pushed");
    assert!(sliding >= 0.0);
    assert_eq!(speed, 0.0, "friction stops it");
    assert!(x > 5.0 && y >= 0.6, "it moved forward or aside: ({x}, {y})");
}

#[test]
fn nothing_touched_changes_nothing() {
    let mut plain = simulator(World::flat(400.0));
    let mut with = simulator(World::flat(400.0));
    // Cones and a person well clear of the car's path.
    place_cone(&mut with, "cone_a", 5.0, 2.0);
    place_cone(&mut with, "cone_b", 8.0, -2.0);
    with.set_model_kind("person", ModelKind::Person);
    with.place_model(
        "person",
        Mesh::cuboid(Vec3::new(0.5, 0.5, 1.8)),
        &Pose::new(Vec3::new(10.0, 3.0, 0.9), Rot3::IDENTITY),
        Velocity::default(),
    );
    let turn = Command::Twist {
        speed: 2.0,
        yaw_rate: 0.05,
    };
    let (none, a) = drive(&mut plain, &turn, 5000);
    let (also_none, b) = drive(&mut with, &turn, 5000);
    assert!(none.is_empty() && also_none.is_empty());
    assert_eq!(a, b, "the car's own model, bit for bit");
    assert_eq!(with.pushed("cone_a").map(|p| (p.0, p.1)), Some((5.0, 2.0)));
}

/// Drive at `speed` until the car pushes something, then back away at 1 m/s for 4 s; after
/// every step, `each` sees the simulator.
fn push_then_back_away(sim: &mut Simulator, speed: f64, mut each: impl FnMut(&Simulator)) {
    let mut pushed = false;
    for _ in 0..10_000 {
        let outputs = sim.step(&go(speed));
        each(sim);
        pushed = outputs
            .iter()
            .any(|o| matches!(o, Output::Contact(c) if c.kind == ContactKind::Pushed));
        if pushed {
            break;
        }
    }
    assert!(pushed, "the car reached the cone");
    for _ in 0..4000 {
        sim.step(&go(-1.0));
        each(sim);
    }
}

#[test]
fn a_pushed_cone_stops_at_a_wall_and_never_goes_through() {
    let mut world = World::flat(400.0);
    // A wall whose near face is at x = 6.9: free, the cone would slide past 7.4.
    world.scene.place(
        "wall",
        &Mesh::cuboid(Vec3::new(0.2, 10.0, 2.0)),
        &Pose::new(Vec3::new(7.0, 0.0, 1.0), Rot3::IDENTITY),
    );
    let mut sim = simulator(world);
    place_cone(&mut sim, "cone", 6.0, 0.0);
    let mut furthest = f64::MIN;
    push_then_back_away(&mut sim, 3.0, |sim| {
        if let Some((x, _, _)) = sim.pushed("cone") {
            furthest = furthest.max(x + 0.15);
        }
    });
    assert!(
        furthest <= 6.9 + 1e-9,
        "never through: its edge reached {furthest}"
    );
    let (x, _, speed) = sim.pushed("cone").expect("pushed");
    assert_eq!(speed, 0.0, "it rests");
    assert!(x > 6.2, "it slid up to the wall first: x = {x}");
}

#[test]
fn a_pushed_cone_knocks_the_next_one_on() {
    let mut sim = simulator(World::flat(400.0));
    place_cone(&mut sim, "cone_a", 6.0, 0.0);
    place_cone(&mut sim, "cone_b", 6.6, 0.0);
    let mut closest = f64::MAX;
    push_then_back_away(&mut sim, 3.0, |sim| {
        if let (Some(a), Some(b)) = (sim.pushed("cone_a"), sim.pushed("cone_b")) {
            closest = closest.min((b.0 - a.0).hypot(b.1 - a.1));
        }
    });
    let (ax, _, a_speed) = sim.pushed("cone_a").expect("a");
    let (bx, _, b_speed) = sim.pushed("cone_b").expect("b");
    assert!(bx > 6.9, "the second cone was knocked on: x = {bx}");
    assert!(ax < bx, "still in order: {ax} then {bx}");
    assert!(closest > 0.25, "never through each other: {closest} apart");
    assert_eq!((a_speed, b_speed), (0.0, 0.0), "both rest");
}
