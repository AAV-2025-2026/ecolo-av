//! world_link: the car's one door to the peer-to-peer world
//! (`docs/designs/2026-12-14_p2p-world.md` section 2; `world_peer:=true`, off by default).
//!
//! Two ROS contexts in one process:
//!
//! | Context | Domain | Discovery |
//! |---|---|---|
//! | private | the car's (`ROS_DOMAIN_ID`) | the shell's (LOCALHOST for a virtual car) |
//! | world | `world_domain` (101) | `world_range`, with `world_peers` as its static peers only |
//!
//! Private context, node `world_link`:
//!
//! `car_kind`: real, virtual, drone or robot (`peer-core` `OwnKind`; the last two from
//! `aav_sim_models` `vehicle.launch.py world_peer:=true`, RavenBody): the peer's kind and its
//! body's, `<peer>/car`, `<peer>/drone` or `<peer>/robot`; a drone's height comes with it.
//!
//! Subscribes  `pose_topic` (nav_msgs/Odometry): the car's own pose. A virtual car:
//!             /vehicle/sim/truth (sim time); the real car: /localization/odom/global
//!             /clock (rosgraph_msgs/Clock), with `sim_time`: the sim's now, for the wall stamp
//! Publishes   /world/virtual/bodies (aav_interfaces/Bodies), 10 Hz, the car's own clock, map:
//!             every other peer's body, accepted, moved to now; only within 150 m of the
//!             car, unless `whole_map` (a virtual car's Ravensim: every body, near or far)
//!             /system/world_link (diagnostic_msgs/DiagnosticStatus), 2 Hz
//!
//! World context, node `world_link`:
//!
//! Subscribes  /world/bodies (aav_interfaces/WorldBodies), /world/peers (aav_interfaces/PeerInfo)
//! Publishes   /world/bodies: its own body, 20 Hz, wall stamp (nothing while its pose is stale)
//!             /world/peers: its note on start, then every 2 s; `leaving` once on a clean stop
//!
//! Serves nothing. Calls nothing. The logic is `peer-core` (`table`, `link`).
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/world_link/health (DiagnosticArray, 1 Hz).

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::Duration,
};

use anyhow::{anyhow, Result};
use peer_core::body::{Body, Message, Seconds, Size};
use peer_core::link::{car_body, wall_stamp, CarPose, CarShape, OwnKind, Pace};
use peer_core::map_id::{Datum, MapId};
use peer_core::table::{Accept, Note, PeerKind, Refusal, Rules, Table};
use peer_node::{
    bodies_qos, body_msg, boot, discovery, list, message_from, message_msg, note_from, note_msg,
    peers_qos, seconds, time, wall, world_plan, yaw_of, CONTRACT, WORLD_BODIES, WORLD_PEERS,
};
use rclrs::*;
use ros_env::aav_interfaces::msg::{Bodies, PeerInfo, WorldBodies};
use ros_env::diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::rosgraph_msgs::msg::Clock;
use ros_env::std_msgs::msg::Header;
use watch_rclrs::Watch;

/// The loop's tick: `/world/bodies` at 20 Hz.
const TICK: Duration = Duration::from_millis(50);
/// Our own pose older than this (wall) is not sent.
const OWN_STALE: f64 = 0.5;

struct Params {
    peer: ReadOnlyParameter<Arc<str>>,
    car_kind: ReadOnlyParameter<Arc<str>>,
    pose_topic: ReadOnlyParameter<Arc<str>>,
    sim_time: ReadOnlyParameter<bool>,
    length: ReadOnlyParameter<f64>,
    width: ReadOnlyParameter<f64>,
    height: ReadOnlyParameter<f64>,
    rear_overhang: ReadOnlyParameter<f64>,
    colour: ReadOnlyParameter<Arc<str>>,
    map_id: ReadOnlyParameter<Arc<str>>,
    datum_lat: ReadOnlyParameter<f64>,
    datum_lon: ReadOnlyParameter<f64>,
    world_domain: ReadOnlyParameter<i64>,
    world_range: ReadOnlyParameter<Arc<str>>,
    world_peers: ReadOnlyParameter<Arc<str>>,
    accept: ReadOnlyParameter<Arc<str>>,
    whole_map: ReadOnlyParameter<bool>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        let text = |name: &str, default: &str| -> Result<ReadOnlyParameter<Arc<str>>> {
            Ok(node
                .declare_parameter(name)
                .default(Arc::from(default))
                .read_only()?)
        };
        let number = |name: &str, default: f64| -> Result<ReadOnlyParameter<f64>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        };
        Ok(Self {
            peer: text("peer", "")?,
            car_kind: text("car_kind", "virtual")?,
            pose_topic: text("pose_topic", "/vehicle/sim/truth")?,
            sim_time: node
                .declare_parameter("sim_time")
                .default(true)
                .read_only()?,
            length: number("length", 2.121)?,
            width: number("width", 1.015)?,
            height: number("height", 1.72)?,
            rear_overhang: number("rear_overhang", 0.40)?,
            colour: text("colour", "#3cb44b")?,
            map_id: text("map_id", "")?,
            datum_lat: number("datum_lat", 0.0)?,
            datum_lon: number("datum_lon", 0.0)?,
            world_domain: node
                .declare_parameter("world_domain")
                .default(101)
                .read_only()?,
            world_range: text("world_range", "SUBNET")?,
            world_peers: text("world_peers", "")?,
            accept: text("accept", "")?,
            whole_map: node
                .declare_parameter("whole_map")
                .default(false)
                .read_only()?,
        })
    }
}

/// What the callbacks hear and the loop sends.
struct Shared {
    table: Table,
    /// Our own body and when it was true (wall).
    own: Option<(Body, Seconds)>,
    /// The sim's clock: (sim now, wall when heard).
    sim_now: Option<(Seconds, Seconds)>,
    pace: Pace,
    /// Notes and bodies refused since start.
    refused: u64,
}

fn lock(shared: &Mutex<Shared>) -> std::sync::MutexGuard<'_, Shared> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}

struct Out {
    world_bodies: Publisher<WorldBodies>,
    world_peers: Publisher<PeerInfo>,
    virtual_bodies: Publisher<Bodies>,
    status: Publisher<DiagnosticStatus>,
}

/// Who we are, for every message we send.
struct Me {
    peer: String,
    boot: u32,
    kind: PeerKind,
    map_id: String,
    datum: Datum,
    physics: String,
    sim_time: bool,
    /// Every body, not only those within 150 m (`whole_map`).
    whole_map: bool,
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut private = context.create_basic_executor();
    let node = private.create_node("world_link")?;
    let p = Params::declare(&node)?;
    // One watch for both sides: its health on the car's domain (the world side's
    // subscriptions counted with it).
    let watch = Watch::new(&node)?;

    let peer = p.peer.get().to_string();
    if !peer.contains('/') {
        return Err(anyhow!(
            "peer:={peer:?}: '<computer>/<name>', e.g. 'ben-mbp/twin-1'"
        ));
    }
    let own: OwnKind = p.car_kind.get().parse()?;
    let real = own.is_real();
    let datum = Datum {
        lat: p.datum_lat.get(),
        lon: p.datum_lon.get(),
    };
    let map_id = p.map_id.get().to_string();
    // DQ3: the real car takes only its allow-list (empty: nobody); a virtual car, everyone.
    let accept = if real {
        Accept::Only(list(&p.accept.get()))
    } else {
        Accept::Everyone
    };
    let me = Me {
        peer: peer.clone(),
        boot: boot(),
        kind: own.peer(),
        map_id: map_id.clone(),
        datum,
        physics: if real { "world" } else { "ravensim" }.into(),
        sim_time: p.sim_time.get(),
        whole_map: p.whole_map.get(),
    };
    let shape = CarShape {
        size: Size {
            length: p.length.get(),
            width: p.width.get(),
            height: p.height.get(),
        },
        rear_overhang: p.rear_overhang.get(),
    };
    let colour = p.colour.get().to_string();

    let shared = Arc::new(Mutex::new(Shared {
        table: Table::new(Rules {
            own_peer: peer.clone(),
            datum,
            map_id: MapId::parse(&map_id),
            accept,
        }),
        own: None,
        sim_now: None,
        pace: Pace::default(),
        refused: 0,
    }));

    // The world domain: its own context, range and static peers (world-ros, the guard).
    let domain = u8::try_from(p.world_domain.get()).map_err(|_| anyhow!("world_domain"))?;
    let plan = world_plan(
        domain,
        discovery(&p.world_range.get())?,
        list(&p.world_peers.get()),
    )?;
    let world_context = world_ros::open_context(&plan)?;
    let mut world = world_context.create_basic_executor();
    let world_node = world_ros::plan_node(&world, &plan, "world_link")?;

    // Private side.
    let _own_body = {
        let shared = Arc::clone(&shared);
        let id = format!("{peer}/{}", own.body_name());
        let sim_time = me.sim_time;
        node.create_subscription(
            p.pose_topic.get().as_ref().best_effort(),
            watch.sub(&p.pose_topic.get(), move |m: Odometry| {
                let now = wall();
                let mut s = lock(&shared);
                let when = if sim_time {
                    let Some((sim_now, heard)) = s.sim_now else {
                        return;
                    };
                    // The sim's now, carried on from its last /clock by the wall.
                    let sim_now = Seconds(sim_now.0 + (now.0 - heard.0).min(0.1));
                    wall_stamp(seconds(&m.header.stamp), sim_now, now)
                } else {
                    seconds(&m.header.stamp)
                };
                let q = &m.pose.pose.orientation;
                let pose = CarPose {
                    x: m.pose.pose.position.x,
                    y: m.pose.pose.position.y,
                    yaw: yaw_of(q),
                    speed: m.twist.twist.linear.x,
                    turn: m.twist.twist.angular.z,
                };
                let mut body = car_body(id.clone(), pose, shape, colour.clone());
                body.state.z = m.pose.pose.position.z;
                body.kind = own.body();
                s.own = Some((body, when));
            }),
        )?
    };
    let _clock = if me.sim_time {
        let shared = Arc::clone(&shared);
        Some(node.create_subscription(
            "/clock".best_effort(),
            watch.sub("/clock", move |m: Clock| {
                let now = wall();
                let sim = seconds(&m.clock);
                let mut s = lock(&shared);
                s.sim_now = Some((sim, now));
                s.pace.hear(now, sim);
            }),
        )?)
    } else {
        None
    };

    // World side.
    let _bodies_in = {
        let shared = Arc::clone(&shared);
        world_node.create_subscription(
            bodies_qos(WORLD_BODIES),
            watch.sub(WORLD_BODIES, move |m: WorldBodies| {
                let mut s = lock(&shared);
                // Our own come back to us (one participant): not a refusal.
                if let Err(why) = s.table.hear_bodies(message_from(&m), wall()) {
                    if why != Refusal::OwnPeer {
                        s.refused += 1;
                    }
                }
            }),
        )?
    };
    let _notes_in = {
        let shared = Arc::clone(&shared);
        world_node.create_subscription(
            peers_qos(WORLD_PEERS),
            watch.sub(WORLD_PEERS, move |m: PeerInfo| {
                let mut s = lock(&shared);
                if let Err(why) = s.table.hear_note(note_from(&m), wall()) {
                    if why != Refusal::OwnPeer {
                        s.refused += 1;
                    }
                }
            }),
        )?
    };
    let out = Out {
        world_bodies: world_node.create_publisher(bodies_qos(WORLD_BODIES))?,
        world_peers: world_node
            .create_publisher(WORLD_PEERS.keep_last(1).reliable().transient_local())?,
        virtual_bodies: node.create_publisher("/world/virtual/bodies")?,
        status: node.create_publisher("/system/world_link")?,
    };
    log_info!(
        node.logger(),
        "world_link: {peer} on the world domain {domain} ({:?}, peers {:?}); {:?}",
        plan.discovery,
        plan.peers,
        own
    );

    let stop = Arc::new(AtomicBool::new(false));
    let world_commands = Arc::clone(world.commands());
    let world_thread = thread::Builder::new().name("world".into()).spawn(move || {
        let _context = world_context;
        let _node = world_node;
        for e in world.spin(SpinOptions::default()) {
            eprintln!("world_link: world domain: {e}");
        }
    })?;
    let looping = {
        let shared = Arc::clone(&shared);
        let stop = Arc::clone(&stop);
        thread::Builder::new()
            .name("world_link".into())
            .spawn(move || run(&me, &shared, &out, &stop))?
    };
    let commands = Arc::clone(private.commands());
    let halting = Arc::clone(&stop);
    let world_halt = Arc::clone(&world_commands);
    ctrlc::set_handler(move || {
        halting.store(true, Ordering::Relaxed);
        commands.halt_spinning();
        world_halt.halt_spinning();
    })?;
    private.spin(SpinOptions::default()).first_error()?;
    stop.store(true, Ordering::Relaxed);
    let said = looping.join();
    world_commands.halt_spinning();
    let _ = world_thread.join();
    said.map_err(|_| anyhow!("the loop panicked"))?
}

/// The loop: our body at 20 Hz, others' at 10 Hz, the status at 2 Hz, our note every 2 s.
fn run(me: &Me, shared: &Mutex<Shared>, out: &Out, stop: &AtomicBool) -> Result<()> {
    let mut tick: u64 = 0;
    let mut seq: u32 = 0;
    while !stop.load(Ordering::Relaxed) {
        let now = wall();
        if tick.is_multiple_of(40) {
            send_note(me, shared, out, now, false);
        }
        // Our own body, wall-stamped; nothing while our pose is stale.
        let own = lock(shared).own.clone();
        if let Some((body, when)) = own.filter(|(_, when)| now.0 - when.0 <= OWN_STALE) {
            seq = seq.wrapping_add(1);
            let message = Message {
                stamp: when,
                peer: me.peer.clone(),
                boot: me.boot,
                seq,
                map_id: me.map_id.clone(),
                bodies: vec![body],
            };
            let _ = out.world_bodies.publish(message_msg(&message));
        }
        if tick.is_multiple_of(2) {
            send_virtual(me, shared, out, now);
        }
        if tick.is_multiple_of(10) {
            send_status(shared, out, now);
        }
        tick += 1;
        thread::sleep(TICK);
    }
    send_note(me, shared, out, wall(), true);
    Ok(())
}

/// Our note: who we are, our map, and the clock check's pings.
fn send_note(me: &Me, shared: &Mutex<Shared>, out: &Out, now: Seconds, leaving: bool) {
    let (pings, slow) = {
        let s = lock(shared);
        (s.table.pings(), me.sim_time && s.pace.slow())
    };
    let note = Note {
        stamp: now,
        peer: me.peer.clone(),
        boot: me.boot,
        kind: me.kind,
        map_id: me.map_id.clone(),
        datum: me.datum,
        physics: me.physics.clone(),
        contract: CONTRACT,
        slow,
        leaving,
        pings,
    };
    let _ = out.world_peers.publish(note_msg(&note));
}

/// Others' bodies into the car, stamped with the car's own clock.
fn send_virtual(me: &Me, shared: &Mutex<Shared>, out: &Out, now: Seconds) {
    let (bodies, stamp) = {
        let mut s = lock(shared);
        s.table.forget(now);
        // A virtual car's Ravensim is the whole map: a car 150 m off must be in it before
        // it comes into view (on the campus, two cars start 160 m apart).
        let near = if me.whole_map {
            None
        } else {
            s.own.as_ref().map(|(b, _)| (b.state.x, b.state.y))
        };
        let bodies = s.table.bodies(now, near);
        let stamp = if me.sim_time {
            s.sim_now
                .map(|(sim, heard)| Seconds(sim.0 + (now.0 - heard.0).min(0.1)))
        } else {
            Some(now)
        };
        (bodies, stamp)
    };
    // No sim clock yet: nothing to stamp with, so nothing sent.
    let Some(stamp) = stamp else {
        return;
    };
    let _ = out.virtual_bodies.publish(Bodies {
        header: Header {
            stamp: time(stamp),
            frame_id: "map".into(),
        },
        bodies: bodies.iter().map(body_msg).collect(),
    });
}

/// `/system/world_link`: peers heard, accepted, refused and why, offsets, bodies in.
fn send_status(shared: &Mutex<Shared>, out: &Out, now: Seconds) {
    let s = lock(shared);
    let peers = s.table.status(now);
    let mut values = vec![KeyValue {
        key: "refused messages".into(),
        value: s.refused.to_string(),
    }];
    let mut warn = false;
    let mut accepted = 0;
    let mut bodies = 0;
    for p in &peers {
        let mut line = match &p.refused {
            Some(why) => format!("refused: {why}"),
            None => {
                accepted += 1;
                format!("{} bodies", p.bodies)
            }
        };
        bodies += p.bodies;
        if let Some(o) = p.offset {
            line.push_str(&format!(", clock {:+.0} ms", o.0 * 1e3));
        }
        for w in &p.warnings {
            warn = true;
            line.push_str(&format!(", {w}"));
        }
        values.push(KeyValue {
            key: p.peer.clone(),
            value: line,
        });
    }
    let level = if warn {
        DiagnosticStatus::WARN
    } else {
        DiagnosticStatus::OK
    };
    let _ = out.status.publish(DiagnosticStatus {
        level,
        name: "world_link".into(),
        message: format!(
            "{} peers heard, {accepted} accepted, {bodies} bodies in",
            peers.len()
        ),
        hardware_id: String::new(),
        values,
    });
}
