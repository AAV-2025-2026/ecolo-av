//! sim_bodies: other peers' bodies into this virtual car's Ravensim
//! (`docs/designs/2026-12-14_p2p-world.md` section 3; `world_peer:=true` on a virtual car).
//!
//! Subscribes  /world/virtual/bodies (aav_interfaces/Bodies): from world_link
//! Publishes   nothing. Serves nothing.
//! Calls       /vehicle/sim/spawn_entity (simulation_interfaces/SpawnEntity): once per body,
//!             its model by kind (car, post for a person, cone, obstacle)
//!             /vehicle/sim/set_entity_state (SetEntityState): 10 Hz, pose AND twist, so
//!             Ravensim moves it between updates (lidar, radar)
//!             /vehicle/sim/delete_entity (DeleteEntity): a body gone from the list
//!
//! The logic is `peer-core` `placing`. Collisions are judged by each Ravensim on its own.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/sim_bodies/health (DiagnosticArray, 1 Hz).

use std::sync::{
    mpsc::{self, Receiver, Sender},
    Arc, Mutex, PoisonError,
};

use anyhow::Result;
use peer_core::body::{Body, Size};
use peer_core::link::CarShape;
use peer_core::placing::{Order, Placing};
use peer_node::{body_from, pose};
use rclrs::*;
use ros_env::aav_interfaces::msg::Bodies;
use ros_env::geometry_msgs::msg::{Twist, Vector3};
use ros_env::simulation_interfaces::msg::{EntityState, Result as SimResult};
use ros_env::simulation_interfaces::srv::{
    DeleteEntity, DeleteEntity_Request, SetEntityState, SetEntityState_Request,
    SetEntityState_Response, SpawnEntity, SpawnEntity_Request, SpawnEntity_Response,
};
use ros_env::std_msgs::msg::Header;
use watch_rclrs::Watch;

const SPAWN: &str = "/vehicle/sim/spawn_entity";
const SET_STATE: &str = "/vehicle/sim/set_entity_state";
const DELETE: &str = "/vehicle/sim/delete_entity";

fn header() -> Header {
    Header {
        frame_id: "map".into(),
        ..Default::default()
    }
}

fn state_of(s: &peer_core::body::State) -> EntityState {
    EntityState {
        header: header(),
        pose: pose(s.x, s.y, s.z, s.yaw),
        twist: Twist {
            linear: Vector3 {
                x: s.vx,
                y: s.vy,
                z: s.vz,
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: s.wz,
            },
        },
        ..Default::default()
    }
}

struct Calls {
    spawn: Client<SpawnEntity>,
    set_state: Client<SetEntityState>,
    delete: Client<DeleteEntity>,
    /// Names Ravensim lost (said no to): spawned again next time.
    lost: Sender<String>,
}

impl Calls {
    fn send(&self, order: Order) {
        match order {
            Order::Spawn { name, model, state } => {
                let lost = self.lost.clone();
                if !self.spawn.service_is_ready().unwrap_or(false) {
                    let _ = lost.send(name);
                    return;
                }
                let mut request = SpawnEntity_Request {
                    name: name.clone(),
                    allow_renaming: false,
                    uri: model.to_owned(),
                    ..Default::default()
                };
                request.initial_pose.header = header();
                request.initial_pose.pose = pose(state.x, state.y, state.z, state.yaw);
                let again = name.clone();
                let asked = self
                    .spawn
                    .call_then(request, move |r: SpawnEntity_Response| {
                        // There already (sim_bodies restarted): place it from now on.
                        let fine = r.result.result == SimResult::RESULT_OK
                            || r.result.result == SpawnEntity_Response::NAME_NOT_UNIQUE;
                        if !fine {
                            let _ = lost.send(again);
                        }
                    });
                if asked.is_err() {
                    let _ = self.lost.send(name);
                }
            }
            Order::Place { name, state } => {
                if !self.set_state.service_is_ready().unwrap_or(false) {
                    return;
                }
                let lost = self.lost.clone();
                let again = name.clone();
                let request = SetEntityState_Request {
                    entity: name,
                    state: state_of(&state),
                };
                let _ = self
                    .set_state
                    .call_then(request, move |r: SetEntityState_Response| {
                        if r.result.result == SimResult::RESULT_NOT_FOUND {
                            let _ = lost.send(again);
                        }
                    });
            }
            Order::Delete { name } => {
                let _ = self.delete.call_then(
                    DeleteEntity_Request { entity: name },
                    |_r: ros_env::simulation_interfaces::srv::DeleteEntity_Response| {},
                );
            }
        }
    }
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("sim_bodies")?;
    let watch = Watch::new(&node)?;
    let number = |name: &str, default: f64| -> Result<ReadOnlyParameter<f64>> {
        Ok(node.declare_parameter(name).default(default).read_only()?)
    };
    let car = CarShape {
        size: Size {
            length: number("length", 2.121)?.get(),
            width: number("width", 1.015)?.get(),
            height: number("height", 1.72)?.get(),
        },
        rear_overhang: number("rear_overhang", 0.40)?.get(),
    };
    let (lost_tx, lost_rx): (Sender<String>, Receiver<String>) = mpsc::channel();
    let calls = Calls {
        spawn: node.create_client::<SpawnEntity>(SPAWN)?,
        set_state: node.create_client::<SetEntityState>(SET_STATE)?,
        delete: node.create_client::<DeleteEntity>(DELETE)?,
        lost: lost_tx,
    };
    let placing = Arc::new(Mutex::new((Placing::new(car), lost_rx)));
    // world_link sends at 10 Hz: every message is one round of orders.
    let _bodies = node.create_subscription(
        "/world/virtual/bodies",
        watch.sub("/world/virtual/bodies", move |m: Bodies| {
            let bodies: Vec<Body> = m.bodies.iter().map(body_from).collect();
            let orders = {
                let mut guard = placing.lock().unwrap_or_else(PoisonError::into_inner);
                let (placing, lost) = &mut *guard;
                for name in lost.try_iter() {
                    placing.lost(&name);
                }
                placing.orders(&bodies)
            };
            for order in orders {
                calls.send(order);
            }
        }),
    )?;
    log_info!(
        node.logger(),
        "sim_bodies: other peers' bodies into this Ravensim (/world/virtual/bodies)"
    );
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
