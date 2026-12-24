//! The other cars' domains (`aav_web --domains`; the screens in the browser, step 2): one
//! **watch-only** rclrs context per domain other than the page's own, each opened before
//! tokio and before the page's own nodes start ([`open`]), each made from world-core's
//! [`Plan::watch_only`] through world-ros, and nothing else.
//!
//! Per domain (node `web_cars`, rosout and parameter services off, no global arguments):
//!
//! | When | Direction | What |
//! |---|---|---|
//! | always (listed) | sub | `/system/car`, `/system/parts`, `/system/algorithms` (latched), `/localization/odom/global`: the car picker ([`crate::cars::Cars`]) and the views' pose |
//! | selected | sub | the views' `/localization/odom/local`, `/plan`, `/world/things` and (a virtual car) Ravensim's `/vehicle/sim/entities`, `/vehicle/sim/entity_poses` ([`crate::views_ros::subscribe`], `--views` only) |
//! | attached | sub | `/perception/voxels/cubes`, `/sensors/lidar/points` (best-effort, keep last 1), the cameras asked for (the real car's previews; a virtual car's pictures) and the info pages' topics (feed-ros, watch only) ([`crate::views_ros::Attached`], `--views` only; 5 s after the last browser lets go, dropped) |
//! | selected | sub | a second node `web_watch`: the page's own listener (panel-feed's [`RosSource::watch_only`]): the CAR, HOPS, NODES, ROS and Parts tabs' topics, and the graph once a second |
//! | the Monitor open | sub | the Monitor's topics on `web_cars` ([`crate::monitor_ros`]; 10 s after the last ask, dropped) |
//! | never | pub, calls, serves | **nothing**: no publisher, no client, no service, no rosout, no parameter services |
//!
//! On the real car's domain (42) every subscription is best-effort; on a virtual car's the
//! latched ones are reliable (as the world sim's plan), and its camera pictures (on this
//! computer only: LOCALHOST). "Selected": a browser asked for this
//! car (its socket, or its snapshot) in the last [`KEEP`]; then dropped.
//!
//! Nothing here can drive or swap: the type has no such switch, and the snapshots it makes
//! say so (the Drive tab off, the Parts tab without buttons).

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};

use anyhow::{anyhow, Context as _, Result};
use panel_core::{config::PanelConfig, state::PanelState, vehicle::Vehicle};
use panel_feed::{ros::RosSource, source::DataSource as _};
use rclrs::{
    Context, CreateBasicExecutor as _, IntoPrimitiveOptions as _, Node, QoSProfile, SpinOptions,
    Subscription,
};
use ros_env::{
    aav_interfaces::msg::{CarInfo, Parts},
    diagnostic_msgs::msg::DiagnosticStatus,
    nav_msgs::msg::Odometry,
};
use world_core::{
    cars::Kind,
    guard::{self, Plan, When},
};

use crate::{
    contract::Contract,
    drive::WebDrive,
    feed::{self, TabsInput},
    monitor::{self, Monitor},
    monitor_ros, nodes,
    parts::{PartsNews, PartsTab},
    parts_ros::{self, SharedCars},
    snapshot::PageCar,
    views::Views,
    views_ros, Latest, OtherCar, Wanted,
};

/// How long a car stays selected after the last browser asked for it.
pub const KEEP: Duration = Duration::from_secs(10);
/// How often a selected car's snapshot is made (as the page's own).
const EVERY: Duration = Duration::from_millis(200);
/// How long one spin waits before looking at the stop flag.
const SPIN: Duration = Duration::from_millis(100);
/// The listed car's node.
pub const CARS_NODE: &str = "web_cars";
/// The selected car's listener (panel-feed's).
pub const WATCH_NODE: &str = "web_watch";

/// One domain, its plan and its context: opened before anything else starts ROS.
pub struct Opened {
    pub plan: Plan,
    context: Context,
}

/// Opens a watch-only context on each domain (42, 61-80 only: [`Plan::watch_only`]).
/// Call it before the page's own nodes and before tokio: world-ros sets the discovery
/// range in the process's environment while each context starts.
pub fn open(domains: &[u8]) -> Result<Vec<Opened>> {
    domains
        .iter()
        .map(|&d| {
            let plan = Plan::watch_only(d).map_err(|e| anyhow!("--domains: {e}"))?;
            open_plan(plan)
        })
        .collect()
}

/// A context from any watch-only plan (the tests: the real car's rules on a test domain).
pub fn open_plan(plan: Plan) -> Result<Opened> {
    plan.check().map_err(|e| anyhow!("{e}"))?;
    if plan.writes() {
        return Err(anyhow!("domain {}: a plan that writes", plan.domain));
    }
    let context = world_ros::open_context(&plan)
        .with_context(|| format!("domain {}: the context", plan.domain))?;
    Ok(Opened { plan, context })
}

/// A topic's QoS from the plan; the plan must have it.
fn qos(plan: &Plan, topic: &'static str) -> QoSProfile {
    world_ros::qos(plan, topic).unwrap_or_else(|| {
        // Never: every topic asked for here is in the plan (a test). Best-effort, depth 1.
        QoSProfile::topics_default().keep_last(1).best_effort()
    })
}

/// What a selected car runs: its views' subscriptions and its tabs' listener.
struct Selected {
    _views: Option<views_ros::Kept>,
    /// The attached subscriptions, made and dropped as browsers attach (`--views` only).
    attached: Option<views_ros::Attached>,
    /// When they were last looked at.
    kept_at: Instant,
    ros: RosSource,
    config: PanelConfig,
    state: PanelState,
    watched: Vec<(String, bool)>,
    next: Instant,
}

/// One other domain, running: the server reads `latest` and `door`.
struct Link {
    plan: Plan,
    context: Context,
    node: Node,
    hub: Option<Arc<Mutex<Views>>>,
    parts: Arc<Mutex<PartsNews>>,
    contract: Contract,
    profile: &'static str,
    latest: Latest,
    wanted: Wanted,
    /// The Monitor (the Car tab) and its subscriptions on `node`, made while it is open.
    monitor: monitor::Shared,
    monitor_subs: monitor_ros::Keeper,
    _listed: (
        Subscription<CarInfo>,
        Subscription<Parts>,
        Subscription<Odometry>,
        Subscription<DiagnosticStatus>,
    ),
}

/// Starts one domain: its node `web_cars` (the listed car), and a thread that starts and
/// drops the selected car's subscriptions as browsers ask, and makes its snapshots.
pub fn start(
    opened: Opened,
    cars: SharedCars,
    views: bool,
    contract: Contract,
    stop: Arc<AtomicBool>,
) -> Result<OtherCar> {
    let Opened { plan, context } = opened;
    let domain = plan.domain;
    let mut executor = context.create_basic_executor();
    let node = world_ros::plan_node(&executor, &plan, CARS_NODE)
        .with_context(|| format!("domain {domain}: the node"))?;
    let hub = views.then(|| Arc::new(Mutex::new(Views::new())));
    let parts: Arc<Mutex<PartsNews>> = Arc::default();
    let car = {
        let (cars, parts) = (Arc::clone(&cars), Arc::clone(&parts));
        node.create_subscription(guard::CAR.qos(qos(&plan, guard::CAR)), move |m: CarInfo| {
            parts_ros::hear_car(&cars, domain, &m);
            parts.lock().unwrap_or_else(PoisonError::into_inner).car = Some((m.name, m.kind));
        })?
    };
    let slots = {
        let (cars, parts) = (Arc::clone(&cars), Arc::clone(&parts));
        node.create_subscription(
            guard::PARTS.qos(qos(&plan, guard::PARTS)),
            move |m: Parts| {
                cars.lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .hear_parts(domain, parts_ros::world_parts(&m));
                parts.lock().unwrap_or_else(PoisonError::into_inner).slots =
                    Some(parts_ros::slot_rows(&m));
            },
        )?
    };
    let pose = {
        let (cars, hub) = (Arc::clone(&cars), hub.clone());
        node.create_subscription(
            guard::POSE.qos(qos(&plan, guard::POSE)),
            move |m: Odometry| {
                let now = Instant::now();
                cars.lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .hear_pose(domain, now);
                if let Some(hub) = &hub {
                    hub.lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .hear(views_ros::global_pose(&m), now);
                }
            },
        )?
    };
    let algorithms = {
        let parts = Arc::clone(&parts);
        node.create_subscription(
            guard::ALGORITHMS.qos(qos(&plan, guard::ALGORITHMS)),
            move |m: DiagnosticStatus| {
                parts
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .algorithms = parts_ros::algorithm_rows(&m);
            },
        )?
    };
    let profile = if Kind::of_domain(domain) == Some(Kind::Real) {
        "car"
    } else {
        "virtual"
    };
    let link = Link {
        plan,
        context,
        node,
        hub,
        parts,
        contract,
        profile,
        latest: Arc::new(std::sync::RwLock::new(Arc::new("{}".to_owned()))),
        wanted: Arc::default(),
        monitor: Monitor::shared(),
        monitor_subs: monitor_ros::Keeper::new(if Kind::of_domain(domain) == Some(Kind::Real) {
            views_ros::Cameras::Preview
        } else {
            views_ros::Cameras::Raw
        }),
        _listed: (car, slots, pose, algorithms),
    };
    let other = OtherCar {
        latest: Arc::clone(&link.latest),
        door: link
            .hub
            .as_ref()
            .map(|h| h.lock().unwrap_or_else(PoisonError::into_inner).door()),
        wanted: Arc::clone(&link.wanted),
        monitor: Arc::clone(&link.monitor),
    };
    let spin_stop = Arc::clone(&stop);
    thread::Builder::new()
        .name(format!("ros-{domain}"))
        .spawn(move || {
            while !spin_stop.load(Ordering::SeqCst) {
                let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            }
        })?;
    thread::Builder::new()
        .name(format!("car-{domain}"))
        .spawn(move || link.run(&stop))?;
    Ok(other)
}

impl Link {
    /// Until `stop`: the selected car's parts started when asked for, dropped [`KEEP`]
    /// after the last ask; its snapshots made while it runs.
    fn run(mut self, stop: &AtomicBool) {
        let mut selected: Option<Selected> = None;
        while !stop.load(Ordering::SeqCst) {
            let now = Instant::now();
            // The Monitor's subscriptions, while a browser has it open (best-effort).
            if let Err(e) = self.monitor_subs.follow(&self.node, &self.monitor, now) {
                eprintln!("aav_web: domain {}: the Monitor: {e:#}", self.plan.domain);
            }
            let asked = self
                .wanted
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .is_some_and(|t| now.saturating_duration_since(t) < KEEP);
            match (&mut selected, asked) {
                (None, true) => match self.select() {
                    Ok(s) => selected = Some(s),
                    Err(e) => {
                        eprintln!("aav_web: domain {}: {e:#}", self.plan.domain);
                        // Asked again only after the browser asks again.
                        *self.wanted.lock().unwrap_or_else(PoisonError::into_inner) = None;
                    }
                },
                (Some(_), false) => {
                    selected = None;
                    feed::publish(&self.latest, "{}".to_owned());
                }
                (Some(s), true) => self.tick(s, now),
                (None, false) => {}
            }
            thread::sleep(if selected.is_some() {
                Duration::from_millis(5)
            } else {
                Duration::from_millis(100)
            });
        }
    }

    /// The selected car's parts: its views' subscriptions and the tabs' listener.
    fn select(&mut self) -> Result<Selected> {
        let views = match &self.hub {
            Some(hub) => {
                let plan = &self.plan;
                let qos = |topic: &'static str| qos(plan, topic);
                let entities = plan
                    .held(When::Selected)
                    .any(|s| s.topic == guard::ENTITIES);
                Some(views_ros::subscribe(
                    &self.node, &qos, hub, false, entities,
                )?)
            }
            None => None,
        };
        let attached = match &self.hub {
            Some(_) => {
                let cameras = if self.plan.kind == Kind::Real {
                    views_ros::Cameras::Preview
                } else {
                    views_ros::Cameras::Raw
                };
                let rules = feed_ros::Rules::WatchOnly {
                    reliable_latched: self.plan.kind == Kind::Virtual,
                };
                Some(views_ros::Attached::new(
                    cameras,
                    rules,
                    qos(&self.plan, guard::VOXELS),
                )?)
            }
            None => None,
        };
        let watched = nodes::watch_list(&self.contract, self.profile);
        let (ros, config) = RosSource::watch_only(
            self.context.clone(),
            PanelConfig::default(),
            WATCH_NODE,
            feed::watch_of(&watched),
            self.plan.kind == Kind::Virtual,
        )?;
        let mut state = PanelState::new(config.stale_after());
        state
            .graphs
            .set_frame_steering_sign(config.frame_steering_sign);
        Ok(Selected {
            _views: views,
            attached,
            kept_at: Instant::now(),
            ros,
            config,
            state,
            watched,
            next: Instant::now(),
        })
    }

    /// The listener's news into the tabs' state; a snapshot every [`EVERY`]; the attached
    /// subscriptions as browsers ask, every [`views_ros::KEEP_EVERY`].
    fn tick(&self, s: &mut Selected, now: Instant) {
        if now.saturating_duration_since(s.kept_at) >= views_ros::KEEP_EVERY {
            s.kept_at = now;
            if let (Some(hub), Some(attached)) = (&self.hub, s.attached.as_mut()) {
                let wants = hub
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .wants(now);
                if let Err(e) = attached.follow(&self.node, hub, &wants) {
                    eprintln!("aav_web: domain {}: attached: {e:#}", self.plan.domain);
                }
                hub.lock().unwrap_or_else(PoisonError::into_inner).tick(now);
            }
        }
        for update in s.ros.drain(now) {
            s.state.apply(update, now);
        }
        if now < s.next {
            return;
        }
        s.next = now + EVERY;
        let domain = self.plan.domain;
        let mut drive = WebDrive::new(false, &s.config, &Vehicle::default()).view();
        drive.why = format!(
            "watch only: the car on domain {domain} is another car's; the Drive tab drives \
             only this page's own car"
        );
        let mut parts = {
            let news = self.parts.lock().unwrap_or_else(PoisonError::into_inner);
            PartsTab::new(false).view(&news, s.state.kind())
        };
        parts.buttons = false;
        parts.why = format!(
            "watch only: the car on domain {domain} is another car's; swaps only on this \
             page's own car"
        );
        let tabs = TabsInput {
            state: &s.state,
            config: &s.config,
            contract: &self.contract,
            profile: self.profile,
            watched: &s.watched,
            ros: &s.ros,
            drive,
            parts,
            car: PageCar {
                id: domain.to_string(),
                domain,
                own: false,
            },
            // The Lab is only ever the page's own car's.
            lab: None,
            monitor: None,
            places: None,
        };
        if let Some(json) = feed::tabs_json(tabs, now) {
            feed::publish(&self.latest, json);
        }
    }
}

#[cfg(test)]
mod tests {
    //! The watch-only guard in ROS itself (the design's step 2, R8; step 4): a context made
    //! from a watch-only plan with the real car's rules, selected (its views and its tabs'
    //! listener on) and attached (the voxels, the lidar, a camera, the info pages' topics),
    //! has no publisher, no service and only best-effort subscriptions; a pose there reaches
    //! its frames within 2 s; 5 s after the last browser detaches, the lidar is dropped.
    //!
    //! Runs on `ROS_DOMAIN_ID`, a test domain kept on this computer, never 42. colcon runs
    //! it (`ros/hud/aav_hud/test/test_web_guard.py`); by hand:
    //!
    //! ```text
    //! ROS_DOMAIN_ID=151 tools/ros.sh --local python3 -m pytest ros/hud/aav_hud/test/test_web_guard.py
    //! ```

    use super::*;
    use rclrs::{InitOptions, QoSReliabilityPolicy};
    use world_core::guard::Discovery;

    fn test_domain() -> Option<u8> {
        std::env::var("ROS_DOMAIN_ID")
            .ok()
            .and_then(|d| d.parse::<u8>().ok())
            .filter(|d| *d != world_core::cars::REAL_DOMAIN)
    }

    /// Waits for `f` to be true, at most `within`.
    fn eventually(within: Duration, mut f: impl FnMut() -> bool) -> bool {
        let deadline = Instant::now() + within;
        while Instant::now() < deadline {
            if f() {
                return true;
            }
            thread::sleep(Duration::from_millis(50));
        }
        f()
    }

    #[test]
    fn watch_only_guard_nothing_written_and_a_pose_within_2_s() {
        let Some(domain) = test_domain() else {
            eprintln!("skipped: set ROS_DOMAIN_ID to a test domain (not 42)");
            return;
        };
        let plan = Plan::watch_only_for_kind(Kind::Real, domain, Discovery::Localhost);
        let opened = open_plan(plan).expect("the context opens");
        let cars: SharedCars = Arc::new(Mutex::new(crate::cars::Cars::new(0, &[domain])));
        let stop = Arc::new(AtomicBool::new(false));
        let contract = Contract::from_yaml(crate::CONTRACT).expect("the contract");
        let other = start(opened, Arc::clone(&cars), true, contract, Arc::clone(&stop))
            .expect("the domain starts");
        // A browser selects it: the views' subscriptions and the tabs' listener start. It
        // attaches and asks for a camera: the attached subscriptions start too.
        *other.wanted.lock().unwrap() = Some(Instant::now());
        let door = other.door.clone().expect("--views: a door");
        let mut attachment = door.attach();
        attachment.set_cameras(vec!["front_left".into()], Instant::now());

        // A talker of the test's own, in its own context on the same domain.
        let talker_context = Context::new(
            std::iter::empty::<String>(),
            InitOptions::new().with_domain_id(Some(usize::from(domain))),
        )
        .expect("the talker's context");
        let executor = talker_context.create_basic_executor();
        let talker = executor
            .create_node("web_guard_talker")
            .expect("the talker");
        let poses = talker
            .create_publisher::<Odometry>(guard::POSE)
            .expect("its publisher");

        // Every node of ours on the graph, as the talker sees it.
        let ours = [CARS_NODE, WATCH_NODE];
        let topics_of = |node: &str| {
            talker
                .get_subscription_names_and_types_by_node(node, "/")
                .unwrap_or_default()
        };
        assert!(
            eventually(Duration::from_secs(10), || ours
                .iter()
                .all(|n| !topics_of(n).is_empty())),
            "both nodes subscribe: {:?}",
            ours.map(topics_of)
        );
        // The views' selected and attached topics are there too: the lidar, the voxels, the
        // camera asked for (the real car's preview), the info pages' (/rosout, /tf...).
        let attached_topics = [
            guard::CAR,
            guard::POSE,
            guard::PATH,
            guard::THINGS,
            guard::VOXELS,
            guard::LIDAR,
            "/perception/camera/front_left/preview/compressed",
            "/rosout",
            "/tf_static",
            "/vehicle/status",
        ];
        assert!(
            eventually(Duration::from_secs(10), || {
                let t = topics_of(CARS_NODE);
                attached_topics.iter().all(|n| t.contains_key(*n))
            }),
            "attached: {:?}",
            topics_of(CARS_NODE)
        );
        let cars_topics = topics_of(CARS_NODE);
        for t in [
            "/vehicle/sim/truth",
            "/map",
            "/vehicle/sim/chase_camera/image_raw",
        ] {
            assert!(
                !cars_topics.contains_key(t),
                "{t} isn't the wire's: {cars_topics:?}"
            );
        }
        for node in ours {
            let publishers = talker
                .get_publisher_names_and_types_by_node(node, "/")
                .expect("its publishers");
            assert!(publishers.is_empty(), "{node} publishes {publishers:?}");
            let services = talker
                .get_service_names_and_types_by_node(node, "/")
                .expect("its services");
            assert!(services.is_empty(), "{node} serves {services:?}");
            let clients = talker
                .get_client_names_and_types_by_node(node, "/")
                .expect("its clients");
            assert!(clients.is_empty(), "{node} calls {clients:?}");
            for topic in topics_of(node).keys() {
                for info in talker
                    .get_subscriptions_info_by_topic(topic)
                    .unwrap_or_default()
                    .into_iter()
                    .filter(|i| i.node_name == node)
                {
                    assert_eq!(
                        info.qos_profile.reliability,
                        QoSReliabilityPolicy::BestEffort,
                        "{node} {topic}"
                    );
                }
            }
        }

        // A pose there reaches the car's frames within 2 s.
        let door = other.door.clone().expect("--views: a door");
        let (_, mut rx) = door.open();
        let sent = Instant::now();
        let got = eventually(Duration::from_secs(2), || {
            let mut m = Odometry::default();
            m.pose.pose.position.x = 12.5;
            m.pose.pose.orientation.w = 1.0;
            let _ = poses.publish(&m);
            matches!(rx.try_recv(), Ok(views_wire::Wire::Text(t)) if t.contains("\"t\":\"pose\""))
        });
        assert!(
            got,
            "no pose frame {:?} after the first pose",
            sent.elapsed()
        );

        // The last browser detaches: 5 s later the lidar and the camera are dropped, while
        // the car stays selected (its pose, its plan).
        drop(attachment);
        let gone = Instant::now();
        assert!(
            eventually(Duration::from_secs(9), || {
                *other.wanted.lock().unwrap() = Some(Instant::now());
                let t = topics_of(CARS_NODE);
                !t.contains_key(guard::LIDAR)
                    && !t.contains_key("/perception/camera/front_left/preview/compressed")
            }),
            "the lidar still held {:?} after the last detach",
            gone.elapsed()
        );
        assert!(
            gone.elapsed() >= Duration::from_secs(4),
            "dropped after {:?}: not before 5 s",
            gone.elapsed()
        );
        let left = topics_of(CARS_NODE);
        assert!(left.contains_key(guard::PATH), "still selected: {left:?}");

        stop.store(true, Ordering::SeqCst);
        // Its threads let go of their nodes and the context before the test ends: rcl
        // tearing down under a thread still spinning ends the process badly.
        drop((other, door));
        thread::sleep(Duration::from_millis(500));
        let _ = cars;
    }
}
