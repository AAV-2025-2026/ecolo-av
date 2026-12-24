//! street_router: a street route from the car to a destination, for the navigator
//! (docs/routes.md), in Rust. The Python node's port (`street_router.py`, tag
//! `save/street-router-py-2026-12-17`), with its node name, parameters, topics, QoS,
//! service, calls and status words.
//!
//! A route is only a suggestion: the navigator still plans and drives each step on its own
//! costmaps, and twist_mux, ego, the sensor watchdog and the spine stay in charge. Nothing
//! goes to the navigator unless someone asks (the follow service), or follow_at_once.
//!
//! Subscribes  /localization/gps/fix            sensor_msgs/NavSatFix, best effort: where
//!                                              the car is (fix_topic)
//!             /drivers/nav/route/destination   geographic_msgs/GeoPointStamped: where to go
//!             /drivers/nav/route/goal          geometry_msgs/PoseStamped, map frame (to
//!                                              lat/lon by /toLL)
//!             /drivers/nav/route/place         std_msgs/String: a place's name (campus)
//! Publishes   /drivers/nav/route/waypoints     geographic_msgs/GeoPath, latched
//!             /drivers/nav/route/path          nav_msgs/Path, map frame, latched
//!             /drivers/nav/route/status        std_msgs/String, latched: the length and
//!                                              time, or why there's no route
//! Serves      /drivers/nav/route/follow        std_srvs/Trigger: send the waypoints on
//! Calls       the router over HTTP (router_url; not for campus), /fromLL, /toLL
//!             (navsat_transform), /follow_gps_waypoints (nav2_msgs FollowGPSWaypoints:
//!             our navigator, under Nav2's name), only on follow
//! Parameters  router, router_url, costing, timeout, tolerance, min_spacing, max_spacing,
//!             max_length, fix_max_age, map_frame, follow_at_once, fix_topic, site_file,
//!             root, speed (config/street_router.yaml)
//!
//! A worker thread plans one route at a time (the router's HTTP and the /fromLL calls
//! block it, not the executor); a destination that comes meanwhile is refused, as before.
//! The logic is route-core's, checked against the Python modules' answers.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/street_router/health (DiagnosticArray, 1 Hz).

use std::{
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

use anyhow::{bail, Context as _, Result};
use futures::{
    executor::block_on,
    future::{self, Either},
};
use rclrs::*;
use ros_env::geographic_msgs::msg::{GeoPath, GeoPointStamped, GeoPose, GeoPoseStamped};
use ros_env::geometry_msgs::msg::PoseStamped;
use ros_env::nav2_msgs::action::{FollowGPSWaypoints, FollowGPSWaypoints_Goal};
use ros_env::nav_msgs::msg::Path as PathMsg;
use ros_env::robot_localization::srv::{
    FromLL, FromLL_Request, FromLL_Response, ToLL, ToLL_Request, ToLL_Response,
};
use ros_env::sensor_msgs::msg::NavSatFix;
use ros_env::std_msgs::msg::String as StringMsg;
use ros_env::std_srvs::srv::{Trigger_Request, Trigger_Response};
use route_core::{
    campus::Campus,
    geo::{self, LatLon, Waypoint},
    osrm::{self, Router, StreetRoute, PRECISION},
    RouteError,
};
use serde_json::Value;
use watch_rclrs::Watch;

/// Our navigator's GPS waypoints action, under Nav2's name.
const FOLLOW_GPS: &str = "/follow_gps_waypoints";
/// s to wait for /fromLL, /toLL and the navigator.
const SERVICE_WAIT: Duration = Duration::from_secs(1);
/// m: the drawn route cuts corners by at most this.
const PATH_TOLERANCE: f64 = 0.5;
/// NavSatStatus.STATUS_NO_FIX.
const STATUS_NO_FIX: i8 = -1;

/// Where the routes come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Source {
    Streets(Router),
    Campus,
}

/// The parameters, read once.
struct Settings {
    source: Source,
    router_name: String,
    router_url: String,
    costing: String,
    timeout: f64,
    tolerance: f64,
    min_spacing: f64,
    max_spacing: f64,
    max_length: f64,
    fix_max_age: f64,
    map_frame: String,
    follow_at_once: bool,
    fix_topic: String,
    site_file: String,
    root: String,
    speed: f64,
}

/// What the worker is asked.
enum Job {
    /// To a lat/lon, with the place's name if one was asked.
    To(LatLon, Option<String>),
    /// To a map point (x, y): /toLL first.
    MapPoint(f64, f64),
}

/// Everything the callbacks and the worker share.
struct Shared {
    node: Node,
    settings: Settings,
    campus: Option<Campus>,
    fix: Mutex<Option<(f64, f64, i64)>>,
    route: Mutex<Vec<Waypoint>>,
    busy: AtomicBool,
    waypoints_pub: Publisher<GeoPath>,
    path_pub: Publisher<PathMsg>,
    status_pub: Publisher<StringMsg>,
    from_ll: Client<FromLL>,
    to_ll: Client<ToLL>,
    nav: ActionClient<FollowGPSWaypoints>,
}

impl Shared {
    /// Logs a line and publishes it as the status.
    fn say(&self, text: &str, error: bool) {
        if error {
            log_warn!(self.node.logger(), "{text}");
        } else {
            log_info!(self.node.logger(), "{text}");
        }
        let _ = self.status_pub.publish(StringMsg { data: text.into() });
    }

    fn now(&self) -> (i64, ros_env::builtin_interfaces::msg::Time) {
        let now = self.node.get_clock().now();
        (now.nsec, now.to_ros_msg().unwrap_or_default())
    }

    /// The car's fix, if it is no older than fix_max_age.
    fn car(&self) -> Option<LatLon> {
        let fix = *self.fix.lock().ok()?;
        let (lat, lon, at) = fix?;
        let age = (self.now().0 - at) as f64 * 1e-9;
        (age <= self.settings.fix_max_age).then_some((lat, lon))
    }

    /// Hands a job to the worker, unless it is busy.
    fn ask(&self, jobs: &mpsc::Sender<Job>, job: Job) {
        if self.busy.swap(true, Ordering::SeqCst) {
            self.say(
                "still working on the last destination: this one is ignored",
                true,
            );
            return;
        }
        if jobs.send(job).is_err() {
            self.busy.store(false, Ordering::SeqCst);
        }
    }
}

/// Waits up to SERVICE_WAIT for `ready`.
fn wait_for(ready: impl Fn() -> bool) -> bool {
    let end = Instant::now() + SERVICE_WAIT;
    loop {
        if ready() {
            return true;
        }
        if Instant::now() >= end {
            return false;
        }
        thread::sleep(Duration::from_millis(20));
    }
}

/// A promise's answer, or None after SERVICE_WAIT (blocks this thread, not the executor).
fn answer<T>(promise: Promise<T>) -> Option<T> {
    let (tx, rx) = futures::channel::oneshot::channel::<()>();
    thread::spawn(move || {
        thread::sleep(SERVICE_WAIT);
        let _ = tx.send(());
    });
    match block_on(future::select(promise, rx)) {
        Either::Left((Ok(answer), _)) => Some(answer),
        _ => None,
    }
}

fn geo_pose(w: &Waypoint) -> GeoPose {
    let mut pose = GeoPose::default();
    pose.position.latitude = w.lat;
    pose.position.longitude = w.lon;
    // 0, not NaN, which would spoil /fromLL's answer.
    pose.position.altitude = 0.0;
    let [x, y, z, q] = geo::quaternion(w.yaw);
    (pose.orientation.x, pose.orientation.y) = (x, y);
    (pose.orientation.z, pose.orientation.w) = (z, q);
    pose
}

/// Asks the street router over HTTP; its answer as JSON.
fn ask_router(s: &Settings, req: &osrm::Request) -> Result<Value, RouteError> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(Duration::from_secs_f64(s.timeout.max(0.001))))
        .http_status_as_error(false)
        .build()
        .into();
    let sent = match &req.body {
        Some(body) => agent
            .post(&req.url)
            .header("Content-Type", "application/json")
            .send(body.to_string()),
        None => agent.get(&req.url).call(),
    };
    let mut response = sent.map_err(|e| {
        RouteError(format!(
            "no router at {} ({e}): start it with pixi run -e routes router",
            s.router_url
        ))
    })?;
    let status = response.status().as_u16();
    let text = response
        .body_mut()
        .read_to_string()
        .map_err(|e| RouteError(e.to_string()))?;
    match serde_json::from_str::<Value>(&text) {
        Ok(v) => Ok(v),
        // Valhalla and OSRM say why in a JSON body, with a 400.
        Err(_) if status >= 400 => Err(RouteError(format!("the router answered HTTP {status}"))),
        Err(e) => Err(RouteError(e.to_string())),
    }
}

/// The worker: one job at a time.
fn work(shared: &Shared, job: Job) {
    let (destination, name) = match job {
        Job::To(ll, name) => (ll, name),
        Job::MapPoint(x, y) => {
            if !wait_for(|| shared.to_ll.service_is_ready().unwrap_or(false)) {
                shared.say(
                    "no route: nobody serves /toLL (is navsat_transform running?)",
                    true,
                );
                return;
            }
            let mut req = ToLL_Request::default();
            req.map_point.x = x;
            req.map_point.y = y;
            let reply: Option<ToLL_Response> = shared.to_ll.call(&req).ok().and_then(answer);
            let Some(reply) = reply else {
                shared.say("no route: /toLL did not answer", true);
                return;
            };
            ((reply.ll_point.latitude, reply.ll_point.longitude), None)
        }
    };
    plan(shared, destination, name.as_deref());
}

fn route_to(
    shared: &Shared,
    start: LatLon,
    destination: LatLon,
) -> Result<StreetRoute, RouteError> {
    let s = &shared.settings;
    let route = match s.source {
        Source::Campus => match &shared.campus {
            Some(campus) => campus.route(start, destination, s.speed)?,
            None => return Err(RouteError("no campus graph (pixi run campus)".into())),
        },
        Source::Streets(router) => {
            let req = osrm::request(router, &s.router_url, start, destination, &s.costing)?;
            osrm::parse_response(&ask_router(s, &req)?, PRECISION)?
        }
    };
    if route.length > s.max_length {
        return Err(RouteError(format!(
            "{:.0} m is longer than max_length ({:.0} m)",
            route.length, s.max_length
        )));
    }
    Ok(route)
}

fn plan(shared: &Shared, destination: LatLon, name: Option<&str>) {
    let s = &shared.settings;
    let Some(start) = shared.car() else {
        shared.say("no route: no recent GPS fix for the car", true);
        return;
    };
    let made = route_to(shared, start, destination).and_then(|route| {
        let w = osrm::waypoints(&route.points, s.tolerance, s.min_spacing, s.max_spacing)?;
        Ok((route, w))
    });
    let (route, waypoints) = match made {
        Ok(made) => made,
        Err(e) => {
            shared.say(&format!("no route: {e}"), true);
            return;
        }
    };
    if let Ok(mut r) = shared.route.lock() {
        r.clone_from(&waypoints);
    }
    let (_, stamp) = shared.now();
    let mut path = GeoPath::default();
    path.header.stamp = stamp;
    path.poses = waypoints
        .iter()
        .map(|w| GeoPoseStamped {
            header: path.header.clone(),
            pose: geo_pose(w),
        })
        .collect();
    let _ = shared.waypoints_pub.publish(path);

    let drawn = map_path(shared, &route.points);
    let mut text = match s.source {
        Source::Campus => osrm::summary(
            &route,
            waypoints.len(),
            &format!("this car at {} m/s", route_core::py_g(s.speed)),
        ),
        Source::Streets(_) => osrm::summary(&route, waypoints.len(), "a normal car"),
    };
    if let Some(name) = name {
        text = format!("to {name}: {text}");
    }
    match drawn {
        None => text.push_str("; no map-frame path (nobody serves /fromLL)"),
        Some(path) => {
            let _ = shared.path_pub.publish(path);
        }
    }
    shared.say(&text, false);
    if s.follow_at_once {
        send_to_navigator(shared);
    }
}

/// The route in the map frame, through /fromLL; None if nobody serves it.
fn map_path(shared: &Shared, points: &[LatLon]) -> Option<PathMsg> {
    if !wait_for(|| shared.from_ll.service_is_ready().unwrap_or(false)) {
        return None;
    }
    let points = geo::simplify(points, PATH_TOLERANCE);
    let mut msg = PathMsg::default();
    msg.header.stamp = shared.now().1;
    msg.header.frame_id.clone_from(&shared.settings.map_frame);
    for (&(lat, lon), yaw) in points.iter().zip(geo::headings(&points)) {
        let mut req = FromLL_Request::default();
        req.ll_point.latitude = lat;
        req.ll_point.longitude = lon;
        let reply: FromLL_Response = shared.from_ll.call(&req).ok().and_then(answer)?;
        let mut pose = PoseStamped {
            header: msg.header.clone(),
            ..Default::default()
        };
        pose.pose.position.x = reply.map_point.x;
        pose.pose.position.y = reply.map_point.y;
        let [_, _, z, w] = geo::quaternion(yaw);
        (pose.pose.orientation.z, pose.pose.orientation.w) = (z, w);
        msg.poses.push(pose);
    }
    Some(msg)
}

/// Sends the newest route to the navigator: (sent, what happened).
fn send_to_navigator(shared: &Shared) -> (bool, String) {
    let route = shared.route.lock().map(|r| r.clone()).unwrap_or_default();
    if route.is_empty() {
        return (false, "no route yet".into());
    }
    if !wait_for(|| shared.nav.server_is_available().unwrap_or(false)) {
        shared.say(
            &format!("Nav2 is not running: nobody serves {FOLLOW_GPS}"),
            true,
        );
        return (false, "Nav2 is not running".into());
    }
    let goal = FollowGPSWaypoints_Goal {
        gps_poses: route.iter().map(geo_pose).collect(),
        ..Default::default()
    };
    let requested = shared.nav.request_goal(goal);
    log_info!(
        shared.node.logger(),
        "route sent to Nav2: {} GPS waypoints",
        route.len()
    );
    // Hear whether it was taken, off the executor's thread.
    let status = shared.status_pub.clone();
    let logger = shared.node.logger().clone();
    thread::spawn(move || {
        if block_on(requested).is_none() {
            log_warn!(&logger, "Nav2 refused the route");
            let _ = status.publish(StringMsg {
                data: "Nav2 refused the route".into(),
            });
        }
    });
    (true, format!("{} GPS waypoints sent to Nav2", route.len()))
}

fn settings(node: &Node) -> Result<(Settings, Vec<Box<dyn std::any::Any>>)> {
    let mut keep: Vec<Box<dyn std::any::Any>> = Vec::new();
    let mut text = |name: &str, default: &str| -> Result<String> {
        let p: ReadOnlyParameter<Arc<str>> = node
            .declare_parameter(name)
            .default(default.into())
            .read_only()?;
        let v = p.get().to_string();
        keep.push(Box::new(p));
        Ok(v)
    };
    let router_name = text("router", "valhalla")?;
    let router_url = text("router_url", "http://127.0.0.1:8002")?;
    let costing = text("costing", "auto")?;
    let map_frame = text("map_frame", "map")?;
    let fix_topic = text("fix_topic", "/localization/gps/fix")?;
    let site_file = text("site_file", "")?;
    let root = text("root", ".")?;
    let mut number = |name: &str, default: f64| -> Result<f64> {
        let p: ReadOnlyParameter<f64> =
            node.declare_parameter(name).default(default).read_only()?;
        let v = p.get();
        keep.push(Box::new(p));
        Ok(v)
    };
    let (timeout, tolerance) = (number("timeout", 5.0)?, number("tolerance", 1.0)?);
    let (min_spacing, max_spacing) = (number("min_spacing", 10.0)?, number("max_spacing", 30.0)?);
    let (max_length, fix_max_age) = (number("max_length", 3000.0)?, number("fix_max_age", 2.0)?);
    let speed = number("speed", 1.0)?;
    let follow: ReadOnlyParameter<bool> = node
        .declare_parameter("follow_at_once")
        .default(false)
        .read_only()?;
    let follow_at_once = follow.get();
    keep.push(Box::new(follow));
    let source = match router_name.as_str() {
        "campus" => Source::Campus,
        name => match Router::from_name(name) {
            Some(r) => Source::Streets(r),
            None => bail!("router must be one of ('valhalla', 'osrm', 'campus')"),
        },
    };
    Ok((
        Settings {
            source,
            router_name,
            router_url,
            costing,
            timeout,
            tolerance,
            min_spacing,
            max_spacing,
            max_length,
            fix_max_age,
            map_frame,
            follow_at_once,
            fix_topic,
            site_file,
            root,
            speed,
        },
        keep,
    ))
}

/// This package's config/campus_site.yaml, found on AMENT_PREFIX_PATH.
fn default_site() -> PathBuf {
    std::env::var("AMENT_PREFIX_PATH")
        .unwrap_or_default()
        .split(':')
        .map(|p| PathBuf::from(p).join("share/aav_routes/config/campus_site.yaml"))
        .find(|p| p.exists())
        .unwrap_or_else(|| PathBuf::from("config/campus_site.yaml"))
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("street_router")?;
    let (settings, _params) = settings(&node)?;
    let watch = Watch::new(&node)?;

    let mut campus = None;
    let mut campus_error = None;
    if settings.source == Source::Campus {
        let site = if settings.site_file.is_empty() {
            default_site()
        } else {
            PathBuf::from(&settings.site_file)
        };
        match Campus::load(&site, &PathBuf::from(&settings.root)) {
            Ok(c) => campus = Some(c),
            Err(e) => campus_error = Some(e),
        }
    }
    if let Some(e) = &campus_error {
        log_error!(node.logger(), "no campus graph: {e}");
    }

    let latched = |topic: &'static str| topic.keep_last(1).reliable().transient_local();
    let shared = Arc::new(Shared {
        waypoints_pub: node.create_publisher(latched("/drivers/nav/route/waypoints"))?,
        path_pub: node.create_publisher(latched("/drivers/nav/route/path"))?,
        status_pub: node.create_publisher(latched("/drivers/nav/route/status"))?,
        from_ll: node.create_client::<FromLL>("/fromLL")?,
        to_ll: node.create_client::<ToLL>("/toLL")?,
        nav: node.create_action_client::<FollowGPSWaypoints>(FOLLOW_GPS)?,
        node: Arc::clone(&node),
        campus,
        fix: Mutex::new(None),
        route: Mutex::new(Vec::new()),
        busy: AtomicBool::new(false),
        settings,
    });

    let (jobs, inbox) = mpsc::channel::<Job>();
    let worker = {
        let shared = Arc::clone(&shared);
        thread::spawn(move || {
            for job in inbox {
                work(&shared, job);
                shared.busy.store(false, Ordering::SeqCst);
            }
        })
    };

    let s = &shared.settings;
    match (s.source, &shared.campus) {
        (Source::Streets(_), _) => shared.say(
            &format!(
                "no route yet: waiting for a destination ({} at {})",
                s.router_name, s.router_url
            ),
            false,
        ),
        (Source::Campus, None) => shared.say(
            "no campus graph: is maps/osm/carleton.osm there (pixi run campus)?",
            true,
        ),
        (Source::Campus, Some(c)) => shared.say(
            &format!(
                "no route yet: waiting for a destination (the campus: {} road corners, {} \
                 places)",
                c.graph.len(),
                c.places.len()
            ),
            false,
        ),
    }

    let _fix = {
        let shared = Arc::clone(&shared);
        let topic = shared.settings.fix_topic.clone();
        node.create_subscription(
            topic.as_str().sensor_data_qos(),
            watch.sub(&topic, move |msg: NavSatFix| {
                // NO_FIX only: STATUS_UNKNOWN (-2) is the message's default, which some
                // drivers leave; navsat_transform marks its fixes as GBAS.
                if msg.status.status == STATUS_NO_FIX
                    || !(msg.latitude.is_finite() && msg.longitude.is_finite())
                {
                    return;
                }
                let now = shared.now().0;
                if let Ok(mut f) = shared.fix.lock() {
                    *f = Some((msg.latitude, msg.longitude, now));
                }
            }),
        )?
    };
    let _destination = {
        let (shared, jobs) = (Arc::clone(&shared), jobs.clone());
        node.create_subscription(
            "/drivers/nav/route/destination".keep_last(10),
            watch.sub(
                "/drivers/nav/route/destination",
                move |msg: GeoPointStamped| {
                    shared.ask(
                        &jobs,
                        Job::To((msg.position.latitude, msg.position.longitude), None),
                    );
                },
            ),
        )?
    };
    let _goal = {
        let (shared, jobs) = (Arc::clone(&shared), jobs.clone());
        node.create_subscription(
            "/drivers/nav/route/goal".keep_last(10),
            watch.sub("/drivers/nav/route/goal", move |msg: PoseStamped| {
                let frame = msg.header.frame_id.as_str();
                let map = shared.settings.map_frame.as_str();
                if !(frame.is_empty() || frame == map) {
                    shared.say(
                        &format!(
                            "no route: the goal is in {}, not {}",
                            route_core::py_repr(frame),
                            route_core::py_repr(map)
                        ),
                        true,
                    );
                    return;
                }
                shared.ask(
                    &jobs,
                    Job::MapPoint(msg.pose.position.x, msg.pose.position.y),
                );
            }),
        )?
    };
    let _place = {
        let (shared, jobs) = (Arc::clone(&shared), jobs.clone());
        node.create_subscription(
            "/drivers/nav/route/place".keep_last(10),
            watch.sub("/drivers/nav/route/place", move |msg: StringMsg| {
                let Some(campus) = &shared.campus else {
                    shared.say("no route: places need router: campus", true);
                    return;
                };
                match campus.find(&msg.data) {
                    Err(e) => shared.say(&format!("no route: {e}"), true),
                    Ok(place) => {
                        log_info!(shared.node.logger(), "to {}", place.name);
                        shared.ask(&jobs, Job::To(place.target(), Some(place.name.clone())));
                    }
                }
            }),
        )?
    };
    let _follow = {
        let shared = Arc::clone(&shared);
        node.create_service::<ros_env::std_srvs::srv::Trigger, _>(
            "/drivers/nav/route/follow",
            move |_req: Trigger_Request| {
                let (success, message) = send_to_navigator(&shared);
                Trigger_Response { success, message }
            },
        )?
    };
    drop(jobs);

    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning()).context("Ctrl-C")?;
    executor.spin(SpinOptions::default()).first_error()?;
    // The worker may be waiting on the router: it ends with the process.
    drop(worker);
    Ok(())
}
