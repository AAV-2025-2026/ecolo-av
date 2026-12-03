//! car_announcer: says who this car is, once, latched (docs/designs/2026-12-03_digital-twin.md,
//! section 3: who's who).
//!
//! car.launch.py and sim.launch.py start it only with car_file:= (empty, the default: not
//! started, today's behaviour). The launch has already checked the domain for the car's
//! kind and that no other car is on it; two cars starting at the same moment can both
//! pass, so it also listens: another car's announcement on this domain is logged as an
//! error, every time one arrives.
//!
//! Subscribes  /system/car  aav_interfaces/CarInfo, latched: another car on this domain
//! Publishes   /system/car  aav_interfaces/CarInfo, latched (reliable, transient local,
//!                          depth 1), once at start: name, colour, kind (REAL_CAR,
//!                          VIRTUAL_CAR), domain (ROS_DOMAIN_ID), car_file
//! Parameters  car_file (string, required: the car file's path)
//!
//! /system/parts (each slot's part) comes with the car file's slots, in step 2.

use std::sync::Arc;

use anyhow::{bail, Context as _, Result};
use parts_core::{domain_from_env, Car};
use rclrs::*;
use ros_env::aav_interfaces::msg::CarInfo;
use ros_env::std_msgs::msg::Header;

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("car_announcer")?;
    let _keep = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn start(node: &Node) -> Result<(Publisher<CarInfo>, Subscription<CarInfo>)> {
    let path = node
        .declare_parameter::<Arc<str>>("car_file")
        .default("".into())
        .read_only()?
        .get()
        .to_string();
    if path.is_empty() {
        bail!("car_file is empty: give the car file's path (car_file:= in the launch)");
    }
    let text = std::fs::read_to_string(&path).with_context(|| format!("reading {path}"))?;
    let car = Car::from_yaml(&text).with_context(|| format!("in {path}"))?;
    let domain = domain_from_env(std::env::var("ROS_DOMAIN_ID").ok().as_deref())?;

    let latched = || "/system/car".keep_last(1).reliable().transient_local();
    let out = node.create_publisher::<CarInfo>(latched())?;
    out.publish(CarInfo {
        header: Header {
            stamp: node.get_clock().now().to_ros_msg().unwrap_or_default(),
            frame_id: String::new(),
        },
        name: car.name.clone(),
        colour: car.colour.clone(),
        kind: car.kind.code(),
        domain,
        car_file: path.clone(),
    })?;
    let logger = node.logger().clone();
    log_info!(
        &logger,
        "car '{}' ({}, {}) on domain {domain}, from {path}",
        car.name,
        car.kind,
        car.colour
    );
    let heard = node.create_subscription(latched(), move |m: CarInfo| {
        if let Some(why) = car.clash(domain, &m.name) {
            log_error!(&logger, "{why}");
        }
    })?;
    Ok((out, heard))
}
