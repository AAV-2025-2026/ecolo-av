//! Hand-picked cases the shared vectors leave out (cargo-mutants found them, 11 Dec).

use std::collections::HashMap;

use io_mux_core::muxes::SensorMux;
use io_mux_core::provenance::{check_sensors, Entry, Kind, Target};

/// A sensor from the wrong source is a problem on its own: the check is not OK, with no
/// doubt beside it. (Through the sensor mux, `Hold::judge` works `ok` out again.)
#[test]
fn a_problem_alone_is_not_ok() {
    let entries = [Entry {
        announcer: "sim_imu".into(),
        name: "imu".into(),
        topic: "/sensors/imu/data".into(),
        kind: Kind::Sim,
    }];
    let check = check_sensors(Kind::Real, &entries, &HashMap::new(), &[], &[], &[]);
    assert_eq!(check.problems.len(), 1, "{:?}", check.problems);
    assert!(check.doubts.is_empty(), "{:?}", check.doubts);
    assert!(!check.ok);
}

/// The output mux's topics for the real car, as docs/interfaces.yaml names them; the
/// stands drive the real car too.
#[test]
fn the_car_s_command_and_heartbeat_topics() {
    for target in [Target::Car, Target::Stands] {
        assert_eq!(target.command_topic(), "/control/car/actuator_cmd");
        assert_eq!(target.heartbeat_topic(), "/control/car/heartbeat");
    }
    assert_eq!(Target::Sim.command_topic(), "/control/sim/actuator_cmd");
}

/// Ticks say nothing until start-up has passed.
#[test]
fn ready_after_start_up() {
    let mux = SensorMux::new("real", 10.0, 5.0, 2.0, 3.0).expect("real is a source");
    assert_eq!(mux.ready_at(), 15.0);
}
