//! The stands model's IMU and GPS are today's, bit-for-bit (physics and sensor parts,
//! step 1, G9: the real car on its stands sees what it saw before;
//! `docs/designs/2026-12-06_physics-and-sensor-parts.md`, section 10).
//!
//! `tests/data/stands_seed11.hex` was saved on 6 Dec 2026, before step 1 changed a line,
//! by this test with `AAV_SAVE_STREAMS=1` on a Mac (aarch64), with the settings
//! `stands_twin.rs` built then. On that machine type the stream must match bit-for-bit;
//! elsewhere (the platform's own `ln`, `sin_cos`) to 1e-9.

use std::path::{Path, PathBuf};

use car_model::ActuatorConfig;
use sim_core::math::Pose;
use sim_core::sim::{Geometry, Mounts, Output, Rates, SensorNoise, Settings, Simulator};
use sim_core::world::World;
use stands_core::twin::{Twin, TwinCar};

const SAVED_ON: bool = cfg!(all(target_os = "macos", target_arch = "aarch64"));

fn data(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/data")
        .join(name)
}

/// The settings `stands_twin` builds, with its defaults and vehicle.yaml's mounts.
fn twin_settings() -> Settings {
    let mount = |xyz: [f64; 3], rpy: [f64; 3]| Pose::from_xyz_rpy(xyz, rpy);
    Settings {
        step_ns: 1_000_000,
        geometry: Geometry {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
        },
        mounts: Mounts {
            imu: mount([0.49, 0.0, 1.44], [0.0; 3]),
            gps: mount([0.0, 0.0, 1.4], [0.0; 3]),
            lidar: Pose::IDENTITY,
            radar: Pose::IDENTITY,
        },
        rates: Rates {
            clock: 0.0,
            odom: 0.0,
            joints: 0.0,
            ..Rates::default()
        },
        noise: SensorNoise::default(),
        lidar: None,
        radar: None,
        seed: 11,
        threads: 1,
        world_file: None,
        body: None,
        ground_step: Some(1.0),
    }
}

/// 10 s of the wheels and the steering on the stands: away, left, right, a stop.
fn streams(mut sim: Simulator, mut twin: Twin) -> Vec<u64> {
    let mut out = Vec::new();
    let mut keep = |outputs: Vec<Output>| {
        for o in outputs {
            match o {
                Output::Imu(r) => {
                    out.extend(r.orientation.iter().map(|v| v.to_bits()));
                    let (w, a) = (r.angular_velocity, r.linear_acceleration);
                    out.extend([w.x, w.y, w.z, a.x, a.y, a.z].map(f64::to_bits));
                }
                Output::NavSat(f) => {
                    out.extend([f.latitude, f.longitude, f.altitude].map(f64::to_bits));
                }
                _ => {}
            }
        }
    };
    keep(sim.start());
    for i in 1..=10_000 {
        let t = i as f64 * 1e-3;
        let (speed, steer) = match t {
            t if t < 2.0 => (t, 0.0),
            t if t < 5.0 => (2.0, 0.3),
            t if t < 8.0 => (2.5, -0.2),
            _ => (0.0, 0.0),
        };
        let command = twin.command(speed, steer).expect("a step");
        keep(sim.step(&command));
    }
    out
}

#[test]
fn the_stands_imu_and_gps_are_todays() {
    let twin = Twin::new(ActuatorConfig::default(), 0.001).expect("a twin");
    let sim = Simulator::new(
        twin_settings(),
        World::flat(500.0),
        Box::new(TwinCar::new(twin.wheelbase())),
        (10.0, 5.0, -0.3),
    );
    let bits = streams(sim, twin);
    if std::env::var_os("AAV_SAVE_STREAMS").is_some() {
        let text: String = bits.iter().map(|b| format!("{b:016x}\n")).collect();
        std::fs::create_dir_all(data("")).expect("tests/data");
        std::fs::write(data("stands_seed11.hex"), text).expect("saved");
        return;
    }
    let text = std::fs::read_to_string(data("stands_seed11.hex")).expect("the saved stream");
    let want: Vec<u64> = text
        .lines()
        .map(|l| u64::from_str_radix(l, 16).expect("hex"))
        .collect();
    assert_eq!(bits.len(), want.len(), "the stream's length");
    for (i, (&got, &want)) in bits.iter().zip(&want).enumerate() {
        if SAVED_ON {
            assert_eq!(got, want, "number {i} differs");
        } else {
            let (g, w) = (f64::from_bits(got), f64::from_bits(want));
            assert!((g - w).abs() <= 1e-9 * w.abs().max(1.0), "number {i}: {g} vs {w}");
        }
    }
}
