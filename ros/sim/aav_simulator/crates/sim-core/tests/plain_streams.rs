//! `sensor_noise:=plain` is today's streams, bit-for-bit (physics and sensor parts, step 1,
//! G8 and G9; `docs/designs/2026-12-06_physics-and-sensor-parts.md`).
//!
//! The files in `tests/data/` were saved on 6 Dec 2026, before step 1 changed a line, by
//! this test with `AAV_SAVE_STREAMS=1` on a Mac (aarch64). On that machine type the streams
//! must match bit-for-bit. Elsewhere the platform's own `ln` and `sin_cos` may differ in the
//! last bit, so there they must match to 1e-9.
//!
//! `ravensim_seed7.hex` was saved again on 17 Dec 2026, in the commit that made the world's
//! gravity 9.81 (RavenBody step 1, DQ4): the IMU's up axis reads 0.01 m/s² more, nothing
//! else moved. `noise_seed7.hex` is the 6 Dec file, unchanged. The stands model kept 9.8
//! (`stands-core`'s own `plain_streams.rs`, unchanged).

use std::path::{Path, PathBuf};

use sim_core::car::{Command, TwistFollower};
use sim_core::lidar::LidarSpec;
use sim_core::math::Pose;
use sim_core::noise::Noise;
use sim_core::sensors::{Components, NoiseProfile};
use sim_core::sim::{Body, Geometry, Mounts, Output, Rates, SensorNoise, Settings, Simulator};
use sim_core::world::World;

/// The machine type the files were saved on: there they must match bit-for-bit.
const SAVED_ON: bool = cfg!(all(target_os = "macos", target_arch = "aarch64"));

fn data(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/data")
        .join(name)
}

/// The settings `sim-node` builds with its defaults and vehicle.yaml's mounts (the IMU
/// turned a little, so its rotation is exercised).
pub fn node_settings(seed: u64, lidar: bool) -> Settings {
    let at = |xyz, rpy| Pose::from_xyz_rpy(xyz, rpy);
    Settings {
        step_ns: 1_000_000,
        geometry: Geometry {
            wheelbase: 1.561,
            track: 0.75,
            wheel_radius: 0.18,
        },
        mounts: Mounts {
            imu: at([0.49, 0.0, 1.44], [0.01, -0.02, 0.03]),
            gps: at([0.0, 0.0, 1.4], [0.0; 3]),
            lidar: at([0.49, 0.0, 1.52], [0.0; 3]),
            radar: at([1.8, 0.0, 0.45], [0.0; 3]),
        },
        rates: Rates::default(),
        noise: SensorNoise::default(),
        profile: NoiseProfile::Plain,
        components: Components::default(),
        lidar: lidar.then_some(LidarSpec::ROOF),
        radar: None,
        seed,
        threads: 2,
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

/// The command at time `t` (s): away, a left turn, a right turn, a stop.
fn command(t: f64) -> Command {
    let (speed, yaw_rate) = match t {
        t if t < 2.0 => (1.0 * t, 0.0),
        t if t < 5.0 => (2.0, 0.3),
        t if t < 8.0 => (2.5, -0.2),
        _ => (0.0, 0.0),
    };
    Command::Twist { speed, yaw_rate }
}

/// Every IMU and GPS number of 10 s of driving, as bits, in the order spoken.
pub fn streams(mut sim: Simulator) -> Vec<u64> {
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
        keep(sim.step(&command(f64::from(i) * 1e-3)));
    }
    out
}

fn ravensim(seed: u64) -> Simulator {
    Simulator::new(
        node_settings(seed, false),
        World::flat(500.0),
        Box::new(TwistFollower::new(1.561, 0.5)),
        (3.0, -2.0, 0.4),
    )
}

/// Seed 7's first 2,000 normal numbers, as bits.
fn noise_stream() -> Vec<u64> {
    let mut n = Noise::new(7);
    (0..2000).map(|_| n.gauss(1.0).to_bits()).collect()
}

fn save(name: &str, bits: &[u64]) {
    let text: String = bits.iter().map(|b| format!("{b:016x}\n")).collect();
    std::fs::create_dir_all(data("")).expect("tests/data");
    std::fs::write(data(name), text).expect("saved");
}

fn saved(name: &str) -> Vec<u64> {
    let text = std::fs::read_to_string(data(name)).expect("the saved streams (tests/data)");
    text.lines()
        .map(|l| u64::from_str_radix(l, 16).expect("hex"))
        .collect()
}

/// Bit-for-bit where the file was saved; within 1e-9 elsewhere.
fn same(name: &str, bits: &[u64]) {
    if std::env::var_os("AAV_SAVE_STREAMS").is_some() {
        save(name, bits);
        return;
    }
    let want = saved(name);
    assert_eq!(bits.len(), want.len(), "{name}: the stream's length");
    for (i, (&got, &want)) in bits.iter().zip(&want).enumerate() {
        if SAVED_ON {
            assert_eq!(got, want, "{name}: number {i} differs");
        } else {
            let (g, w) = (f64::from_bits(got), f64::from_bits(want));
            assert!(
                (g - w).abs() <= 1e-9 * w.abs().max(1.0),
                "{name}: number {i}: {g} vs {w}"
            );
        }
    }
}

#[test]
fn seed_7s_noise_is_todays() {
    same("noise_seed7.hex", &noise_stream());
}

#[test]
fn ravensims_imu_and_gps_are_todays() {
    same("ravensim_seed7.hex", &streams(ravensim(7)));
}
