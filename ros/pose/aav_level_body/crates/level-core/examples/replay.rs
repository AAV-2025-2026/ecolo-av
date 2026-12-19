//! A recorded hard stop replayed through the level body, with no ROS: what each part
//! said, beside the truth.
//!
//! ```text
//! cargo run --example replay -- <raw.json> [vehicle.yaml] [imu_model.yaml] [odom_lag]
//! ```
//!
//! `raw.json` is `tools/hard_stop.py`'s (the IMU, the odometry, the truth, the e-stop's
//! time). Prints a CSV: s from the e-stop, the true sway, the level body's pitch, its
//! tilt, its slope, the springs' prediction (rad).

use std::error::Error;

use level_core::body::{ImuSample, LevelBody, OdomSample};
use level_core::settings::Settings;
use serde_json::Value;

const DESCRIPTION: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../../../bringup/aav_description/config"
);

/// The rows of one stream, each a list of numbers.
fn rows(raw: &Value, key: &str) -> Vec<Vec<f64>> {
    raw[key]
        .as_array()
        .map(|rows| {
            rows.iter()
                .filter_map(Value::as_array)
                .map(|row| row.iter().filter_map(Value::as_f64).collect())
                .collect()
        })
        .unwrap_or_default()
}

/// The truth's sway at `t`, the nearest before.
fn at(series: &[Vec<f64>], t: f64) -> f64 {
    let i = series.partition_point(|r| r[0] <= t);
    series.get(i.saturating_sub(1)).map_or(f64::NAN, |r| r[1])
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(path) = args.first() else {
        return Err("usage: replay <raw.json> [vehicle.yaml] [imu_model.yaml] [odom_lag]".into());
    };
    let vehicle = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| format!("{DESCRIPTION}/vehicle.yaml"));
    let model = args
        .get(2)
        .cloned()
        .unwrap_or_else(|| format!("{DESCRIPTION}/sensors/imu_yahboom.yaml"));
    let raw: Value = serde_json::from_str(&std::fs::read_to_string(path)?)?;
    let t0 = raw["t0"].as_f64().ok_or("raw.json has no t0")?;
    let mut settings = Settings::from_files(&vehicle, &model)?;
    // As the simulator's launch has it: Ravensim's IMU has no lag.
    settings.springs.imu_lag = 0.0;
    if let Some(lag) = args.get(3) {
        settings.odom_lag = lag.parse()?;
    }
    let mut lb = LevelBody::new(settings, false);

    // The IMU and the odometry in stamp order, as they would have come.
    let mut events: Vec<(f64, bool, Vec<f64>)> = rows(&raw, "imu")
        .into_iter()
        .map(|r| (r[0], true, r))
        .chain(rows(&raw, "odom").into_iter().map(|r| (r[0], false, r)))
        .collect();
    events.sort_by(|a, b| a.0.total_cmp(&b.0));

    let mut sway = rows(&raw, "sway");
    sway.sort_by(|a, b| a[0].total_cmp(&b[0]));

    println!("t,true,level,tilt,slope,predicted");
    for (stamp, imu, r) in events {
        if imu {
            lb.on_imu(ImuSample {
                stamp,
                gyro: [r[1], r[2], r[3]],
                accel: [r[4], r[5], r[6]],
            });
            let s = lb.status(stamp);
            let t = stamp - t0;
            if (-1.0..4.0).contains(&t) {
                println!(
                    "{t:.3},{:.5},{:.5},{:.5},{:.5},{:.5}",
                    at(&sway, stamp),
                    s.body.pitch,
                    s.tilt.1,
                    s.slope.1,
                    s.predicted.pitch
                );
            }
        } else {
            lb.on_odom(OdomSample {
                stamp,
                speed: r[1],
                yaw_rate: r[2],
                yaw: r[3],
            });
        }
    }
    Ok(())
}
