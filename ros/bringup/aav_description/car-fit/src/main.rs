//! car-fit: fit the car from its data, from the command line.
//!
//! ```text
//! car-fit springs <drive.csv> --cg-height H [--wheelbase L]   vehicle.yaml's body_springs: lines
//! car-fit allan <still.csv> [--rate HZ] [--tau-min S]         each axis's noise
//! ```
//!
//! `drive.csv`: t, gyro_x, gyro_y, speed, and gyro_z or steer (then `--wheelbase`), as
//! `tools/fit_springs.py` reads. `still.csv`: t, gx, gy, gz, ax, ay, az. The numbers come
//! from vehicle.yaml by hand: this tool copies none.

use std::collections::BTreeMap;
use std::process::ExitCode;

use car_fit::allan::{self, AdevOptions, FitOptions, AXES};
use car_fit::springs::{self, MAST_SMOOTH};

fn flag(args: &[String], name: &str) -> Option<f64> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
}

fn run(args: &[String]) -> Result<(), String> {
    let (Some(what), Some(path)) = (args.first(), args.get(1)) else {
        return Err("usage: car-fit springs|allan <file.csv> [options]".into());
    };
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    match what.as_str() {
        "springs" => {
            let cg = flag(args, "--cg-height").ok_or("--cg-height H (m) is needed")?;
            let wheelbase = flag(args, "--wheelbase").unwrap_or(f64::NAN);
            let d = springs::read_csv(&text, wheelbase).map_err(|e| format!("{path}: {e}"))?;
            let found = springs::fit(
                &d.t,
                &d.gyro_x,
                &d.gyro_y,
                &d.speed,
                &d.yaw_rate,
                MAST_SMOOTH,
            );
            println!("{}", springs::yaml_lines(&found, cg).join("\n"));
            Ok(())
        }
        "allan" => {
            let mut lines = text.lines();
            lines.next();
            let mut t = Vec::new();
            let mut rows = Vec::new();
            for (k, line) in lines.enumerate() {
                let v: Vec<f64> = line
                    .split(',')
                    .map(|c| c.trim().parse::<f64>())
                    .collect::<Result<_, _>>()
                    .map_err(|_| format!("{path}: line {}: not a number", k + 2))?;
                if v.len() < 7 {
                    return Err(format!("{path}: line {}: needs t and six axes", k + 2));
                }
                t.push(v[0]);
                rows.push([v[1], v[2], v[3], v[4], v[5], v[6]]);
            }
            let q = allan::quality(&t, &rows, flag(args, "--rate").unwrap_or(200.0), 0.02);
            println!(
                "{} samples, {:.1} s, {:.2} Hz, {:.1} new values a second, suppressed {:?}",
                q.samples, q.seconds, q.rate, q.new_rate, q.suppressed
            );
            let options = FitOptions {
                tau_min: flag(args, "--tau-min").unwrap_or(0.0),
                ..FitOptions::default()
            };
            let mut fits = BTreeMap::new();
            for (i, axis) in AXES.iter().enumerate() {
                let x: Vec<f64> = rows.iter().map(|r| r[i]).collect();
                let curve =
                    allan::adev(&x, q.rate, &AdevOptions::default()).map_err(|e| e.to_string())?;
                let f =
                    allan::fit(&curve.taus, &curve.devs, &options).map_err(|e| e.to_string())?;
                println!(
                    "{axis}: white {:.3e} ({}), instability {:.3e} at {:.3} s, walk {:.3e} ({})",
                    f.white, f.white_from, f.instability, f.instability_tau, f.walk, f.walk_from
                );
                fits.insert(*axis, f);
            }
            let m = allan::model(&fits, &q.suppressed);
            for (name, s) in [("gyro", m.gyro), ("accel", m.accel)] {
                match s {
                    Some(s) => println!(
                        "{name}_white: {:.2e}\n{name}_bias_walk: {:.2e}   # {}",
                        s.white, s.bias_walk, s.notes
                    ),
                    None => println!("# {name}: every axis suppressed or missing"),
                }
            }
            Ok(())
        }
        other => Err(format!("car-fit: {other}? springs or allan")),
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("car-fit: {e}");
            ExitCode::from(2)
        }
    }
}
