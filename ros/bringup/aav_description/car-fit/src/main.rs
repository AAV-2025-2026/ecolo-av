//! car-fit: fit the car from its data, from the command line.
//!
//! ```text
//! car-fit springs <bag|drive.csv> --cg-height H [--wheelbase L] | --vehicle vehicle.yaml
//! car-fit allan <bag|still.csv> [--rate HZ] [--tau-min S] [--from S --to S]
//! car-fit lag <bag> [--what steer|throttle|brake]             the actuator's lag and dead time
//! car-fit jobs <bag>                                           what the drive allows (JSON)
//! car-fit check <bag> <bag> <bag> --what steer --vehicle F [--take STAMP]   the data's checks; taken
//! ```
//!
//! A bag is a recording's folder (its `.mcap` files and `before/`) or one `.mcap` file,
//! read with no ROS (`bag`, `drive`). From a bag, `allan` takes the longest still stretch.
//!
//! `drive.csv`: t, gyro_x, gyro_y, speed, and gyro_z or steer (then `--wheelbase`), as
//! `tools/fit_springs.py` reads. `still.csv`: t, gx, gy, gz, ax, ay, az. The numbers come
//! from vehicle.yaml by hand: this tool copies none.

use std::collections::BTreeMap;
use std::path::Path;
use std::process::ExitCode;

use car_fit::allan::{self, AdevOptions, FitOptions, AXES};
use car_fit::springs::{self, MAST_SMOOTH};
use car_fit::{checks, drive, lag};

fn flag(args: &[String], name: &str) -> Option<f64> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
}

fn is_bag(path: &str) -> bool {
    let p = Path::new(path);
    p.is_dir() || p.extension().is_some_and(|x| x == "mcap")
}

fn word<'a>(args: &'a [String], name: &str) -> Option<&'a str> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .map(String::as_str)
}

/// The IMU's noise from `t` and its six axes: the report's lines.
fn allan_lines(t: &[f64], rows: &[[f64; 6]], args: &[String]) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    let q = allan::quality(t, rows, flag(args, "--rate").unwrap_or(200.0), 0.02);
    out.push(format!(
        "# {} samples, {:.1} s, {:.2} Hz, {:.1} new values a second, suppressed {:?}",
        q.samples, q.seconds, q.rate, q.new_rate, q.suppressed
    ));
    let options = FitOptions {
        tau_min: flag(args, "--tau-min").unwrap_or(0.0),
        ..FitOptions::default()
    };
    let mut fits = BTreeMap::new();
    for (i, axis) in AXES.iter().enumerate() {
        let x: Vec<f64> = rows.iter().map(|r| r[i]).collect();
        let curve = allan::adev(&x, q.rate, &AdevOptions::default()).map_err(|e| e.to_string())?;
        let f = allan::fit(&curve.taus, &curve.devs, &options).map_err(|e| e.to_string())?;
        out.push(format!(
            "# {axis}: white {:.3e} ({}), instability {:.3e} at {:.3} s, walk {:.3e} ({})",
            f.white, f.white_from, f.instability, f.instability_tau, f.walk, f.walk_from
        ));
        fits.insert(*axis, f);
    }
    let m = allan::model(&fits, &q.suppressed);
    for (name, s) in [("gyro", m.gyro), ("accel", m.accel)] {
        match s {
            Some(s) => out.push(format!(
                "{name}_white: {:.2e}\n{name}_bias_walk: {:.2e}   # {}",
                s.white, s.bias_walk, s.notes
            )),
            None => out.push(format!("# {name}: every axis suppressed or missing")),
        }
    }
    Ok(out)
}

fn csv_rows(text: &str, path: &str) -> Result<(Vec<f64>, Vec<[f64; 6]>), String> {
    let mut t = Vec::new();
    let mut rows = Vec::new();
    for (k, line) in text.lines().skip(1).enumerate() {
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
    Ok((t, rows))
}

fn series(path: &str) -> Result<drive::Series, String> {
    let s = drive::read(Path::new(path)).map_err(|e| format!("{path}: {e}"))?;
    if s.skipped > 0 {
        eprintln!(
            "car-fit: {path}: {} compressed chunks skipped (a mapping drive's zstd): record with the strip's REC",
            s.skipped
        );
    }
    Ok(s)
}

fn run(args: &[String]) -> Result<(), String> {
    let (Some(what), Some(path)) = (args.first(), args.get(1)) else {
        return Err(USAGE.into());
    };
    let path = path.as_str();
    let vehicle = match word(args, "--vehicle") {
        Some(v) => {
            drive::vehicle_numbers(&std::fs::read_to_string(v).map_err(|e| format!("{v}: {e}"))?)
        }
        None => (None, None),
    };
    match what.as_str() {
        "springs" => {
            let cg = flag(args, "--cg-height")
                .or(vehicle.1)
                .ok_or("--cg-height H (m), or --vehicle vehicle.yaml, is needed")?;
            let wheelbase = flag(args, "--wheelbase").or(vehicle.0).unwrap_or(f64::NAN);
            let d = if is_bag(path) {
                series(path)?
                    .drive()
                    .ok_or(format!("{path}: needs {} and a speed", drive::IMU))?
            } else {
                let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
                springs::read_csv(&text, wheelbase).map_err(|e| format!("{path}: {e}"))?
            };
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
            let (t, rows) = if is_bag(path) {
                let s = series(path)?;
                let (from, to) = match (flag(args, "--from"), flag(args, "--to")) {
                    (Some(a), Some(b)) => (a, b),
                    _ => drive::jobs(&s).allan.map_err(|e| format!("{path}: {e}"))?,
                };
                println!("# still from {from:.1} to {to:.1} s ({:.0} s)", to - from);
                s.imu_between(from, to)
            } else {
                let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
                csv_rows(&text, path)?
            };
            println!("{}", allan_lines(&t, &rows, args)?.join("\n"));
            Ok(())
        }
        "lag" => {
            let s = series(path)?;
            let which = word(args, "--what").unwrap_or("steer");
            let (at, a, dt, d) = match which {
                "steer" => (&s.steer_asked_t, &s.steer_asked, &s.steer_t, &s.steer),
                "throttle" => (&s.throttle.0, &s.throttle.1, &s.throttle.0, &s.throttle.2),
                "brake" => (&s.brake.0, &s.brake.1, &s.brake.0, &s.brake.2),
                other => return Err(format!("--what {other}? steer, throttle or brake")),
            };
            let f = lag::fit(at, a, dt, d)
                .ok_or(format!("{path}: no {which} that changed, over 2 s or more"))?;
            println!(
                "{which}_lag: {:.3}         # s, car-fit lag, residual {:.0} % of the spread\n{which}_dead_time: {:.3}   # s",
                f.tau,
                100.0 * f.residual(),
                f.dead
            );
            Ok(())
        }
        "jobs" => {
            let s = series(path)?;
            let j = drive::jobs(&s);
            let json = |r: Result<String, String>| match r {
                Ok(v) => format!("{{\"ok\": true, \"what\": {v:?}}}"),
                Err(e) => format!("{{\"ok\": false, \"why\": {e:?}}}"),
            };
            println!(
                "{{\"allan\": {}, \"springs\": {}, \"steer_lag\": {}, \"speed_from\": {:?}, \"imu\": {}, \"skipped\": {}}}",
                json(j.allan.map(|(a, b)| format!("still {:.0} s", b - a))),
                json(j.springs.map(|v| format!("{} hard stops", v.len()))),
                json(j.steer_lag.map(|n| format!("{n} steering steps"))),
                s.speed_from.unwrap_or_default(),
                s.imu.len(),
                s.skipped
            );
            Ok(())
        }
        "check" => check_and_take(args),
        other => Err(format!("car-fit: {other}? {USAGE}")),
    }
}

const USAGE: &str = "usage: car-fit springs|allan|lag|jobs <bag folder, .mcap or .csv> [options]; car-fit check <bag> <bag> <bag> --what steer --vehicle vehicle.yaml [--take STAMP]";

/// The data's checks on 3 runs; with `--take STAMP` and every check passed, the numbers into
/// the vehicle file, the old file kept in `versions/STAMP/` beside it with the scores.
fn check_and_take(args: &[String]) -> Result<(), String> {
    let which = word(args, "--what").unwrap_or("steer");
    let actuator = checks::Actuator::parse(which).ok_or(format!("--what {which}?"))?;
    let vehicle = word(args, "--vehicle").ok_or("--vehicle vehicle.yaml is needed")?;
    let text = std::fs::read_to_string(vehicle).map_err(|e| format!("{vehicle}: {e}"))?;
    let old = checks::old_numbers(&text, actuator)
        .ok_or(format!("{vehicle}: no {which}_lag under actuators:"))?;
    let bags: Vec<&String> = args.iter().skip(1).filter(|a| is_bag(a)).collect();
    let runs = bags
        .iter()
        .map(|b| {
            let s = series(b)?;
            Ok(match actuator {
                checks::Actuator::Steer => checks::Run {
                    asked_t: s.steer_asked_t,
                    asked: s.steer_asked,
                    did_t: s.steer_t,
                    did: s.steer,
                },
                checks::Actuator::Throttle => checks::Run {
                    asked_t: s.throttle.0.clone(),
                    asked: s.throttle.1,
                    did_t: s.throttle.0,
                    did: s.throttle.2,
                },
                checks::Actuator::Brake => checks::Run {
                    asked_t: s.brake.0.clone(),
                    asked: s.brake.1,
                    did_t: s.brake.0,
                    did: s.brake.2,
                },
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    let report = checks::check(actuator, &runs, old);
    let words = checks::words(&report);
    println!("{}", words.join("\n"));
    let Some(stamp) = word(args, "--take") else {
        return Ok(());
    };
    let (true, Some((tau, dead))) = (report.take(), report.new) else {
        return Err("the checks did not pass: nothing taken, the old numbers stay".into());
    };
    let tag = format!("{stamp} (car-fit check, {} runs)", bags.len());
    let new = checks::set_actuator(&text, &format!("{which}_lag"), tau, &tag)
        .and_then(|t| checks::set_actuator(&t, &format!("{which}_dead_time"), dead, &tag))
        .ok_or(format!("{vehicle}: {which}'s lines not found"))?;
    let dir = Path::new(vehicle)
        .parent()
        .unwrap_or(Path::new("."))
        .join("versions")
        .join(stamp);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    std::fs::write(dir.join("vehicle.yaml"), &text).map_err(|e| e.to_string())?;
    let mut scores = format!("# the numbers before {stamp}, and why they were replaced\nbags:\n");
    for b in &bags {
        scores.push_str(&format!("  - {b:?}\n"));
    }
    scores.push_str("report: |\n");
    for w in &words {
        scores.push_str(&format!("  {w}\n"));
    }
    std::fs::write(dir.join("scores.yaml"), scores).map_err(|e| e.to_string())?;
    std::fs::write(vehicle, new).map_err(|e| format!("{vehicle}: {e}"))?;
    println!(
        "# TAKEN into {vehicle}; the old one in {}; from the next launch",
        dir.display()
    );
    Ok(())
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
