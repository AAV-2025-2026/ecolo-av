//! car-fit: fit the car from its data, from the command line.
//!
//! ```text
//! car-fit springs <bag|drive.csv> --cg-height H [--wheelbase L] | --vehicle vehicle.yaml
//! car-fit allan <bag|still.csv|still.npz> [--rate HZ] [--tau-min S] [--from S --to S]
//!     [--start S] [--end S] [--out DIR] [--source TEXT] [--no-files]   report.json, allan.svg
//! car-fit lag <bag> [--what steer|throttle|brake]             the actuator's lag and dead time
//!     (steer: the verdict against RUN ALL's turn-arounds, and the line that takes it:
//!     [--runs <bag> <bag> <bag>] [--vehicle F] [--stamp DATE])
//! car-fit allan ... --against imu_yahboom.yaml                 the noise against the file's: same, noisier, quieter
//! car-fit jobs <bag>                                           what the drive allows (JSON)
//! car-fit csv <bag>                                            the drive the springs read, as CSV
//! car-fit check <bag> <bag> <bag> --what steer|throttle|brake|pitch|roll --vehicle F [--take STAMP]
//! ```
//!
//! A bag is a recording's folder (its `.mcap` files and `before/`) or one `.mcap` file,
//! read with no ROS (`bag`, `drive`). From a bag, `allan` takes the longest still stretch.
//!
//! `drive.csv`: t, gyro_x, gyro_y, speed, and gyro_z or steer (then `--wheelbase`), as
//! `tools/fit_springs.py` reads. `still.csv`: t, gx, gy, gz, ax, ay, az. The numbers come
//! from vehicle.yaml by hand: this tool copies none.

use std::path::Path;
use std::process::ExitCode;

use car_fit::allan::AXES;
use car_fit::springs::{self, MAST_SMOOTH};
use car_fit::{checks, drive, lag, npz, report, verdict};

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

/// The IMU's noise, one still recording's report: the lines printed.
fn allan_lines(a: &report::Analysis) -> Vec<String> {
    let q = &a.quality;
    let mut out = vec![format!(
        "# {} samples, {:.1} s, {:.2} Hz, {:.1} new values a second, suppressed {:?}",
        q.samples, q.seconds, q.rate, q.new_rate, q.suppressed
    )];
    for (axis, f) in AXES.iter().filter_map(|x| a.fits.get(x).map(|f| (x, f))) {
        out.push(format!(
            "# {axis}: white {:.3e} ({}), instability {:.3e} at {:.3} s, walk {:.3e} ({})",
            f.white, f.white_from, f.instability, f.instability_tau, f.walk, f.walk_from
        ));
    }
    for (name, s) in [("gyro", &a.model.gyro), ("accel", &a.model.accel)] {
        match s {
            Some(s) => out.push(format!(
                "{name}_white: {:.2e}\n{name}_bias_walk: {:.2e}   # {}",
                s.white, s.bias_walk, s.notes
            )),
            None => out.push(format!("# {name}: every axis suppressed or missing")),
        }
    }
    out
}

/// Only the samples from `start` to `end` s after the first, as `tools/allan.py` took them.
fn stretch(
    t: Vec<f64>,
    rows: Vec<[f64; 6]>,
    start: Option<f64>,
    end: Option<f64>,
) -> (Vec<f64>, Vec<[f64; 6]>) {
    if start.is_none() && end.is_none() {
        return (t, rows);
    }
    let first = t.first().copied().unwrap_or(0.0);
    t.into_iter()
        .zip(rows)
        .filter(|(s, _)| start.is_none_or(|a| s - first >= a) && end.is_none_or(|b| s - first <= b))
        .unzip()
}

/// Betsi's report (`tools/allan.py`'s, ported): `report.json`, `imu_yahboom.yaml` and
/// `allan.svg` into `--out`, or `<input>-allan/` beside the input.
fn allan_files(path: &str, a: &report::Analysis, args: &[String]) -> Result<(), String> {
    let input = Path::new(path.trim_end_matches('/'));
    let stem = input
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "imu".into());
    let name = input
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| stem.clone());
    let out = match word(args, "--out") {
        Some(o) => std::path::PathBuf::from(o),
        None => input
            .parent()
            .unwrap_or(Path::new("."))
            .join(format!("{stem}-allan")),
    };
    let source = word(args, "--source").map_or_else(
        || format!("{name}, {:.0} min still", a.quality.seconds / 60.0),
        str::to_owned,
    );
    let topic = word(args, "--topic").unwrap_or(drive::IMU);
    std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    let write = |file: &str, text: String| {
        let p = out.join(file);
        std::fs::write(&p, text).map_err(|e| format!("{}: {e}", p.display()))
    };
    write("report.json", report::report_json(a, path, topic, &source))?;
    write("imu_yahboom.yaml", report::model_text(a, &name, &source))?;
    write("allan.svg", report::svg(a, &source))?;
    let (roll, pitch, g) = a.gravity;
    println!(
        "# fitted from tau {} s; gravity {g:.4} m/s², roll {:+.2}°, pitch {:+.2}°{}",
        report::g3(a.tau_min),
        roll.to_degrees(),
        pitch.to_degrees(),
        a.period.map_or(String::new(), |p| format!(
            "; a {:.3} Hz tone (intrinsic from whole periods)",
            1.0 / p
        ))
    );
    println!(
        "# wrote {}/report.json, imu_yahboom.yaml, allan.svg",
        out.display()
    );
    Ok(())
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
            "car-fit: {path}: {} chunks skipped, compressed other than zstd (lz4?): record with zstd or none",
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
                    _ if word(args, "--start").is_some() || word(args, "--end").is_some() => {
                        (f64::NEG_INFINITY, f64::INFINITY)
                    }
                    _ => drive::jobs(&s).allan.map_err(|e| format!("{path}: {e}"))?,
                };
                if from.is_finite() {
                    println!("# still from {from:.1} to {to:.1} s ({:.0} s)", to - from);
                }
                s.imu_between(from, to)
            } else if path.ends_with(".npz") {
                let bytes = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
                npz::still(&bytes).map_err(|e| format!("{path}: {e}"))?
            } else {
                let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
                csv_rows(&text, path)?
            };
            let (t, rows) = stretch(t, rows, flag(args, "--start"), flag(args, "--end"));
            let a = report::analyse(
                &t,
                &rows,
                flag(args, "--rate").unwrap_or(200.0),
                flag(args, "--tau-min"),
            )
            .map_err(|e| e.to_string())?;
            println!("{}", allan_lines(&a).join("\n"));
            if let Some(file) = word(args, "--against") {
                println!("{}", against_lines(&a, file)?.join("\n"));
            }
            if !args.iter().any(|a| a == "--no-files") {
                allan_files(path, &a, args)?;
            }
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
            if which == "steer" {
                let bags: Vec<String> = args
                    .iter()
                    .position(|a| a == "--runs")
                    .map(|i| {
                        args[i + 1..]
                            .iter()
                            .take_while(|a| !a.starts_with("--"))
                            .cloned()
                            .collect()
                    })
                    .unwrap_or_default();
                let vehicle = word(args, "--vehicle").unwrap_or(VEHICLE_FILE);
                let stamp = word(args, "--stamp").unwrap_or("<date>");
                println!(
                    "{}",
                    verdict::steer_lines(f.tau, f.dead, &bags, vehicle, stamp).join("\n")
                );
            }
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
        "csv" => {
            // The drive the springs' fit reads, as `springs` reads a CSV: to look at, or
            // to fit again by hand.
            let d = series(path)?
                .drive()
                .ok_or(format!("{path}: needs {} and a speed", drive::IMU))?;
            println!("t,gyro_x,gyro_y,speed,gyro_z");
            for i in 0..d.t.len() {
                println!(
                    "{:.4},{:.6},{:.6},{:.4},{:.6}",
                    d.t[i], d.gyro_x[i], d.gyro_y[i], d.speed[i], d.yaw_rate[i]
                );
            }
            Ok(())
        }
        "check" => check_and_take(args),
        other => Err(format!("car-fit: {other}? {USAGE}")),
    }
}

/// The vehicle file the take line names when `--vehicle` isn't given (from the repository's root).
const VEHICLE_FILE: &str = "ros/bringup/aav_description/config/vehicle.yaml";

/// The measured noise against an IMU model file (`--against imu_yahboom.yaml`): a row each,
/// then `# verdict: ...`.
fn against_lines(a: &report::Analysis, file: &str) -> Result<Vec<String>, String> {
    let text = std::fs::read_to_string(file).map_err(|e| format!("{file}: {e}"))?;
    let held = verdict::ImuFile::parse(&text).ok_or(format!(
        "{file}: needs gyro_white, gyro_bias_walk, accel_white, accel_bias_walk"
    ))?;
    let (rows, overall) = verdict::imu_against(&a.model, &held);
    let name = Path::new(file)
        .file_name()
        .map_or(file.into(), |n| n.to_string_lossy());
    let mut out = vec![format!(
        "# against {name} (Betsi's, 2 h still), {:.0} min here:",
        a.quality.seconds / 60.0
    )];
    out.extend(rows.iter().map(|r| format!("#   {}", r.line())));
    out.push(match overall {
        Some(v) => format!("# verdict: {}: {}", v.word(), verdict::imu_words(v)),
        None => "# verdict: none (every axis suppressed or missing)".into(),
    });
    Ok(out)
}

const USAGE: &str = "usage: car-fit springs|allan|lag|jobs|csv <bag folder, .mcap, .csv or (allan) .npz> [options]; car-fit check <bag> <bag> <bag> --what steer|throttle|brake|pitch|roll --vehicle vehicle.yaml [--take STAMP]";

/// The data's checks on 3 runs; with `--take STAMP` and every check passed, the numbers into
/// the vehicle file, the old file kept in `versions/STAMP/` beside it with the scores.
fn check_and_take(args: &[String]) -> Result<(), String> {
    let which = word(args, "--what").unwrap_or("steer");
    if let Some(axis) = springs::Axis::parse(which) {
        return check_springs(args, axis);
    }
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
    // A capped brake's line says what the brakes did beside the law's number it keeps.
    let tag_for = |taken: f64, measured: Option<f64>| match measured {
        Some(m) if (m - taken).abs() > 1e-9 => {
            format!("{tag}; measured {m:.3} s, capped at the stopping law's")
        }
        _ => tag.clone(),
    };
    let measured = report.measured;
    let new = checks::set_actuator(
        &text,
        &format!("{which}_lag"),
        tau,
        &tag_for(tau, measured.map(|m| m.0)),
    )
    .and_then(|t| {
        checks::set_actuator(
            &t,
            &format!("{which}_dead_time"),
            dead,
            &tag_for(dead, measured.map(|m| m.1)),
        )
    })
    .ok_or(format!("{vehicle}: {which}'s lines not found"))?;
    let dir = keep_old(vehicle, stamp, &text, &bags, &words)?;
    std::fs::write(vehicle, new).map_err(|e| format!("{vehicle}: {e}"))?;
    println!(
        "# TAKEN into {vehicle}; the old one in {}; from the next launch",
        dir.display()
    );
    Ok(())
}

/// Where `--take STAMP` keeps the old vehicle file: `versions/STAMP/` beside it, with the
/// bags and the report (`scores-<what>.yaml`).
fn keep_old(
    vehicle: &str,
    stamp: &str,
    text: &str,
    bags: &[&String],
    words: &[String],
) -> Result<std::path::PathBuf, String> {
    let dir = Path::new(vehicle)
        .parent()
        .unwrap_or(Path::new("."))
        .join("versions")
        .join(stamp);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    // A second set taken under the same stamp: the file before the first one stays.
    let old = dir.join("vehicle.yaml");
    if !old.exists() {
        std::fs::write(&old, text).map_err(|e| e.to_string())?;
    }
    let mut scores = format!("# the numbers before {stamp}, and why they were replaced\nbags:\n");
    for b in bags {
        scores.push_str(&format!("  - {b:?}\n"));
    }
    // What was measured, beside what was taken (a capped brake's differ), as numbers.
    let measured: Vec<&String> = words.iter().filter(|w| w.contains("_measured: ")).collect();
    if !measured.is_empty() {
        scores.push_str("measured:\n");
        for w in measured {
            scores.push_str(&format!("  {}\n", w.replace("_measured", "")));
        }
    }
    scores.push_str("report: |\n");
    for w in words {
        scores.push_str(&format!("  {w}\n"));
    }
    let what = words
        .first()
        .and_then(|w| w.trim_start_matches('#').split(':').next())
        .map_or("set", str::trim);
    std::fs::write(dir.join(format!("scores-{what}.yaml")), scores).map_err(|e| e.to_string())?;
    Ok(dir)
}

/// The springs' checks on 3 runs for one axis; with `--take STAMP`, into the vehicle file.
fn check_springs(args: &[String], axis: springs::Axis) -> Result<(), String> {
    let vehicle = word(args, "--vehicle").ok_or("--vehicle vehicle.yaml is needed")?;
    let text = std::fs::read_to_string(vehicle).map_err(|e| format!("{vehicle}: {e}"))?;
    let old = checks::old_springs(&text, axis).ok_or(format!(
        "{vehicle}: no body_springs: {} with its gyration, or no centre of mass height",
        axis.name()
    ))?;
    let h = checks::yaml_number(&text, &["vehicle", "centre_of_mass", "height"])
        .ok_or(format!("{vehicle}: no centre of mass height"))?;
    let bags: Vec<&String> = args.iter().skip(1).filter(|a| is_bag(a)).collect();
    let drives = bags
        .iter()
        .map(|b| {
            series(b)?
                .drive()
                .map(|d| d.levelled(checks::imu_mount(&text)))
                .ok_or(format!("{b}: needs {} and a speed", drive::IMU))
        })
        .collect::<Result<Vec<_>, String>>()?;
    let report = checks::check_springs(axis, &drives, old);
    let words = checks::spring_words(&report, h, checks::imu_lag(&text));
    println!("{}", words.join("\n"));
    let Some(stamp) = word(args, "--take") else {
        return Ok(());
    };
    let (true, Some((p, delay))) = (report.take(), report.new) else {
        return Err("the checks did not pass: nothing taken, the old numbers stay".into());
    };
    let tag = format!("{stamp} (car-fit check, {} runs)", bags.len());
    let new = checks::set_springs(&text, axis, &p, delay, h, &tag).ok_or(format!(
        "{vehicle}: body_springs: {}'s lines not found",
        axis.name()
    ))?;
    let dir = keep_old(vehicle, stamp, &text, &bags, &words)?;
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
