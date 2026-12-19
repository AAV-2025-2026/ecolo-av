//! ⑤ Process (Places as the home, step 5): the last drives here, the jobs each one's data
//! allows, and `car-fit` run on it, one at a time, at low priority. On the real car only
//! while [parked](docs/designs/2026-12-18_places-home.md#parked): the moment it isn't, the
//! job gets Ctrl-C through its process group; while a job runs the Drive tab's GO, the Lab's
//! pedals and the hall's held moves are refused (the feed drops them).
//!
//! | Press | Runs (from the repository's root) | Writes |
//! |---|---|---|
//! | a recording | `car-fit jobs <bag>` | nothing: the page shows what the data allows |
//! | ALLAN, SPRINGS, STEERING LAG | `nice -n 19 cargo run --release -q --manifest-path ros/bringup/aav_description/car-fit/Cargo.toml -- <job> <bag> --vehicle ros/bringup/aav_description/config/vehicle.yaml` | `<bag>/fit/<job>.yaml`: its lines (never `vehicle.yaml`: taking numbers is RUN ALL's checks, step 5b) |

use std::{
    path::{Path, PathBuf},
    process::Command as Process,
    sync::mpsc::Receiver,
    time::{Duration, Instant},
};

use ladder_core::process::{ask, Answer, Running, Signal};
use panel_core::rules::Kind;
use serde::Serialize;

/// m/s: slower is standing (the design's parked rule).
pub const PARKED_SPEED: f64 = 0.05;
/// Standing and no driver this long: parked.
pub const PARKED_FOR: Duration = Duration::from_secs(10);
/// Recordings listed at most.
pub const LISTED: usize = 12;
/// The vehicle file the fits read their numbers from.
pub const VEHICLE: &str = "ros/bringup/aav_description/config/vehicle.yaml";
/// car-fit's manifest.
pub const CAR_FIT: &str = "ros/bringup/aav_description/car-fit/Cargo.toml";

/// The jobs ⑤ Process may run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FitJob {
    /// The IMU's noise, from the longest still stretch.
    Allan,
    /// The body's springs, from the hard stops.
    Springs,
    /// The steering's lag and dead time.
    SteerLag,
}

impl FitJob {
    /// Every job.
    pub const ALL: [Self; 3] = [Self::Allan, Self::Springs, Self::SteerLag];

    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Allan => "allan",
            Self::Springs => "springs",
            Self::SteerLag => "steer_lag",
        }
    }

    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|j| j.name() == s)
    }

    /// car-fit's words for it.
    fn words(self) -> Vec<&'static str> {
        match self {
            Self::Allan => vec!["allan"],
            Self::Springs => vec!["springs"],
            Self::SteerLag => vec!["lag", "--what", "steer"],
        }
    }
}

/// car-fit's command line for `what` on `bag`, low priority.
#[must_use]
pub fn car_fit_command(what: &[&str], bag: &Path, vehicle: bool) -> (String, Vec<String>) {
    let mut w: Vec<String> = [
        "-n",
        "19",
        "cargo",
        "run",
        "--release",
        "-q",
        "--manifest-path",
        CAR_FIT,
        "--",
    ]
    .iter()
    .map(|s| (*s).to_owned())
    .collect();
    w.extend(what.iter().map(|s| (*s).to_owned()));
    w.push(bag.display().to_string());
    if vehicle {
        w.push("--vehicle".into());
        w.push(VEHICLE.into());
    }
    ("nice".into(), w)
}

/// Is the car parked: on the real car (or on stands), standing [`PARKED_FOR`] with nobody
/// driving. A simulator's or a laptop's page is always "parked" (a copied bag).
#[derive(Debug, Default)]
pub struct Parked {
    since: Option<Instant>,
}

impl Parked {
    /// Each loop: `speed` (m/s, `None` unknown), `driving` (any driver sending, or the mux
    /// passing a non-zero command). `Ok` when parked, else why not.
    ///
    /// # Errors
    /// Why the car isn't parked, in words.
    pub fn update(
        &mut self,
        kind: Kind,
        speed: Option<f64>,
        driving: bool,
        now: Instant,
    ) -> Result<(), String> {
        if !matches!(kind, Kind::Real | Kind::Stands) {
            self.since = None;
            return Ok(());
        }
        let standing = speed.is_some_and(|v| v.abs() < PARKED_SPEED);
        if !standing || driving {
            self.since = None;
            return Err(if driving {
                "someone is driving".into()
            } else if speed.is_none() {
                "the speed is unknown".into()
            } else {
                "the car is moving".into()
            });
        }
        let since = *self.since.get_or_insert(now);
        let stood = now.duration_since(since);
        if stood < PARKED_FOR {
            return Err(format!(
                "standing {:.0} s of {:.0}",
                stood.as_secs_f64(),
                PARKED_FOR.as_secs_f64()
            ));
        }
        Ok(())
    }
}

/// One recording, for the list.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct Recording {
    /// Its folder's name in `bags/`.
    pub name: String,
    pub place: String,
    pub step: String,
    pub marks: usize,
    /// `car-fit jobs`' answer (JSON), once asked.
    pub jobs: Option<serde_json::Value>,
    /// The fits already written in its `fit/`.
    pub fits: Vec<String>,
}

/// A `recording.yaml`'s place, step and marks.
fn tags(dir: &Path) -> Option<(String, String, usize)> {
    let text = std::fs::read_to_string(dir.join("recording.yaml")).ok()?;
    let v: serde_json::Value = serde_saphyr::from_str(&text).ok()?;
    Some((
        v["place"].as_str().unwrap_or("").to_owned(),
        v["step"].as_str().unwrap_or("").to_owned(),
        v["marks"].as_array().map_or(0, Vec::len),
    ))
}

/// The newest recordings with tags in `bags`.
#[must_use]
pub fn recordings(bags: &Path) -> Vec<(String, String, String, usize)> {
    let mut found: Vec<(String, String, String, usize)> = std::fs::read_dir(bags)
        .map(|d| {
            d.filter_map(Result::ok)
                .filter_map(|e| {
                    let (place, step, marks) = tags(&e.path())?;
                    Some((
                        e.file_name().to_string_lossy().into_owned(),
                        place,
                        step,
                        marks,
                    ))
                })
                .collect()
        })
        .unwrap_or_default();
    found.sort_by(|a, b| b.0.cmp(&a.0));
    found.truncate(LISTED);
    found
}

/// What the page shows of ⑤ Process.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct ProcessView {
    pub recordings: Vec<Recording>,
    /// `Ok`: may run now; else why not (parked).
    pub parked: Result<(), String>,
    /// The job running: its bag and job, its seconds, its last lines.
    pub running: Option<(String, FitJob, f64)>,
    pub lines: Vec<String>,
    pub said: Option<String>,
}

/// A job running.
#[derive(Debug)]
struct Job {
    bag: String,
    job: FitJob,
    run: Running,
    began: Instant,
    out: String,
}

/// ⑤ Process.
#[derive(Debug)]
pub struct Processing {
    repo: PathBuf,
    parked: Parked,
    parked_now: Result<(), String>,
    jobs: std::collections::BTreeMap<String, serde_json::Value>,
    asking: Option<(String, Receiver<Result<Answer, String>>)>,
    running: Option<Job>,
    lines: Vec<String>,
    said: Option<String>,
    listed: Vec<(String, String, String, usize)>,
    listed_at: Option<Instant>,
    record: Vec<String>,
}

impl Processing {
    #[must_use]
    pub fn new(repo: PathBuf) -> Self {
        Self {
            repo,
            parked: Parked::default(),
            parked_now: Ok(()),
            jobs: std::collections::BTreeMap::new(),
            asking: None,
            running: None,
            lines: Vec::new(),
            said: None,
            listed: Vec::new(),
            listed_at: None,
            record: Vec::new(),
        }
    }

    fn bag(&self, name: &str) -> PathBuf {
        self.repo.join("bags").join(name)
    }

    /// A job is running.
    #[must_use]
    pub fn busy(&self) -> bool {
        self.running.is_some()
    }

    /// Which jobs does this recording allow: `car-fit jobs` on it.
    pub fn ask_jobs(&mut self, bag: &str) {
        if self.asking.is_some() {
            return;
        }
        let (program, words) = car_fit_command(&["jobs"], &PathBuf::from("bags").join(bag), false);
        let mut p = Process::new(program);
        p.args(words).current_dir(&self.repo);
        self.asking = Some((bag.to_owned(), ask(p)));
        self.said = Some(format!("{bag}: asking car-fit what it allows"));
    }

    /// Run a job on a recording: refused unless parked, or with another running.
    pub fn run(&mut self, bag: &str, job: FitJob, now: Instant, stamp: &str) {
        if let Err(why) = &self.parked_now {
            self.said = Some(format!(
                "not now: {why} (Process runs on the car only while parked)"
            ));
            return;
        }
        if self.running.is_some() {
            self.said = Some("a job is running: one at a time".into());
            return;
        }
        if !self.bag(bag).is_dir() {
            self.said = Some(format!("{bag}: no such recording"));
            return;
        }
        let (program, words) =
            car_fit_command(&job.words(), &PathBuf::from("bags").join(bag), true);
        let mut p = Process::new(&program);
        p.args(&words).current_dir(&self.repo);
        match Running::start(p) {
            Ok(run) => {
                self.record
                    .push(format!("{stamp} process {} on {bag}", job.name()));
                self.lines.clear();
                self.said = Some(format!("{} on {bag}: running", job.name()));
                self.running = Some(Job {
                    bag: bag.to_owned(),
                    job,
                    run,
                    began: now,
                    out: String::new(),
                });
            }
            Err(e) => self.said = Some(format!("{program} did not start: {e}")),
        }
    }

    /// STOP: Ctrl-C to the job's group.
    pub fn stop(&mut self, why: &str) {
        if let Some(j) = self.running.as_mut() {
            let _ = j.run.stop(Signal::Interrupt);
            self.said = Some(format!("{} stopped: {why}", j.job.name()));
        }
    }

    /// The session log's new lines.
    pub fn take_record(&mut self) -> Vec<String> {
        std::mem::take(&mut self.record)
    }

    /// Each loop: the parked rule (a job stopped the moment it breaks), answers, the end.
    pub fn step(
        &mut self,
        kind: Kind,
        speed: Option<f64>,
        driving: bool,
        now: Instant,
        stamp: &str,
    ) {
        self.parked_now = self.parked.update(kind, speed, driving, now);
        if let (Err(why), true) = (self.parked_now.clone(), self.running.is_some()) {
            self.stop(&why);
        }
        if self
            .listed_at
            .is_none_or(|t| now.duration_since(t) >= Duration::from_secs(5))
        {
            self.listed_at = Some(now);
            self.listed = recordings(&self.repo.join("bags"));
        }
        if let Some((bag, rx)) = &self.asking {
            if let Ok(answer) = rx.try_recv() {
                let bag = bag.clone();
                self.asking = None;
                match answer {
                    Ok(a) if a.succeeded() => match serde_json::from_str(a.stdout.trim()) {
                        Ok(v) => {
                            self.jobs.insert(bag.clone(), v);
                            self.said = Some(format!("{bag}: what its data allows, below"));
                        }
                        Err(e) => self.said = Some(format!("{bag}: car-fit's answer: {e}")),
                    },
                    Ok(a) => self.said = Some(format!("{bag}: {}", a.stderr.trim())),
                    Err(e) => self.said = Some(e),
                }
            }
        }
        let Some(j) = self.running.as_mut() else {
            return;
        };
        for line in j.run.new_lines() {
            j.out.push_str(&line);
            j.out.push('\n');
            self.lines.push(line);
        }
        let ended = match j.run.ended() {
            Ok(Some(status)) => Some(status.code()),
            Ok(None) => None,
            Err(_) => Some(None),
        };
        let Some(code) = ended else {
            return;
        };
        let Some(mut j) = self.running.take() else {
            return;
        };
        for line in j.run.last_lines(Duration::from_millis(500)) {
            j.out.push_str(&line);
            j.out.push('\n');
            self.lines.push(line);
        }
        let seconds = now.duration_since(j.began).as_secs_f64();
        if code == Some(0) {
            let dir = self.bag(&j.bag).join("fit");
            let file = dir.join(format!("{}.yaml", j.job.name()));
            let written = std::fs::create_dir_all(&dir).and_then(|()| {
                std::fs::write(
                    &file,
                    format!(
                        "# car-fit {} on {} ({stamp}); for the checks, never copied by hand\n{}",
                        j.job.name(),
                        j.bag,
                        j.out
                    ),
                )
            });
            self.said = Some(match written {
                Ok(()) => format!(
                    "{} done in {seconds:.0} s: {}",
                    j.job.name(),
                    file.display()
                ),
                Err(e) => format!("{} done, not written: {e}", j.job.name()),
            });
        } else {
            self.said = Some(format!(
                "{} ended ({code:?}) after {seconds:.0} s",
                j.job.name()
            ));
        }
        self.record.push(format!(
            "{stamp} process {} on {} ended: {code:?}",
            j.job.name(),
            j.bag
        ));
    }

    #[must_use]
    pub fn view(&self, now: Instant) -> ProcessView {
        ProcessView {
            recordings: self
                .listed
                .iter()
                .map(|(name, place, step, marks)| Recording {
                    name: name.clone(),
                    place: place.clone(),
                    step: step.clone(),
                    marks: *marks,
                    jobs: self.jobs.get(name).cloned(),
                    fits: std::fs::read_dir(self.bag(name).join("fit"))
                        .map(|d| {
                            d.filter_map(Result::ok)
                                .map(|e| e.file_name().to_string_lossy().into_owned())
                                .collect()
                        })
                        .unwrap_or_default(),
                })
                .collect(),
            parked: self.parked_now.clone(),
            running: self.running.as_ref().map(|j| {
                (
                    j.bag.clone(),
                    j.job,
                    now.duration_since(j.began).as_secs_f64(),
                )
            }),
            lines: self.lines.iter().rev().take(20).rev().cloned().collect(),
            said: self.said.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parked_needs_ten_still_seconds_with_nobody_driving() {
        let mut p = Parked::default();
        let t = Instant::now();
        assert!(p.update(Kind::Real, Some(0.0), false, t).is_err());
        assert!(p
            .update(Kind::Real, Some(0.01), false, t + Duration::from_secs(5))
            .is_err());
        assert!(p
            .update(Kind::Real, Some(0.0), false, t + Duration::from_secs(11))
            .is_ok());
        // Someone drives: not parked at once, and the ten seconds start again.
        assert!(p
            .update(Kind::Real, Some(0.0), true, t + Duration::from_secs(12))
            .unwrap_err()
            .contains("driving"));
        assert!(p
            .update(Kind::Real, Some(0.0), false, t + Duration::from_secs(13))
            .is_err());
        assert!(p
            .update(Kind::Real, None, false, t + Duration::from_secs(30))
            .is_err());
        assert!(p
            .update(Kind::Real, Some(0.2), false, t + Duration::from_secs(31))
            .is_err());
        // A simulator's or a laptop's page: no car to wait for.
        assert!(p.update(Kind::Sim, Some(3.0), true, t).is_ok());
    }

    #[test]
    fn a_job_is_low_priority_car_fit_on_the_bag() {
        let (p, w) = car_fit_command(&["lag", "--what", "steer"], Path::new("bags/x"), true);
        assert_eq!(p, "nice");
        assert_eq!(&w[..3], &["-n", "19", "cargo"]);
        assert!(w.contains(&"lag".to_owned()) && w.contains(&"bags/x".to_owned()));
        assert_eq!(w.last().map(String::as_str), Some(VEHICLE));
        for j in FitJob::ALL {
            assert_eq!(FitJob::parse(j.name()), Some(j));
        }
    }

    #[test]
    fn not_parked_refuses_a_job() {
        let mut p = Processing::new(std::env::temp_dir());
        let t = Instant::now();
        p.step(Kind::Real, Some(1.0), false, t, "s");
        p.run("x", FitJob::Allan, t, "s");
        assert!(!p.busy());
        assert!(p.view(t).said.unwrap_or_default().contains("moving"));
    }

    #[test]
    fn recordings_are_the_tagged_folders_newest_first() {
        let dir = std::env::temp_dir().join(format!("process-bags-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        for (n, tagged) in [
            ("2026-12-18_1_hall-test", true),
            ("2026-12-18_2_x", false),
            ("2026-12-18_3_lab-watch", true),
        ] {
            std::fs::create_dir_all(dir.join(n)).expect("dir");
            if tagged {
                std::fs::write(
                    dir.join(n).join("recording.yaml"),
                    "place: hall\nstep: test\nmarks:\n  - {at: 1.0, text: \"a\"}\n",
                )
                .expect("w");
            }
        }
        let r = recordings(&dir);
        assert_eq!(r.len(), 2);
        assert_eq!(r[0].0, "2026-12-18_3_lab-watch");
        assert_eq!(
            (r[1].1.as_str(), r[1].2.as_str(), r[1].3),
            ("hall", "test", 1)
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
