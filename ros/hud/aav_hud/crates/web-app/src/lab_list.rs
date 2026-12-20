//! The Lab's checklist (Ben, 19 Dec): a lab session on stands, start to finish, in order.
//! Each step: its button, what it records, what "good" looks like, and a tick. No ROS here:
//! the feed hands in what the page saw ([`Evidence`]) and the person's ticks.
//!
//! | # | Step | Ticked by |
//! |---|---|---|
//! | 1 | Safety on stands: E-STOP, the RC | a person |
//! | 2 | Wheels in the air | the page (WHEELS IN THE AIR) |
//! | 3 | The sensors | a person |
//! | 4 | Record the room, bake (the Bench's buttons open once the room is baked) | the page (baked) |
//! | 5 | The steering's ends (the Rust ESP32 only) | a person (or skipped) |
//! | 6 | Accelerate | the page (a pulse under the 15 % cap) |
//! | 7 | Brake, hold brake | the page (the brake moved) |
//! | 8 | Steering steps ×3 | the page (car-fit's lag, its verdict) |
//! | 9 | The IMU standing still | the page (car-fit's Allan, its verdict) |
//! | 10 | People walk in front | a person |
//! | 11 | Process | the page (both fits in) |
//!
//! The ticks of a session are saved in `<lab>/checklists/<session>.json`, written on every
//! change; `current` there names the session. NEW SESSION starts an empty one (the old file
//! stays). A person's tick always wins over the page's.

use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

use serde::{Deserialize, Serialize};

/// The steps, in a session's order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StepId {
    Safety,
    Wheels,
    Sensors,
    Room,
    SteeringEnds,
    Accelerate,
    Brake,
    SteeringSteps,
    ImuStill,
    Walkers,
    Process,
}

/// One step's card.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Step {
    pub id: StepId,
    pub title: &'static str,
    /// Where its button is.
    pub button: &'static str,
    /// What it records, and where.
    pub records: &'static str,
    /// What "good" looks like.
    pub good: &'static str,
    /// The page ticks it from what it saw (else a person does).
    pub auto: bool,
}

/// Every step, in order.
pub const STEPS: [Step; 11] = [
    Step {
        id: StepId::Safety,
        title: "Safety on stands: the E-STOP and the RC",
        button: "the page's E-STOP (Tests → Bench); the RC transmitter's switch; the first-drive checklist's stands rows",
        records: "the E-STOP press in session.log",
        good: "E-STOP: the wheels stop and stay stopped until a person clears it. RC to manual: the RC drives, this page can't",
        auto: false,
    },
    Step {
        id: StepId::Wheels,
        title: "Wheels in the air",
        button: "Tests → Bench: WHEELS IN THE AIR (a person looks first)",
        records: "session.log",
        good: "every driven wheel clear of the floor; the car chocked on its stands",
        auto: true,
    },
    Step {
        id: StepId::Sensors,
        title: "The sensors",
        button: "Places → Lab: card 1 (the chips); the Car tab says why",
        records: "nothing",
        good: "lidar, IMU, vehicle, throttle and brake OK",
        auto: false,
    },
    Step {
        id: StepId::Room,
        title: "Record the room, bake (opens the Bench's buttons)",
        button: "Places → Lab: card 2, RECORD 30 s 2-3 times (people moved between), BAKE",
        records: "passes/ and scene.yaml in the Lab's folder",
        good: "\"baked from N passes\"; the walls and desks kept, people gone",
        auto: true,
    },
    Step {
        id: StepId::SteeringEnds,
        title: "The steering's ends (only with the Rust ESP32 and its uplink; else skip)",
        button: "Tests → Bench: cards 1-2 (LIMP, MARK, SAVE, CHECK)",
        records: "steering-<time>.txt in the Lab's folder",
        good: "three marks and the limits; CHECK PASSED",
        auto: false,
    },
    Step {
        id: StepId::Accelerate,
        title: "Accelerate",
        button: "Tests → Bench: ACCELERATE (hold 2-3 s, let go; 2 s rest)",
        records: "the pedal's trace in session.log",
        good: "the wheels spin up, then stop; the throttle's peak 15 % or less",
        auto: true,
    },
    Step {
        id: StepId::Brake,
        title: "Brake, hold brake",
        button: "Tests → Bench: BRAKE (hold, let go), HOLD BRAKE (hold)",
        records: "the brake's trace in session.log",
        good: "the brake comes on while held; its delay in the line",
        auto: true,
    },
    Step {
        id: StepId::SteeringSteps,
        title: "Steering steps (3 runs)",
        button: "Tests → Bench: STEERING STEPS (hold about 20 s), three times",
        records: "bags/<time>_lab-steer each run; car-fit lag into its fit/",
        good: "lag + dead time about 0.1 s: fine. 0.2-0.3 s: slower sweeps on RUN ALL's turn-arounds (TODO row 7). Slower: the steering itself",
        auto: true,
    },
    Step {
        id: StepId::ImuStill,
        title: "The IMU standing still (10 min)",
        button: "Places → Lab: IMU STANDING STILL; nobody touches the car or the stands",
        records: "bags/<time>_lab-imu-still; car-fit allan into its fit/ (allan.svg)",
        good: "the same as Betsi's noise (imu_yahboom.yaml)",
        auto: true,
    },
    Step {
        id: StepId::Walkers,
        title: "People walk in front",
        button: "Places → ② Watch, with ● REC on",
        records: "bags/<time>_lab-watch",
        good: "an orange pill per person, the camera names them 'person'; a stop sign named",
        auto: false,
    },
    Step {
        id: StepId::Process,
        title: "Process",
        button: "Places → ⑤ Process (runs by itself after steps 8 and 9)",
        records: "fit/ in each recording",
        good: "both verdicts in this list (steps 8 and 9); copy the Lab's folder and bags/ home",
        auto: true,
    },
];

impl StepId {
    /// Its name, as the page sends it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Safety => "safety",
            Self::Wheels => "wheels",
            Self::Sensors => "sensors",
            Self::SteeringEnds => "steering_ends",
            Self::Accelerate => "accelerate",
            Self::Brake => "brake",
            Self::SteeringSteps => "steering_steps",
            Self::ImuStill => "imu_still",
            Self::Room => "room",
            Self::Walkers => "walkers",
            Self::Process => "process",
        }
    }

    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        STEPS.iter().map(|s| s.id).find(|id| id.name() == s)
    }
}

/// A step's tick.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Tick {
    pub done: bool,
    /// When (UTC).
    pub at: String,
    /// `person` or `page`.
    pub by: String,
    /// What the page saw, or the person's words.
    pub note: String,
}

/// What the page saw this loop, for the page's ticks: each `Some` is that step's note.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Evidence {
    pub wheels: Option<String>,
    pub accelerate: Option<String>,
    pub brake: Option<String>,
    pub steering_steps: Option<String>,
    pub imu_still: Option<String>,
    pub room: Option<String>,
}

/// One session's file.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
struct Saved {
    session: String,
    ticks: BTreeMap<StepId, Tick>,
}

/// The checklist.
#[derive(Debug)]
pub struct Checklist {
    dir: PathBuf,
    saved: Saved,
    said: Option<String>,
}

/// One row of the page's list.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Row {
    pub n: usize,
    #[serde(flatten)]
    pub step: Step,
    pub name: &'static str,
    pub tick: Option<Tick>,
}

/// What the page shows.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ChecklistView {
    pub session: String,
    pub file: String,
    pub rows: Vec<Row>,
    pub done: usize,
    /// The first step not done: the next to do.
    pub next: Option<&'static str>,
    pub said: Option<String>,
}

impl Checklist {
    /// The current session in `<lab>/checklists/`, or a new one named `stamp`.
    #[must_use]
    pub fn open(lab: &Path, stamp: &str) -> Self {
        let dir = lab.join("checklists");
        let current = std::fs::read_to_string(dir.join("current"))
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let saved = current
            .and_then(|s| std::fs::read_to_string(dir.join(format!("{s}.json"))).ok())
            .and_then(|t| serde_json::from_str::<Saved>(&t).ok());
        let mut c = Self {
            dir,
            saved: saved.unwrap_or_default(),
            said: None,
        };
        if c.saved.session.is_empty() {
            c.new_session(stamp);
        }
        c
    }

    fn file(&self) -> PathBuf {
        self.dir.join(format!("{}.json", self.saved.session))
    }

    fn save(&mut self) {
        let written = std::fs::create_dir_all(&self.dir)
            .and_then(|()| std::fs::write(self.dir.join("current"), &self.saved.session))
            .and_then(|()| {
                std::fs::write(
                    self.file(),
                    serde_json::to_string_pretty(&self.saved).unwrap_or_default(),
                )
            });
        if let Err(e) = written {
            self.said = Some(format!("the ticks NOT saved ({e})"));
        }
    }

    /// NEW SESSION: an empty list, the old file kept.
    pub fn new_session(&mut self, stamp: &str) {
        self.saved = Saved {
            session: stamp.to_owned(),
            ticks: BTreeMap::new(),
        };
        self.said = Some(format!("session {stamp}: a new list"));
        self.save();
    }

    /// A person's tick (or untick).
    pub fn tick(&mut self, id: StepId, done: bool, stamp: &str) {
        self.saved.ticks.insert(
            id,
            Tick {
                done,
                at: stamp.to_owned(),
                by: "person".into(),
                note: if done { "ticked" } else { "not done" }.into(),
            },
        );
        self.save();
    }

    /// The page's ticks from what it saw; a person's tick is never changed, and a page's
    /// note only when it says something new.
    pub fn observe(&mut self, e: &Evidence, stamp: &str) {
        let process = match (&e.steering_steps, &e.imu_still) {
            (Some(_), Some(_)) => Some("both fits in: the verdicts on steps 8 and 9".to_owned()),
            _ => None,
        };
        let seen = [
            (StepId::Wheels, &e.wheels),
            (StepId::Accelerate, &e.accelerate),
            (StepId::Brake, &e.brake),
            (StepId::SteeringSteps, &e.steering_steps),
            (StepId::ImuStill, &e.imu_still),
            (StepId::Room, &e.room),
            (StepId::Process, &process),
        ];
        let mut changed = false;
        for (id, note) in seen {
            let Some(note) = note else { continue };
            match self.saved.ticks.get(&id) {
                Some(t) if t.by == "person" || t.note == *note => {}
                _ => {
                    self.saved.ticks.insert(
                        id,
                        Tick {
                            done: true,
                            at: stamp.to_owned(),
                            by: "page".into(),
                            note: note.clone(),
                        },
                    );
                    changed = true;
                }
            }
        }
        if changed {
            self.save();
        }
    }

    #[must_use]
    pub fn view(&self) -> ChecklistView {
        let rows: Vec<Row> = STEPS
            .iter()
            .enumerate()
            .map(|(i, s)| Row {
                n: i + 1,
                step: *s,
                name: s.id.name(),
                tick: self.saved.ticks.get(&s.id).cloned(),
            })
            .collect();
        let is_done = |r: &Row| r.tick.as_ref().is_some_and(|t| t.done);
        ChecklistView {
            session: self.saved.session.clone(),
            file: self.file().display().to_string(),
            done: rows.iter().filter(|r| is_done(r)).count(),
            next: rows.iter().find(|r| !is_done(r)).map(|r| r.name),
            rows,
            said: self.said.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("lab-list-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn every_step_has_a_name_back_and_the_order_is_a_session() {
        for s in STEPS {
            assert_eq!(StepId::parse(s.id.name()), Some(s.id));
            assert!(!s.button.is_empty() && !s.records.is_empty() && !s.good.is_empty());
        }
        assert_eq!(STEPS[0].id, StepId::Safety);
        assert_eq!(STEPS[STEPS.len() - 1].id, StepId::Process);
        assert!(StepId::parse("nonsense").is_none());
    }

    #[test]
    fn ticks_are_saved_per_session_and_come_back() {
        let d = dir("saved");
        let mut c = Checklist::open(&d, "s1");
        c.tick(StepId::Safety, true, "t1");
        let v = c.view();
        assert_eq!((v.done, v.next), (1, Some("wheels")));
        // Opened again (the page restarted): the same session, the same ticks.
        let again = Checklist::open(&d, "s2");
        assert_eq!(again.view().session, "s1");
        assert_eq!(again.view().done, 1);
        // NEW SESSION: empty, the old file kept.
        let mut c = again;
        c.new_session("s3");
        assert_eq!(c.view().done, 0);
        assert!(d.join("checklists").join("s1.json").exists());
        assert_eq!(Checklist::open(&d, "s4").view().session, "s3");
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn the_page_ticks_from_what_it_saw_but_never_over_a_person() {
        let d = dir("observe");
        let mut c = Checklist::open(&d, "s");
        c.tick(StepId::Accelerate, false, "t0");
        let e = Evidence {
            wheels: Some("pressed".into()),
            accelerate: Some("peak 10 %".into()),
            steering_steps: Some("0.12 s: fine".into()),
            ..Evidence::default()
        };
        c.observe(&e, "t1");
        let v = c.view();
        let tick = |n: &str| {
            v.rows
                .iter()
                .find(|r| r.name == n)
                .and_then(|r| r.tick.clone())
        };
        assert_eq!(
            tick("wheels").map(|t| (t.done, t.by)),
            Some((true, "page".into()))
        );
        // A person said not done: it stays so.
        assert_eq!(tick("accelerate").map(|t| t.done), Some(false));
        // Process needs both fits.
        assert!(tick("process").is_none());
        c.observe(
            &Evidence {
                imu_still: Some("same".into()),
                ..e
            },
            "t2",
        );
        assert!(c
            .view()
            .rows
            .iter()
            .any(|r| r.name == "process" && r.tick.is_some()));
        let _ = std::fs::remove_dir_all(&d);
    }
}
