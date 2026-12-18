//! Swapping a slot's part on a virtual car: the order, the time limits and the refusals
//! (docs/designs/2026-12-03_digital-twin.md, section 5). No ROS and no processes: the
//! parts keeper (`parts_keeper`) tells this what it sees (the old part's process, who
//! publishes the slot's topics, the announcements and first messages it hears) and does
//! what it is told (signal, start, stop).
//!
//! ```text
//!  request ──▶ Stopping ──(old process gone)──▶ Leaving ──(old nodes gone)──▶ Starting ──▶ LIVE
//!    SIGINT, 3 s, SIGTERM, 2 s, SIGKILL        at most 5 s, else FAILED     at most 10 s, else FAILED
//! ```
//!
//! The new part starts only once every node of the old one has left the graph: never two
//! publishers on a slot's topic. A new sensor part is LIVE once it has announced itself
//! on `/system/source` and sent its first message; a FAILED slot stays empty (its new part
//! stopped) until a person picks a part. Nothing here touches a safety lock: while a
//! sensor is silent the sensor watchdog holds the car, and lets go by itself.

use std::collections::BTreeMap;
use std::fmt;

use thiserror::Error;

use crate::car::Kind;
use crate::slots::{Needs, Ready, Slot, OFF};

/// s after SIGINT before SIGTERM.
pub const TERM_AFTER: f64 = 3.0;
/// s after SIGINT before SIGKILL (SIGTERM, then 2 s).
pub const KILL_AFTER: f64 = 5.0;
/// s the old part's nodes may take to leave the graph once its process has gone.
pub const LEAVE_WITHIN: f64 = 5.0;
/// s the new part may take to announce itself and send.
pub const READY_WITHIN: f64 = 10.0;

/// `SensorSource.REAL` and `SensorSource.SIM`: a slot's source before anything announces.
pub const REAL: u8 = 0;
pub const SIM: u8 = 1;

/// A slot's state: `PartSlot.msg`'s `state`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Live,
    Swapping,
    Failed,
}

impl State {
    /// `PartSlot.LIVE` (0), `SWAPPING` (1) or `FAILED` (2).
    pub fn code(self) -> u8 {
        match self {
            State::Live => 0,
            State::Swapping => 1,
            State::Failed => 2,
        }
    }
}

impl fmt::Display for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            State::Live => "LIVE",
            State::Swapping => "SWAPPING",
            State::Failed => "FAILED",
        })
    }
}

/// A signal for the old part's process group, in this order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    Interrupt,
    Terminate,
    Kill,
}

/// What the keeper must do for a slot.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Order {
    /// Signal the slot's running part's process group.
    Signal(Signal),
    /// Start this part (`Slot::command`) as its own process group.
    Start(String),
    /// Stop the slot's new part: it didn't come up in time.
    Stop,
}

/// Why a swap is refused.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum Refusal {
    #[error(
        "the real car runs no parts keeper: it changes parts by restarting with another car file"
    )]
    RealCar,
    #[error("no slot '{0}' in this car")]
    NoSlot(String),
    #[error("{0} is not swapped while the car runs: restart with another car file")]
    NotHeld(String),
    #[error("{slot}: '{part}' is not one of {}", allowed.join(", "))]
    NotAllowed {
        slot: String,
        part: String,
        allowed: Vec<String>,
    },
    #[error("{0} is swapping already: wait for LIVE or FAILED")]
    Busy(String),
    #[error("{slot} is already {part}")]
    Already { slot: String, part: String },
}

/// One slot as `/system/parts` shows it: `PartSlot.msg`.
#[derive(Clone, Debug, PartialEq)]
pub struct SlotView {
    pub slot: String,
    pub part: String,
    pub source: u8,
    pub state: State,
    pub why: String,
    pub swapped_by: String,
    /// When the last swap was asked (the keeper's clock, s); None: the car started with it.
    pub swapped_at: Option<f64>,
    /// The parts a swap may pick: empty when the slot isn't swapped while the car runs.
    pub allowed: Vec<String>,
    /// The virtual sensor's component in one line (`PartSlot.component`); empty: none.
    pub component: String,
}

impl SlotView {
    /// Each slot LIVE with its car file part, as the car announcer says when no keeper
    /// runs: nothing swaps, so `allowed` is empty.
    pub fn from_car_file(slots: &[Slot], kind: Kind) -> Vec<SlotView> {
        slots
            .iter()
            .map(|s| SlotView {
                slot: s.name.clone(),
                part: s.part.clone(),
                source: default_source(kind),
                state: State::Live,
                why: String::new(),
                swapped_by: String::new(),
                swapped_at: None,
                allowed: Vec::new(),
                component: s.component.clone().unwrap_or_default(),
            })
            .collect()
    }
}

fn default_source(kind: Kind) -> u8 {
    match kind {
        Kind::Real => REAL,
        Kind::Virtual => SIM,
    }
}

/// What the keeper sees of one slot now.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Seen {
    /// The slot's part's process group still runs.
    pub old_running: bool,
    /// The nodes publishing the slot's topics now.
    pub publishers: Vec<String>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    Stopping { since: f64, sent: Signal },
    Leaving { since: f64 },
    Starting { since: f64 },
}

#[derive(Clone, Debug, PartialEq)]
struct Swap {
    to: String,
    phase: Phase,
    /// The old part's nodes: those publishing the slot's topics when the swap began.
    old_nodes: Vec<String>,
    needs: Needs,
    message_at: Option<f64>,
}

#[derive(Clone, Debug)]
struct Held {
    slot: Slot,
    /// The keeper holds it: starts its part and swaps it.
    held: bool,
    view: SlotView,
    swap: Option<Swap>,
}

/// A car's parts, as the keeper holds them.
#[derive(Clone, Debug)]
pub struct Keeper {
    kind: Kind,
    slots: Vec<Held>,
    /// Each announcer's newest `/system/source` announcement: when, and (topic, source).
    heard: BTreeMap<String, (f64, Vec<(String, u8)>)>,
    changed: bool,
}

impl Keeper {
    /// A keeper for a car of `kind` with these slots; it holds those named in `held`
    /// (the ones the launch left to it).
    pub fn new(kind: Kind, slots: Vec<Slot>, held: &[String]) -> Self {
        let mut views = SlotView::from_car_file(&slots, kind).into_iter();
        let slots = slots
            .into_iter()
            .map(|slot| {
                let held = kind == Kind::Virtual && held.contains(&slot.name);
                let mut view = views.next().unwrap_or_else(|| SlotView {
                    slot: slot.name.clone(),
                    part: slot.part.clone(),
                    source: default_source(kind),
                    state: State::Live,
                    why: String::new(),
                    swapped_by: String::new(),
                    swapped_at: None,
                    allowed: Vec::new(),
                    component: slot.component.clone().unwrap_or_default(),
                });
                if held {
                    view.allowed = slot.allowed.clone();
                }
                Held {
                    slot,
                    held,
                    view,
                    swap: None,
                }
            })
            .collect();
        Keeper {
            kind,
            slots,
            heard: BTreeMap::new(),
            changed: true,
        }
    }

    /// The slots the keeper holds.
    pub fn held(&self) -> impl Iterator<Item = &Slot> {
        self.slots.iter().filter(|h| h.held).map(|h| &h.slot)
    }

    /// Every slot, as `/system/parts` shows it, in the car file's order.
    pub fn views(&self) -> Vec<SlotView> {
        self.slots.iter().map(|h| h.view.clone()).collect()
    }

    /// Whether a view changed since the last call (publish `/system/parts` again).
    pub fn take_changed(&mut self) -> bool {
        std::mem::take(&mut self.changed)
    }

    fn find(&mut self, slot: &str) -> Result<&mut Held, Refusal> {
        self.slots
            .iter_mut()
            .find(|h| h.slot.name == slot)
            .ok_or_else(|| Refusal::NoSlot(slot.to_owned()))
    }

    /// Starts a held slot's first part at start-up (no old part): `part`, else the car
    /// file's.
    pub fn start(&mut self, slot: &str, part: Option<&str>, now: f64) -> Vec<Order> {
        let Ok(h) = self.find(slot) else {
            return Vec::new();
        };
        if !h.held {
            return Vec::new();
        }
        let to = part
            .filter(|p| h.slot.allows(p))
            .unwrap_or(&h.slot.part)
            .to_owned();
        h.view.part = to.clone();
        h.view.state = State::Swapping;
        h.view.why = format!("starting {to}");
        h.swap = Some(Swap {
            to: to.clone(),
            phase: Phase::Leaving { since: now },
            old_nodes: Vec::new(),
            needs: h.slot.needs(&to),
            message_at: None,
        });
        self.changed = true;
        Vec::new()
    }

    /// A swap asked for (`/system/swap_part`): refused with why, or begun.
    ///
    /// # Errors
    ///
    /// A [`Refusal`] when the car is the real one, or the slot is unknown, not held, busy, already
    /// that part, or the part is not allowed there.
    pub fn request(
        &mut self,
        slot: &str,
        part: &str,
        who: &str,
        now: f64,
        seen: &Seen,
    ) -> Result<Vec<Order>, Refusal> {
        if self.kind == Kind::Real {
            return Err(Refusal::RealCar);
        }
        let h = self.find(slot)?;
        if !h.held {
            return Err(Refusal::NotHeld(slot.to_owned()));
        }
        if !h.slot.allows(part) {
            return Err(Refusal::NotAllowed {
                slot: slot.to_owned(),
                part: part.to_owned(),
                allowed: h.slot.allowed.clone(),
            });
        }
        if h.swap.is_some() {
            return Err(Refusal::Busy(slot.to_owned()));
        }
        if h.view.state == State::Live && h.view.part == part {
            return Err(Refusal::Already {
                slot: slot.to_owned(),
                part: part.to_owned(),
            });
        }
        let from = std::mem::replace(&mut h.view.part, part.to_owned());
        let (phase, orders) = if seen.old_running {
            (
                Phase::Stopping {
                    since: now,
                    sent: Signal::Interrupt,
                },
                vec![Order::Signal(Signal::Interrupt)],
            )
        } else {
            (Phase::Leaving { since: now }, Vec::new())
        };
        h.view.state = State::Swapping;
        h.view.why = format!("stopping {from}");
        h.view.swapped_by = who.to_owned();
        h.view.swapped_at = Some(now);
        h.swap = Some(Swap {
            to: part.to_owned(),
            phase,
            old_nodes: seen.publishers.clone(),
            needs: h.slot.needs(part),
            message_at: None,
        });
        self.changed = true;
        Ok(orders)
    }

    /// An announcement heard on `/system/source`: `entries` are (topic, source).
    pub fn hear_announcement(&mut self, announcer: &str, entries: Vec<(String, u8)>, now: f64) {
        self.heard.insert(announcer.to_owned(), (now, entries));
    }

    /// A message heard on `topic` (a slot's `ready_topic`).
    pub fn hear_message(&mut self, topic: &str, now: f64) {
        for h in &mut self.slots {
            if let Some(swap) = &mut h.swap {
                let starting = matches!(swap.phase, Phase::Starting { since } if now >= since);
                if starting && swap.needs.ready == Ready::Message(topic.to_owned()) {
                    swap.message_at.get_or_insert(now);
                }
            }
        }
    }

    /// One step of `slot`'s swap, if one runs: what to do now.
    pub fn tick(&mut self, slot: &str, now: f64, seen: &Seen) -> Vec<Order> {
        let heard = &self.heard;
        let Some(h) = self.slots.iter_mut().find(|h| h.slot.name == slot) else {
            return Vec::new();
        };
        let Some(swap) = h.swap.as_mut() else {
            return Vec::new();
        };
        let name = h.slot.name.clone();
        let mut orders = Vec::new();
        let mut outcome: Option<Result<Option<u8>, String>> = None;
        match swap.phase {
            Phase::Stopping { since, sent } => {
                let after = now - since;
                if !seen.old_running {
                    swap.phase = Phase::Leaving { since: now };
                    h.view.why = "waiting for the old part to leave the graph".into();
                    self.changed = true;
                } else if sent == Signal::Interrupt && after >= TERM_AFTER {
                    swap.phase = Phase::Stopping {
                        since,
                        sent: Signal::Terminate,
                    };
                    orders.push(Order::Signal(Signal::Terminate));
                } else if sent == Signal::Terminate && after >= KILL_AFTER {
                    swap.phase = Phase::Stopping {
                        since,
                        sent: Signal::Kill,
                    };
                    orders.push(Order::Signal(Signal::Kill));
                } else if sent == Signal::Kill && after >= KILL_AFTER + LEAVE_WITHIN {
                    outcome = Some(Err(format!("the old {name} part didn't stop")));
                }
            }
            Phase::Leaving { since } => {
                let old_left = !seen.publishers.iter().any(|p| swap.old_nodes.contains(p));
                if old_left && swap.to == OFF {
                    outcome = Some(Ok(None));
                } else if old_left {
                    swap.phase = Phase::Starting { since: now };
                    h.view.why = format!("starting {}", swap.to);
                    self.changed = true;
                    orders.push(Order::Start(swap.to.clone()));
                } else if now - since >= LEAVE_WITHIN {
                    outcome = Some(Err(format!(
                        "the old {name} part didn't leave the graph in {LEAVE_WITHIN:.0} s"
                    )));
                }
            }
            Phase::Starting { since } => {
                // Its own say: an announcer that now publishes the slot's topic, heard
                // since the part started (an older one is the old part's).
                let said = seen.publishers.iter().find_map(|p| {
                    let (at, entries) = heard.get(p)?;
                    let source = entries
                        .iter()
                        .find(|(t, _)| h.slot.topics.contains(t))
                        .map(|(_, s)| *s)?;
                    (*at >= since).then_some(source)
                });
                let announced = !swap.needs.announcement || said.is_some();
                let ready = match &swap.needs.ready {
                    Ready::Message(_) => swap.message_at.is_some(),
                    Ready::Publisher => !seen.publishers.is_empty(),
                    Ready::Now => true,
                };
                if announced && ready {
                    outcome = Some(Ok(said));
                } else if now - since >= READY_WITHIN {
                    let mut missing = Vec::new();
                    if !announced {
                        missing.push("no announcement on /system/source".to_owned());
                    }
                    if !ready {
                        missing.push(match &swap.needs.ready {
                            Ready::Message(t) => format!("no message on {t}"),
                            _ => format!("no publisher on {}", h.slot.topics.join(", ")),
                        });
                    }
                    orders.push(Order::Stop);
                    outcome = Some(Err(format!(
                        "{} in {READY_WITHIN:.0} s",
                        missing.join(" and ")
                    )));
                }
            }
        }
        match outcome {
            Some(Ok(source)) => {
                h.view.state = State::Live;
                h.view.why.clear();
                if let Some(source) = source {
                    h.view.source = source;
                }
                h.swap = None;
                self.changed = true;
            }
            Some(Err(why)) => {
                h.view.state = State::Failed;
                h.view.why = why;
                h.swap = None;
                self.changed = true;
            }
            None => {}
        }
        orders
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::slots::slots_from_yaml;

    const VIRTUAL: &str = include_str!("../../../../aav_description/config/cars/virtual.yaml");

    fn keeper(kind: Kind) -> Keeper {
        let slots = slots_from_yaml(VIRTUAL).expect("reads");
        Keeper::new(kind, slots, &["gps".to_owned(), "follower".to_owned()])
    }

    fn seen(running: bool, publishers: &[&str]) -> Seen {
        Seen {
            old_running: running,
            publishers: publishers.iter().map(|p| (*p).to_owned()).collect(),
        }
    }

    fn view(k: &Keeper, slot: &str) -> SlotView {
        k.views()
            .into_iter()
            .find(|v| v.slot == slot)
            .expect("the slot")
    }

    fn gps_announced(k: &mut Keeper, now: f64) {
        k.hear_announcement("sim_gps", vec![("/sensors/gps/fix".into(), SIM)], now);
    }

    /// A keeper whose gps is LIVE with real, at t = 1.
    fn live() -> Keeper {
        let mut k = keeper(Kind::Virtual);
        k.start("gps", None, 0.0);
        assert_eq!(
            k.tick("gps", 0.0, &seen(false, &[])),
            [Order::Start("real".into())]
        );
        gps_announced(&mut k, 0.5);
        k.hear_message("/sensors/gps/fix", 0.6);
        assert!(k.tick("gps", 1.0, &seen(true, &["sim_gps"])).is_empty());
        assert_eq!(view(&k, "gps").state, State::Live);
        k
    }

    #[test]
    fn refused_on_a_real_car() {
        let mut k = keeper(Kind::Real);
        assert_eq!(
            k.request("gps", "world", "web", 0.0, &Seen::default()),
            Err(Refusal::RealCar)
        );
        assert!(
            k.held().next().is_none(),
            "a real car's keeper holds nothing"
        );
        assert!(view(&k, "gps").allowed.is_empty());
        assert_eq!(view(&k, "gps").source, REAL);
    }

    #[test]
    fn refused_for_a_part_not_allowed_and_the_other_refusals() {
        let mut k = live();
        let none = Seen::default();
        assert_eq!(
            k.request("gps", "moon", "web", 2.0, &none),
            Err(Refusal::NotAllowed {
                slot: "gps".into(),
                part: "moon".into(),
                allowed: vec!["real".into(), "world".into(), "off".into()]
            })
        );
        assert_eq!(
            k.request("wings", "x", "web", 2.0, &none),
            Err(Refusal::NoSlot("wings".into()))
        );
        assert_eq!(
            k.request("localization", "gps_ekf", "web", 2.0, &none),
            Err(Refusal::NotHeld("localization".into()))
        );
        assert_eq!(
            k.request("gps", "real", "web", 2.0, &none),
            Err(Refusal::Already {
                slot: "gps".into(),
                part: "real".into()
            })
        );
        assert!(k.request("gps", "world", "web", 2.0, &none).is_ok());
        assert_eq!(
            k.request("gps", "off", "web", 2.1, &none),
            Err(Refusal::Busy("gps".into()))
        );
        assert_eq!(
            Refusal::NotAllowed {
                slot: "gps".into(),
                part: "moon".into(),
                allowed: vec!["real".into(), "world".into()]
            }
            .to_string(),
            "gps: 'moon' is not one of real, world"
        );
    }

    #[test]
    fn a_swap_stops_waits_starts_and_goes_live() {
        let mut k = live();
        k.take_changed();
        let orders = k.request("gps", "world", "ben", 10.0, &seen(true, &["sim_gps"]));
        assert_eq!(orders, Ok(vec![Order::Signal(Signal::Interrupt)]));
        let v = view(&k, "gps");
        assert_eq!((v.state, v.part.as_str()), (State::Swapping, "world"));
        assert_eq!((v.swapped_by.as_str(), v.swapped_at), ("ben", Some(10.0)));
        assert!(k.take_changed());
        // Still running at 3 s: SIGTERM; at 5 s: SIGKILL.
        assert!(k.tick("gps", 11.0, &seen(true, &["sim_gps"])).is_empty());
        assert_eq!(
            k.tick("gps", 13.0, &seen(true, &["sim_gps"])),
            [Order::Signal(Signal::Terminate)]
        );
        assert_eq!(
            k.tick("gps", 15.0, &seen(true, &["sim_gps"])),
            [Order::Signal(Signal::Kill)]
        );
        // Gone, but its node is still in the graph: nothing starts.
        assert!(k.tick("gps", 15.2, &seen(false, &["sim_gps"])).is_empty());
        assert!(k.tick("gps", 15.4, &seen(false, &["sim_gps"])).is_empty());
        assert_eq!(
            k.tick("gps", 15.6, &seen(false, &[])),
            [Order::Start("world".into())]
        );
        // The old announcement (heard at 0.5) and a message before the start don't count.
        k.hear_message("/sensors/gps/fix", 15.5);
        assert!(k.tick("gps", 16.0, &seen(false, &["sim_gps"])).is_empty());
        k.hear_message("/sensors/gps/fix", 16.1);
        assert!(k.tick("gps", 16.2, &seen(false, &["sim_gps"])).is_empty());
        assert_eq!(view(&k, "gps").state, State::Swapping, "not announced yet");
        gps_announced(&mut k, 16.3);
        assert!(k.tick("gps", 16.4, &seen(false, &["sim_gps"])).is_empty());
        let v = view(&k, "gps");
        assert_eq!(
            (v.state, v.part.as_str(), v.source),
            (State::Live, "world", SIM)
        );
        assert!(v.why.is_empty());
    }

    #[test]
    fn failed_after_10_s_with_no_first_message() {
        let mut k = live();
        k.request("gps", "world", "web", 10.0, &seen(false, &[]))
            .expect("begun");
        assert_eq!(
            k.tick("gps", 10.1, &seen(false, &[])),
            [Order::Start("world".into())]
        );
        gps_announced(&mut k, 11.0);
        assert!(k.tick("gps", 20.0, &seen(false, &["sim_gps"])).is_empty());
        assert_eq!(
            k.tick("gps", 20.2, &seen(false, &["sim_gps"])),
            [Order::Stop]
        );
        let v = view(&k, "gps");
        assert_eq!(v.state, State::Failed);
        assert_eq!(v.why, "no message on /sensors/gps/fix in 10 s");
        // A person picks a part again: allowed after FAILED, even the same one.
        assert!(k
            .request("gps", "world", "web", 21.0, &seen(false, &[]))
            .is_ok());
    }

    #[test]
    fn failed_after_10_s_with_no_announcement() {
        let mut k = live();
        k.request("gps", "world", "web", 10.0, &seen(false, &[]))
            .expect("begun");
        k.tick("gps", 10.1, &seen(false, &[]));
        k.hear_message("/sensors/gps/fix", 10.5);
        assert_eq!(
            k.tick("gps", 20.2, &seen(false, &["sim_gps"])),
            [Order::Stop]
        );
        assert_eq!(
            view(&k, "gps").why,
            "no announcement on /system/source in 10 s"
        );
        // An announcement that comes late changes nothing.
        gps_announced(&mut k, 21.0);
        assert!(k.tick("gps", 21.1, &seen(false, &["sim_gps"])).is_empty());
        assert_eq!(view(&k, "gps").state, State::Failed);
    }

    #[test]
    fn failed_if_the_old_part_doesnt_leave_in_5_s() {
        let mut k = live();
        k.request("gps", "world", "web", 10.0, &seen(true, &["sim_gps"]))
            .expect("begun");
        k.tick("gps", 10.5, &seen(false, &["sim_gps"]));
        assert!(k.tick("gps", 15.4, &seen(false, &["sim_gps"])).is_empty());
        assert!(k.tick("gps", 15.5, &seen(false, &["sim_gps"])).is_empty());
        let v = view(&k, "gps");
        assert_eq!(v.state, State::Failed);
        assert_eq!(v.why, "the old gps part didn't leave the graph in 5 s");
    }

    #[test]
    fn never_two_publishers() {
        // Whatever the timing, no Start while an old node still publishes.
        let mut k = live();
        k.request("gps", "world", "web", 10.0, &seen(true, &["sim_gps"]))
            .expect("begun");
        let mut t = 10.0;
        while t < 30.0 {
            let running = t < 12.0;
            let orders = k.tick("gps", t, &seen(running, &["sim_gps", "other"]));
            assert!(
                !orders.iter().any(|o| matches!(o, Order::Start(_))),
                "started at {t} beside the old part"
            );
            t += 0.1;
        }
        assert_eq!(view(&k, "gps").state, State::Failed);
    }

    #[test]
    fn off_starts_nothing_and_is_live_once_the_old_part_left() {
        let mut k = live();
        k.request("gps", "off", "web", 10.0, &seen(true, &["sim_gps"]))
            .expect("begun");
        k.tick("gps", 10.5, &seen(false, &[]));
        assert!(k.tick("gps", 10.6, &seen(false, &[])).is_empty());
        let v = view(&k, "gps");
        assert_eq!((v.state, v.part.as_str()), (State::Live, "off"));
    }

    #[test]
    fn a_follower_is_live_once_it_publishes() {
        let mut k = keeper(Kind::Virtual);
        k.start("follower", Some("mpc"), 0.0);
        assert_eq!(
            k.tick("follower", 0.0, &seen(false, &[])),
            [Order::Start("mpc".into())]
        );
        assert!(k.tick("follower", 1.0, &seen(true, &[])).is_empty());
        assert_eq!(view(&k, "follower").state, State::Swapping);
        k.tick("follower", 2.0, &seen(true, &["mpc"]));
        let v = view(&k, "follower");
        assert_eq!((v.state, v.part.as_str()), (State::Live, "mpc"));
        assert_eq!(v.swapped_at, None, "the car started with it");
    }

    #[test]
    fn the_announcer_shows_the_car_file_read_only() {
        let slots = slots_from_yaml(VIRTUAL).expect("reads");
        let views = SlotView::from_car_file(&slots, Kind::Virtual);
        // follower, gps, imu, lidar, localization, radar, wheels (RavenBody step 4).
        assert_eq!(views.len(), 7);
        assert_eq!(views[2].component, "imu_yahboom, imu_link, 200 Hz, seed 11");
        assert!(views
            .iter()
            .all(|v| v.state == State::Live && v.allowed.is_empty() && v.source == SIM));
    }
}
