//! Virtual things (the peer-to-peer world, `docs/designs/2026-12-14_p2p-world.md` section
//! 6): people and cones from other peers, on `/world/virtual/things`.
//!
//! **They only ever add caution.** They get a tracker of their own ([`VirtualTracker`]),
//! which never shares state with the real things' (no virtual id can reset a real
//! person's "moving" history), and only their final answers join the real ones
//! ([`join`]): one more obstacle stop, a hold OR'd in. Silence holds the car (WAIT,
//! `virtual silent`), clearing by itself when they speak again.
//!
//! ```text
//!  /world/things ─────────► the real tracker ──► stops, moving ─┐
//!                                                               ├─► World ─► Behaviour
//!  /world/virtual/things ─► VirtualTracker ───► VirtualAnswer ──┘  (join: only adds)
//! ```

use crate::machine::{Stop, StopReason, World};
use crate::paths::{
    moving_ahead, moving_near, Car, Crossing, Lane, MovingFor, Nearby, Point, Seen, MOVING,
};

/// What the virtual things say this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VirtualAnswer {
    /// x (m, base_link) of the nearest moving virtual thing in the lane ahead (inf: none).
    pub obstacle: f64,
    /// Something virtual moving near holds the car.
    pub holds: bool,
    /// s: when the last list came (the node's clock).
    pub heard: f64,
}

impl VirtualAnswer {
    /// Never heard: silent from the start, so the car holds until the first list.
    #[must_use]
    pub fn never() -> Self {
        VirtualAnswer {
            obstacle: f64::INFINITY,
            holds: false,
            heard: f64::NEG_INFINITY,
        }
    }
}

/// The virtual things' own tracker: their own "moving long enough", never the real one's.
#[derive(Debug, Clone, PartialEq)]
pub struct VirtualTracker {
    moving_for: MovingFor,
    answer: VirtualAnswer,
}

/// Where the car is and what it drives, for one list.
#[derive(Debug, Clone, Copy)]
pub struct Around<'a> {
    /// The car in odom.
    pub car: Car,
    /// m/s, forward.
    pub speed: f64,
    /// The lane straight ahead.
    pub lane: Lane,
    /// The road ahead in base_link.
    pub road: &'a [Point],
    /// The moving hold's reach.
    pub nearby: Nearby,
}

impl VirtualTracker {
    /// `settle`: s a thing must move before it counts (as the real tracker's).
    #[must_use]
    pub fn new(settle: f64) -> Self {
        VirtualTracker {
            moving_for: MovingFor::new(settle, MOVING),
            answer: VirtualAnswer::never(),
        }
    }

    /// One `/world/virtual/things` list at `now`: `(id, coasting, seen)` each, odom.
    pub fn update(&mut self, now: f64, things: &[(u32, bool, Seen)], at: Around<'_>) {
        let sure = self.moving_for.update(now, things);
        let obstacle = moving_ahead(
            &sure,
            at.car,
            at.lane,
            MOVING,
            at.speed.max(0.0),
            Some(Crossing::default()),
        );
        let near = moving_near(
            &sure,
            at.car,
            at.lane.front,
            at.road,
            at.lane.half_width,
            at.nearby,
        );
        self.answer = VirtualAnswer {
            obstacle,
            holds: near.is_finite(),
            heard: now,
        };
    }

    /// The newest answer.
    #[must_use]
    pub fn answer(&self) -> VirtualAnswer {
        self.answer
    }
}

/// How the virtual answer joins this tick's world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JoinSettings {
    /// m ahead of base_link: the front bumper.
    pub front: f64,
    /// m kept before an obstacle.
    pub stop_gap: f64,
    /// s: older than this, the virtual things are silent, and the car holds.
    pub timeout: f64,
}

/// The virtual answer into `world`: **only adds**. Silent: a hold (`virtual_silent`).
/// Else its obstacle as one more stop, its hold OR'd into `moving`. Nothing real is
/// removed, moved or weakened.
pub fn join(world: &mut World, answer: &VirtualAnswer, s: JoinSettings) {
    if world.now - answer.heard > s.timeout {
        world.virtual_silent = true;
        return;
    }
    if answer.obstacle.is_finite() {
        world.stops.push(Stop::new(
            StopReason::Obstacle,
            answer.obstacle - s.front - s.stop_gap,
        ));
    }
    world.moving |= answer.holds;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::{Behaviour, Lock, Settings, State};
    use ego_core::stop_law::StopCurve;

    fn machine() -> Behaviour {
        let curve = StopCurve::from_car_model(
            &ego_core::car_model::ActuatorConfig::default(),
            2.0,
            2.0,
            ego_core::stop_law::INPUT_DELAY,
            Some(&ego_core::car_model::SpeedLoopConfig::default()),
        )
        .expect("the stopping law");
        Behaviour::new(curve, Settings::default()).expect("the machine")
    }

    const JOIN: JoinSettings = JoinSettings {
        front: 1.7,
        stop_gap: 1.0,
        timeout: 1.0,
    };

    /// A small random number source (no crate): xorshift.
    struct Dice(u64);

    impl Dice {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0
        }
        fn unit(&mut self) -> f64 {
            (self.next() % 10_000) as f64 / 10_000.0
        }
    }

    /// A real scene, tick by tick (10 Hz), as a drive goes: the car cruises, slows for
    /// the next sign or obstacle as a driver would (it can stop in the room left), stands
    /// at it with its lock on for a while, then it clears and the next comes; something
    /// moving near now and then.
    fn real_scene(dice: &mut Dice, ticks: usize) -> Vec<World> {
        let mut speed: f64 = 2.0;
        let mut left = 20.0 + 30.0 * dice.unit();
        let mut reason = StopReason::Obstacle;
        let mut standing = 0.0;
        let mut scenes = Vec::with_capacity(ticks);
        for k in 0..ticks {
            let now = k as f64 * 0.1;
            let mut w = World::at(now);
            let room = (2.0 * 1.0 * left.max(0.0)).sqrt();
            speed = (speed + 0.4 * (dice.unit() - 0.5))
                .clamp(0.0, 3.0)
                .min(room);
            if left < 0.3 {
                speed = 0.0;
            }
            left -= speed * 0.1;
            w.speed = Some(speed);
            w.odom_age = 0.05;
            w.goal_active = true;
            w.stops.push(Stop::new(reason, left));
            if speed < 0.05 && left < 0.5 {
                standing += 0.1;
                w.locks.insert(match reason {
                    StopReason::Sign => Lock::StopSign,
                    _ => Lock::StopZone,
                });
                if reason == StopReason::Sign {
                    w.sign_age = 0.0;
                }
            }
            if standing > 3.0 {
                // It cleared (or the sign was served): the next one.
                standing = 0.0;
                left = 20.0 + 30.0 * dice.unit();
                reason = if dice.unit() < 0.5 {
                    StopReason::Obstacle
                } else {
                    StopReason::Sign
                };
            }
            w.moving = dice.unit() < 0.02;
            scenes.push(w);
        }
        scenes
    }

    /// A random virtual list's answer at each tick (some ticks silent).
    fn virtual_answers(dice: &mut Dice, scenes: &[World]) -> Vec<VirtualAnswer> {
        let mut heard = 0.0;
        scenes
            .iter()
            .map(|w| {
                if dice.unit() > 0.02 {
                    heard = w.now;
                }
                VirtualAnswer {
                    obstacle: if dice.unit() < 0.3 {
                        3.0 + 40.0 * dice.unit()
                    } else {
                        f64::INFINITY
                    },
                    holds: dice.unit() < 0.05,
                    heard,
                }
            })
            .collect()
    }

    fn stopping(state: State) -> bool {
        matches!(
            state,
            State::Approach | State::Stopped | State::Wait | State::Ask
        )
    }

    /// The cap as a speed limit: 0.0 means none.
    fn limit(cap: f64) -> f64 {
        if cap == 0.0 {
            f64::INFINITY
        } else {
            cap
        }
    }

    #[test]
    fn on_recorded_sequences_virtual_things_never_start_a_real_stop_later() {
        // G5, on sequences (the review's R1): 200 scenes of 60 s, each run twice through
        // its own machine, real alone and real with random virtual lists joined. Every
        // real stop or hold starts no later with them, and a stop binds at least as near.
        let mut worst = f64::NEG_INFINITY;
        for seed in 1..=200_u64 {
            let mut dice = Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let scenes = real_scene(&mut dice, 600);
            let answers = virtual_answers(&mut dice, &scenes);
            let mut alone = machine();
            let mut joined = machine();
            let mut real_stopping = false;
            for (w, a) in scenes.iter().zip(&answers) {
                let real = alone.step(w);
                let mut with = w.clone();
                join(&mut with, a, JOIN);
                let both = joined.step(&with);
                // The moment a real stop or hold starts, the joined car is stopping too, or
                // still rising in GO from a virtual hold (its limit is checked below).
                if stopping(real.state) && !real_stopping {
                    assert!(
                        stopping(both.state) || both.state == State::Go,
                        "seed {seed}, t {:.1}: real {} ({}) cap {} left {}, joined {} ({}) cap {} left {}",
                        w.now,
                        real.state,
                        real.reason,
                        real.cap,
                        real.left,
                        both.state,
                        both.reason,
                        both.cap,
                        both.left
                    );
                }
                real_stopping = stopping(real.state);
                // Joined, the binding stop is never further away than the real one.
                assert!(both.left <= real.left + 1e-9, "seed {seed}, t {:.1}", w.now);
                // While the real car is stopping, the joined car's limit is no higher.
                if stopping(real.state) {
                    worst = worst.max(limit(both.cap) - limit(real.cap));
                    assert!(
                        limit(both.cap) <= limit(real.cap) + 1e-9,
                        "seed {seed}, t {:.1}: cap {} over {}",
                        w.now,
                        both.cap,
                        real.cap
                    );
                }
            }
        }
        println!("the joined car's limit over the real one's, at worst: {worst:.3} m/s");
    }

    #[test]
    fn join_only_adds() {
        let mut w = World::at(10.0);
        w.stops.push(Stop::new(StopReason::Sign, 12.0));
        let before = w.clone();
        join(
            &mut w,
            &VirtualAnswer {
                obstacle: f64::INFINITY,
                holds: false,
                heard: 9.9,
            },
            JOIN,
        );
        assert_eq!(w, before);
        join(
            &mut w,
            &VirtualAnswer {
                obstacle: 8.0,
                holds: true,
                heard: 9.9,
            },
            JOIN,
        );
        assert_eq!(w.stops.len(), 2);
        assert!(w.moving);
        assert!(w.stops.contains(&before.stops[0]));
    }

    #[test]
    fn silence_holds_and_clears_by_itself() {
        let mut b = machine();
        let mut tracker = VirtualTracker::new(1.5);
        let mut w = World::at(0.0);
        w.speed = Some(0.0);
        w.odom_age = 0.05;
        // Never heard: held.
        join(&mut w, &tracker.answer(), JOIN);
        let d = b.step(&w);
        assert_eq!(d.state, State::Wait);
        assert_eq!(d.reason.to_string(), "virtual silent");
        // Heard (nothing there): the hold clears after its release time.
        let lane = Lane {
            front: 1.7,
            half_width: 0.8,
            reach: 30.0,
        };
        let mut last = d;
        for k in 1..=60 {
            let now = f64::from(k) * 0.1;
            tracker.update(
                now,
                &[],
                Around {
                    car: (0.0, 0.0, 0.0),
                    speed: 0.0,
                    lane,
                    road: &[],
                    nearby: Nearby::default(),
                },
            );
            let mut w = World::at(now);
            w.speed = Some(0.0);
            w.odom_age = 0.05;
            join(&mut w, &tracker.answer(), JOIN);
            last = b.step(&w);
        }
        assert_ne!(last.reason.to_string(), "virtual silent");
    }

    #[test]
    fn the_virtual_tracker_never_touches_the_real_one() {
        // The same id in both: the virtual person moving resets nothing real.
        let mut real = MovingFor::new(1.5, MOVING);
        let mut tracker = VirtualTracker::new(1.5);
        let person = Seen {
            x: 10.0,
            y: 0.0,
            vx: 1.2,
            vy: 0.0,
            length: 0.5,
            width: 0.5,
        };
        let still = Seen { vx: 0.0, ..person };
        for k in 0..30 {
            let now = f64::from(k) * 0.1;
            let _ = real.update(now, &[(7, false, person)]);
            tracker.update(
                now,
                &[(7, false, still)],
                Around {
                    car: (0.0, 0.0, 0.0),
                    speed: 1.0,
                    lane: Lane {
                        front: 1.7,
                        half_width: 0.8,
                        reach: 30.0,
                    },
                    road: &[],
                    nearby: Nearby::default(),
                },
            );
        }
        assert!(real.is_sure(7));
        assert!(!tracker.answer().holds);
    }
}
