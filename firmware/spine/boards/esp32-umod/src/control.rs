//! `wifi-control`: the bench over WiFi, shared by every page (bench-core's `shared`).
//! Off by default; flashing it is the hardware lead's call (W1).
//!
//! | Who | Does |
//! |---|---|
//! | a `/direct` WebSocket (wifi.rs) | [`open`], each text message to [`message`], [`close`]; reads [`OUTBOX`] |
//! | the tick (main.rs), before `spine.tick()` | [`before_tick`]: the bench's command, and whether the computer waits |
//! | the tick, after it | [`after_tick`]: the car as the bench sees it; the computer's stops |
//!
//! **Nothing here loosens a lock.** The bench asks the spine's own test mode and
//! `SteerCal`; the spine refuses what it refuses. On this board there is no wheel speed
//! and no stands flag yet (open question 2 of `docs/designs/2026-12-13_places-tab.md`), so
//! the car counts as on the ground: no throttle pulse, no speed. Steering steps, the
//! brake and LIMP work, inside the spine's rules.
//!
//! Every hand-off is a critical section of a few microseconds: the tick never waits on
//! the WiFi. Echoes go out through [`OUTBOX`]; a slow page loses the oldest.

use core::cell::RefCell;

use bench_core::calibration::CalSettings;
use bench_core::controls::{Car, Command, Controls, Where};
use bench_core::shared::{write_echo_json, write_pages_json, Echo, Message, PageId, Shared};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::pubsub::PubSubChannel;
use legacy_link::CalState;
use status_lines::LineBuf;

/// `/direct` sockets at once (each holds a web task): the Orin's page and the ESP32's own.
pub const DIRECT_PAGES: usize = 2;
/// Lines a slow page can fall behind before it loses the oldest.
const OUTBOX_QUEUE: usize = 8;

/// The echoes and who is connected, for every `/direct` socket.
pub static OUTBOX: PubSubChannel<CriticalSectionRawMutex, LineBuf, OUTBOX_QUEUE, DIRECT_PAGES, 0> =
    PubSubChannel::new();

struct State {
    shared: Shared,
    car: Car,
    max_steering: f32,
    pages_seen: (usize, bool),
}

static STATE: Mutex<CriticalSectionRawMutex, RefCell<Option<State>>> =
    Mutex::new(RefCell::new(None));

/// Once, before the WiFi starts: the calibration's jog limits and the steering's range.
pub fn init(cal: CalSettings, max_steering: f32) {
    STATE.lock(|s| {
        *s.borrow_mut() = Some(State {
            shared: Shared::new(Controls::new(cal)),
            car: Car {
                speed: f32::NAN,
                steering_target: 0.0,
                in_test: false,
                estop: true,
                place: Where::OnTheGround,
                position: None,
                cal_state: CalState::Off,
            },
            max_steering,
            pages_seen: (0, false),
        });
    });
}

/// A line, written by `f` when shown: the JSON writers into a `LineBuf`.
struct Json<F: Fn(&mut core::fmt::Formatter<'_>) -> core::fmt::Result>(F);

impl<F: Fn(&mut core::fmt::Formatter<'_>) -> core::fmt::Result> core::fmt::Display for Json<F> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        (self.0)(f)
    }
}

fn send(line: &impl core::fmt::Display) {
    let mut buf = LineBuf::new();
    if buf.set_text(line).is_ok() {
        OUTBOX.immediate_publisher().publish_immediate(buf);
    }
}

fn echo(e: &Echo) {
    send(&Json(|f| write_echo_json(f, e)));
}

fn pages(state: &mut State, now_ms: u32, every: bool) {
    let seen = (state.shared.pages(), state.shared.sending(now_ms));
    if seen != state.pages_seen || every {
        state.pages_seen = seen;
        let shared = &state.shared;
        send(&Json(|f| write_pages_json(f, shared, now_ms)));
    }
}

/// A `/direct` socket opened: its page, or `None` with every slot taken.
pub fn open(now_ms: u32) -> Option<PageId> {
    STATE.lock(|s| {
        let mut s = s.borrow_mut();
        let state = s.as_mut()?;
        let id = state.shared.open(now_ms).ok();
        pages(state, now_ms, true);
        id
    })
}

/// One text message from a page; unknown text is ignored.
pub fn message(id: PageId, text: &str, now_ms: u32) {
    let Some(msg) = Message::parse(text) else {
        return;
    };
    STATE.lock(|s| {
        if let Some(state) = s.borrow_mut().as_mut() {
            let car = state.car;
            if let Some(e) = state
                .shared
                .message(id, msg, now_ms, &car, state.max_steering)
            {
                echo(&e);
            }
            pages(state, now_ms, false);
        }
    });
}

/// A `/direct` socket closed: every press ends.
pub fn close(id: PageId, now_ms: u32) {
    STATE.lock(|s| {
        if let Some(state) = s.borrow_mut().as_mut() {
            if let Some(e) = state.shared.close(id, now_ms) {
                echo(&e);
            }
            pages(state, now_ms, true);
        }
    });
}

/// The page is still connected (a quiet one is closed by the bench).
pub fn is_open(id: PageId) -> bool {
    STATE.lock(|s| s.borrow().as_ref().is_some_and(|st| st.shared.is_open(id)))
}

/// Before the spine's tick: the bench's command, and whether the computer's drive frames
/// wait (`SpineBoard::hold_computer`). `every`: also say who is connected (twice a second).
pub fn before_tick(now_ms: u32, every: bool) -> (Command, bool) {
    STATE.lock(|s| {
        let mut s = s.borrow_mut();
        let Some(state) = s.as_mut() else {
            return (
                Command {
                    test: None,
                    cal: None,
                    estop: false,
                },
                false,
            );
        };
        let car = state.car;
        let cmd = state.shared.tick(now_ms, &car, |e| echo(&e));
        let held = state.shared.computer_held(now_ms);
        pages(state, now_ms, every);
        (cmd, held)
    })
}

/// After the spine's tick: the car as the bench sees it, and the computer's last drive
/// frame (`SpineBoard::computer_asked`): a stop after a move ends every press.
pub fn after_tick(now_ms: u32, car: Car, computer_asked: Option<bool>) {
    STATE.lock(|s| {
        if let Some(state) = s.borrow_mut().as_mut() {
            state.car = car;
            if let Some(moving) = computer_asked {
                if let Some(e) = state.shared.computer(moving, now_ms) {
                    echo(&e);
                }
            }
        }
    });
}
