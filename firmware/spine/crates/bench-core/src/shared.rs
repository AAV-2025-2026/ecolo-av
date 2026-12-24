//! The bench, shared: any number of pages may connect and send (Ben, 13 Dec: "I see no
//! issue with multiple people sending commands... everybody being able to connect is fine
//! for now"). One [`Controls`] behind them all, so the newest command wins.
//!
//! | Rule (`docs/designs/2026-12-13_places-tab.md`) | Here |
//! |---|---|
//! | any page may send; the newest command wins | every page's message goes to the one [`Controls`] |
//! | every page shows how many are connected and who sent last | [`Shared::pages`], [`Shared::last_sender`], [`write_pages_json`] |
//! | any page's **let go** or **STOP** ends every press | [`Message::LetGo`], [`Message::Stop`]: GO let go, the pulse over |
//! | a page leaving ends every press | [`Shared::close`] |
//! | while a page sends, ROS's throttle and steering wait | [`Shared::computer_held`]: the board drops the computer's drive frames |
//! | ROS's stops are never ignored | [`Shared::computer`]: a stop from the computer ends every press; its e-stop reaches the spine as always |
//! | 1 s with no heartbeat: throttle 0, brake on | [`PAGE_MS`]: out of the test mode, which holds; a quiet page is closed |
//! | the firmware keeps the caps: throttle share, 2 s a press, a rest between | [`PULSE`], [`PULSE_MS`], [`REST_MS`] |
//! | the ESP32 echoes every command it accepts | [`Echo`], [`write_echo_json`] |
//!
//! **Nothing here loosens a lock.** The moves are [`Controls`]'s and so the spine's own
//! test requests: the spine refuses what it refuses (the computer driving, a speed it can't
//! measure, an e-stop, the RC), and GO's own 100 ms hold stays (stricter than Ben's 1 s).
//! The pulse is the throttle test's creep, under `TEST_MAX_THROTTLE`, on stands only.

use core::fmt::{self, Write};

use spine_core::{Effort, TestRequest};

use crate::calibration::CalPress;

use crate::controls::{Beat, Car, Command, Controls, Press, Where, CREEP, HOLD_MS, PAGE_MS};

/// Pages at once.
pub const MAX_PAGES: usize = 4;
/// A page's command or GO this recent (ms): it is sending, and ROS's drive frames wait.
pub const SENDING_MS: u32 = PAGE_MS;
/// The throttle pulse: the throttle test's creep (8 %), under the spine's cap.
pub const PULSE: Effort = CREEP;
/// The longest throttle pulse, ms: then 0, even while still held.
pub const PULSE_MS: u32 = 2000;
/// The rest after a pulse before the next, ms.
pub const REST_MS: u32 = 2000;
/// A page's name: at most this many bytes.
pub const NAME_LEN: usize = 16;

/// Which page: its slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PageId(u8);

impl PageId {
    /// The slot, 0 to [`MAX_PAGES`] - 1.
    #[must_use]
    pub fn index(self) -> usize {
        usize::from(self.0)
    }
}

/// A page's name, as it said `hello`: letters, digits, `-`, `_`, `.`, spaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Name {
    bytes: [u8; NAME_LEN],
    len: u8,
}

impl Name {
    /// The name, cleaned: other characters dropped, cut at [`NAME_LEN`] bytes.
    #[must_use]
    pub fn new(text: &str) -> Self {
        let mut name = Name {
            bytes: [0; NAME_LEN],
            len: 0,
        };
        let keep = |b: &u8| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b' ');
        for (slot, b) in name.bytes.iter_mut().zip(text.trim().bytes().filter(keep)) {
            *slot = b;
            name.len += 1;
        }
        name
    }

    /// "page N", for a page that gave no name.
    fn numbered(id: PageId) -> Self {
        let mut name = Name::new("page");
        name.bytes[4] = b' ';
        name.bytes[5] = b'1' + id.0;
        name.len = 6;
        name
    }

    /// The name.
    #[must_use]
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..usize::from(self.len)]).unwrap_or("?")
    }
}

/// One message from a page, as text on its socket.
///
/// | Text | Message |
/// |---|---|
/// | `hello <name>` | [`Message::Hello`] |
/// | `go`, `up`, `alive` | GO's heartbeat, GO let go, the page's heartbeat ([`Beat`]) |
/// | `press <name>` | a Drive press ([`Press::from_name`]: `left`, `right`, `brake_on`...) |
/// | `cal <name>` | a Calibration press ([`CalPress::from_name`]: `limp` to slacken, `end`...) |
/// | `throttle` | [`Message::Throttle`]: a throttle pulse, while GO is held |
/// | `stop` | [`Message::Stop`] |
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Message<'a> {
    /// The page's name, for "who sent last".
    Hello(&'a str),
    /// GO held (every 50 ms while held).
    Go,
    /// GO let go: ends every press.
    LetGo,
    /// The page is there (every 250 ms).
    Alive,
    /// A Drive press.
    Press(Press),
    /// A Calibration press: LIMP slackens the steering (`SteerCal`'s rules).
    Cal(CalPress),
    /// A throttle pulse: [`PULSE`] for at most [`PULSE_MS`], while GO is held, on stands.
    Throttle,
    /// STOP: speed 0, GO let go, the pulse over, for every page.
    Stop,
}

impl<'a> Message<'a> {
    /// The message in `text`, or `None` for anything else.
    #[must_use]
    pub fn parse(text: &'a str) -> Option<Self> {
        let text = text.trim();
        let (word, rest) = text.split_once(' ').unwrap_or((text, ""));
        let rest = rest.trim();
        match (word, rest) {
            ("hello", name) => Some(Self::Hello(name)),
            ("press", name) => Press::from_name(name).map(Self::Press),
            ("cal", name) => CalPress::from_name(name).map(Self::Cal),
            ("throttle", "") => Some(Self::Throttle),
            ("stop", "") => Some(Self::Stop),
            (beat, "") => Beat::from_name(beat).map(|b| match b {
                Beat::Go => Self::Go,
                Beat::LetGo => Self::LetGo,
                Beat::Alive => Self::Alive,
            }),
            _ => None,
        }
    }
}

/// What was done, for the echo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Did {
    /// GO pressed (its first heartbeat).
    Go,
    /// GO let go.
    LetGo,
    /// A Drive press.
    Press(Press),
    /// A Calibration press.
    Cal(CalPress),
    /// A throttle pulse started.
    Throttle,
    /// STOP.
    Stop,
    /// The computer sent a stop: every press ended.
    ComputerStop,
    /// A page left: every press ended.
    Left,
}

impl Did {
    /// Its name on the wire.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Go => "go",
            Self::LetGo => "up",
            Self::Press(p) => p.name(),
            Self::Cal(p) => p.name(),
            Self::Throttle => "throttle",
            Self::Stop => "stop",
            Self::ComputerStop => "computer_stop",
            Self::Left => "left_page",
        }
    }
}

/// Why a command was not carried out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    /// A throttle pulse, not on stands.
    NotOnStands,
    /// A throttle pulse within [`REST_MS`] of the last one.
    Resting,
}

impl Refusal {
    /// Its name on the wire.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::NotOnStands => "not_on_stands",
            Self::Resting => "resting",
        }
    }
}

/// One accepted (or refused) command, for every page and the Orin's record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Echo {
    /// Counts up from 1 at boot.
    pub seq: u32,
    /// Who sent it: a page's name, or `computer`.
    pub from: Name,
    pub did: Did,
    /// The board's clock, ms.
    pub at_ms: u32,
    /// `Some`: not carried out, and why.
    pub refused: Option<Refusal>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Page {
    name: Name,
    heard_ms: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Pulse {
    #[default]
    Off,
    On {
        since_ms: u32,
    },
}

/// All full: no slot for another page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Full;

/// The pages, and the one bench they share.
#[derive(Debug, Clone)]
pub struct Shared {
    controls: Controls,
    pages: [Option<Page>; MAX_PAGES],
    last_sender: Option<Name>,
    sent_ms: Option<u32>,
    seq: u32,
    pulse: Pulse,
    rest_until: Option<u32>,
    go_echoed: bool,
    computer_moving: bool,
}

fn within(now_ms: u32, then: u32, span: u32) -> bool {
    now_ms.wrapping_sub(then) <= span
}

impl Shared {
    /// The bench, with no pages.
    #[must_use]
    pub fn new(controls: Controls) -> Self {
        Self {
            controls,
            pages: [None; MAX_PAGES],
            last_sender: None,
            sent_ms: None,
            seq: 0,
            pulse: Pulse::Off,
            rest_until: None,
            go_echoed: false,
            computer_moving: false,
        }
    }

    /// The controls behind every page.
    #[must_use]
    pub fn controls(&self) -> &Controls {
        &self.controls
    }

    /// The controls, for a page outside the sharing (the virtual car's own bench page):
    /// its presses reach the same controls, so the newest still wins.
    pub fn controls_mut(&mut self) -> &mut Controls {
        &mut self.controls
    }

    /// A page connected at `now_ms`.
    ///
    /// # Errors
    ///
    /// [`Full`] when every page slot is taken.
    pub fn open(&mut self, now_ms: u32) -> Result<PageId, Full> {
        let i = self.pages.iter().position(Option::is_none).ok_or(Full)?;
        let id = PageId(u8::try_from(i).map_err(|_| Full)?);
        self.pages[i] = Some(Page {
            name: Name::numbered(id),
            heard_ms: now_ms,
        });
        Ok(id)
    }

    /// A page closed (its socket, or quiet for [`PAGE_MS`]): every press ends; the last
    /// page gone, the asked values are forgotten too.
    pub fn close(&mut self, id: PageId, now_ms: u32) -> Option<Echo> {
        let page = self.pages.get_mut(id.index())?.take()?;
        let pressing = self.controls.go_held(now_ms) || self.pulse != Pulse::Off;
        self.end_presses(now_ms);
        if self.pages() == 0 {
            self.controls.page_closed(now_ms);
        }
        pressing.then(|| self.echo(page.name, Did::Left, now_ms, None))
    }

    /// Pages connected now.
    #[must_use]
    pub fn pages(&self) -> usize {
        self.pages.iter().flatten().count()
    }

    /// The page `id` is still connected (not closed, nor closed for silence).
    #[must_use]
    pub fn is_open(&self, id: PageId) -> bool {
        self.pages.get(id.index()).is_some_and(Option::is_some)
    }

    /// The name of the page that sent the last command.
    #[must_use]
    pub fn last_sender(&self) -> Option<&Name> {
        self.last_sender.as_ref()
    }

    /// A page's name.
    #[must_use]
    pub fn name(&self, id: PageId) -> Option<&Name> {
        self.pages.get(id.index())?.as_ref().map(|p| &p.name)
    }

    fn end_presses(&mut self, now_ms: u32) {
        self.controls.let_go(now_ms);
        self.go_echoed = false;
        if let Pulse::On { .. } = self.pulse {
            self.pulse = Pulse::Off;
            self.rest_until = Some(now_ms.wrapping_add(REST_MS));
        }
    }

    fn echo(&mut self, from: Name, did: Did, now_ms: u32, refused: Option<Refusal>) -> Echo {
        self.seq = self.seq.wrapping_add(1);
        Echo {
            seq: self.seq,
            from,
            did,
            at_ms: now_ms,
            refused,
        }
    }

    /// One message from page `id` at `now_ms`; `car` is the board's latest tick and
    /// `max_steering` the spine's (rad). The echo, for a command (not a heartbeat).
    pub fn message(
        &mut self,
        id: PageId,
        msg: Message<'_>,
        now_ms: u32,
        car: &Car,
        max_steering: f32,
    ) -> Option<Echo> {
        let page = self.pages.get_mut(id.index())?.as_mut()?;
        page.heard_ms = now_ms;
        let from = page.name;
        self.controls.alive(now_ms);
        let did = match msg {
            Message::Hello(name) => {
                if !name.trim().is_empty() {
                    page.name = Name::new(name);
                }
                return None;
            }
            Message::Alive => return None,
            Message::Go => {
                self.controls.go(now_ms);
                self.sent_ms = Some(now_ms);
                if self.go_echoed {
                    return None;
                }
                self.go_echoed = true;
                Did::Go
            }
            Message::LetGo => {
                self.end_presses(now_ms);
                Did::LetGo
            }
            Message::Stop => {
                self.controls.press(Press::Stop, now_ms, max_steering);
                self.end_presses(now_ms);
                Did::Stop
            }
            Message::Press(p) => {
                self.controls.press(p, now_ms, max_steering);
                Did::Press(p)
            }
            Message::Cal(p) => {
                self.controls.cal_press(p, now_ms, car);
                Did::Cal(p)
            }
            Message::Throttle => {
                let refused = if car.place != Where::OnStands {
                    Some(Refusal::NotOnStands)
                } else if self
                    .rest_until
                    .is_some_and(|t| (t.wrapping_sub(now_ms) as i32) > 0)
                {
                    Some(Refusal::Resting)
                } else {
                    None
                };
                if refused.is_none() {
                    self.pulse = Pulse::On { since_ms: now_ms };
                }
                self.sent_ms = Some(now_ms);
                self.last_sender = Some(from);
                return Some(self.echo(from, Did::Throttle, now_ms, refused));
            }
        };
        self.sent_ms = Some(now_ms);
        self.last_sender = Some(from);
        Some(self.echo(from, did, now_ms, None))
    }

    /// A page is sending: a command or GO within [`SENDING_MS`].
    #[must_use]
    pub fn sending(&self, now_ms: u32) -> bool {
        self.sent_ms.is_some_and(|t| within(now_ms, t, SENDING_MS)) || self.controls.go_held(now_ms)
    }

    /// While true, the board drops the computer's drive frames (its throttle and
    /// steering) before the spine; its e-stop frames always pass. False again
    /// [`SENDING_MS`] after the last page command: the computer then re-arms to drive.
    #[must_use]
    pub fn computer_held(&self, now_ms: u32) -> bool {
        self.sending(now_ms)
    }

    /// A drive frame from the computer at `now_ms`: `moving` if it asks for throttle or
    /// speed, else a stop (a brake, speed 0, disarmed). A stop that follows a move ends
    /// every press: the stop zone and the watchdog must reach the car while a page sends.
    /// A computer that only ever sends stops (nothing driving) ends nothing.
    pub fn computer(&mut self, moving: bool, now_ms: u32) -> Option<Echo> {
        let was_moving = core::mem::replace(&mut self.computer_moving, moving);
        let pressing = self.controls.go_held(now_ms) || self.pulse != Pulse::Off;
        if was_moving && !moving && pressing {
            self.end_presses(now_ms);
            return Some(self.echo(Name::new("computer"), Did::ComputerStop, now_ms, None));
        }
        None
    }

    /// This tick's command: [`Controls::tick`], with the throttle pulse and the quiet
    /// pages closed. The echoes of pages closed for silence go to `on_echo`.
    pub fn tick(&mut self, now_ms: u32, car: &Car, mut on_echo: impl FnMut(Echo)) -> Command {
        for i in 0..MAX_PAGES {
            let quiet = self.pages[i].is_some_and(|p| !within(now_ms, p.heard_ms, PAGE_MS));
            if quiet {
                let id = PageId(i as u8);
                if let Some(e) = self.close(id, now_ms) {
                    on_echo(e);
                }
            }
        }
        let mut cmd = self.controls.tick(now_ms, car);
        if let Pulse::On { since_ms } = self.pulse {
            let spent = !within(now_ms, since_ms, PULSE_MS);
            let held = self.controls.driving(now_ms);
            if spent || !held || car.estop || car.place != Where::OnStands {
                self.pulse = Pulse::Off;
                self.rest_until = Some(now_ms.wrapping_add(REST_MS));
            } else if self.controls.in_test()
                && matches!(cmd.test, Some(TestRequest::Hold | TestRequest::Brake(_)))
            {
                // Steering first: a pulse only once the steering is where it was asked.
                cmd.test = Some(TestRequest::Throttle(PULSE));
            }
        }
        cmd
    }

    /// A pulse is on.
    #[must_use]
    pub fn pulsing(&self) -> bool {
        self.pulse != Pulse::Off
    }
}

const _: () = assert!(PULSE.get() <= spine_core::TEST_MAX_THROTTLE.get());
const _: () = assert!(HOLD_MS < SENDING_MS);

fn write_name(out: &mut impl Write, name: &Name) -> fmt::Result {
    // Name::new keeps only characters that need no escaping in JSON.
    write!(out, "\"{}\"", name.as_str())
}

/// The echo as one JSON line (no newline):
/// `{"echo":7,"from":"orin","did":"throttle","at_ms":1234,"refused":null}`.
///
/// # Errors
///
/// An error when `out` refuses a write.
pub fn write_echo_json(out: &mut impl Write, e: &Echo) -> fmt::Result {
    write!(out, "{{\"echo\":{},\"from\":", e.seq)?;
    write_name(out, &e.from)?;
    write!(
        out,
        ",\"did\":\"{}\",\"at_ms\":{},\"refused\":",
        e.did.name(),
        e.at_ms
    )?;
    match e.refused {
        Some(r) => write!(out, "\"{}\"}}", r.name()),
        None => write!(out, "null}}"),
    }
}

/// Who is connected, as one JSON line: `{"pages":2,"last":"orin","sending":true}`.
///
/// # Errors
///
/// An error when `out` refuses a write.
pub fn write_pages_json(out: &mut impl Write, shared: &Shared, now_ms: u32) -> fmt::Result {
    write!(out, "{{\"pages\":{},\"last\":", shared.pages())?;
    match shared.last_sender() {
        Some(n) => write_name(out, n)?,
        None => write!(out, "null")?,
    }
    write!(out, ",\"sending\":{}}}", shared.sending(now_ms))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calibration::CalSettings;
    use legacy_link::CalState;
    use std::string::String;
    use std::vec::Vec;

    const MAX: f32 = 0.5;

    fn car(place: Where, in_test: bool) -> Car {
        Car {
            speed: 0.0,
            steering_target: 0.0,
            in_test,
            estop: false,
            place,
            position: Some(1950),
            cal_state: CalState::Off,
        }
    }

    fn bench() -> Shared {
        Shared::new(Controls::new(CalSettings::default()))
    }

    /// Ticks every 10 ms from `from` to `to`, GO beating from `beats` (if any) every
    /// 50 ms; the spine counted in its test mode once asked. The requests sent.
    fn run(
        s: &mut Shared,
        from: u32,
        to: u32,
        beats: Option<PageId>,
        place: Where,
    ) -> Vec<Option<TestRequest>> {
        let mut sent = Vec::new();
        let mut in_test = s.controls().in_test();
        for now in (from..to).step_by(10) {
            if let Some(id) = beats {
                if (now - from).is_multiple_of(50) {
                    s.message(id, Message::Go, now, &car(place, in_test), MAX);
                }
            }
            let cmd = s.tick(now, &car(place, in_test), |_| {});
            if cmd.test == Some(TestRequest::Enter) {
                in_test = true;
            }
            sent.push(cmd.test);
        }
        sent
    }

    #[test]
    fn messages_parse() {
        assert_eq!(Message::parse("hello orin"), Some(Message::Hello("orin")));
        assert_eq!(Message::parse(" go "), Some(Message::Go));
        assert_eq!(Message::parse("up"), Some(Message::LetGo));
        assert_eq!(Message::parse("alive"), Some(Message::Alive));
        assert_eq!(
            Message::parse("press left"),
            Some(Message::Press(Press::Left))
        );
        assert_eq!(Message::parse("throttle"), Some(Message::Throttle));
        assert_eq!(
            Message::parse("cal limp"),
            Some(Message::Cal(CalPress::Limp))
        );
        assert_eq!(Message::parse("cal fly"), None);
        assert_eq!(Message::parse("stop"), Some(Message::Stop));
        assert_eq!(Message::parse("press warp"), None);
        assert_eq!(Message::parse("throttle 99"), None);
        assert_eq!(Message::parse(""), None);
    }

    #[test]
    fn names_are_cleaned() {
        assert_eq!(Name::new(" orin \"<b>\" ").as_str(), "orin b");
        assert_eq!(
            Name::new("a-very-long-name-indeed").as_str(),
            "a-very-long-name"
        );
        let mut s = bench();
        let a = s.open(0).expect("a slot");
        assert_eq!(s.name(a).map(Name::as_str), Some("page 1"));
    }

    #[test]
    fn pages_count_and_the_last_sender() {
        let mut s = bench();
        let c = car(Where::OnStands, false);
        let a = s.open(0).expect("slot");
        let b = s.open(0).expect("slot");
        assert_eq!(s.pages(), 2);
        s.message(a, Message::Hello("orin"), 1, &c, MAX);
        s.message(b, Message::Hello("esp32"), 1, &c, MAX);
        let e = s
            .message(b, Message::Press(Press::Left), 2, &c, MAX)
            .expect("echo");
        assert_eq!(
            (e.seq, e.from.as_str(), e.did),
            (1, "esp32", Did::Press(Press::Left))
        );
        let e = s
            .message(a, Message::Press(Press::Right), 3, &c, MAX)
            .expect("echo");
        assert_eq!(e.seq, 2);
        assert_eq!(s.last_sender().map(Name::as_str), Some("orin"));
        // Heartbeats are not echoed.
        assert_eq!(s.message(a, Message::Alive, 4, &c, MAX), None);
        // Newest wins: left then right is centre again.
        assert!(s.controls().asked_steer().abs() < 1e-6);
        for _ in 0..MAX_PAGES - 2 {
            s.open(5).expect("slot");
        }
        assert_eq!(s.open(5), Err(Full));
        let mut line = String::new();
        write_pages_json(&mut line, &s, 5).expect("fits");
        assert_eq!(line, "{\"pages\":4,\"last\":\"orin\",\"sending\":true}");
    }

    #[test]
    fn any_pages_let_go_ends_every_press() {
        let mut s = bench();
        let a = s.open(0).expect("slot");
        let b = s.open(0).expect("slot");
        let c = car(Where::OnStands, true);
        s.message(a, Message::Press(Press::BrakeOn), 0, &c, MAX);
        let sent = run(&mut s, 0, 200, Some(a), Where::OnStands);
        assert_eq!(sent.last(), Some(&Some(TestRequest::Brake(1.0))));
        // Another page lets go: page a's GO is over, though it is still beating.
        s.message(b, Message::LetGo, 200, &c, MAX);
        assert!(!s.controls().driving(200));
        let sent = run(&mut s, 200, 240, None, Where::OnStands);
        assert_eq!(sent.last(), Some(&Some(TestRequest::Hold)));
    }

    #[test]
    fn a_pulse_is_capped_and_rests() {
        let mut s = bench();
        let a = s.open(0).expect("slot");
        let c = car(Where::OnStands, false);
        // Into the test mode first (Exit, Enter), GO held.
        run(&mut s, 0, 100, Some(a), Where::OnStands);
        let e = s.message(a, Message::Throttle, 100, &c, MAX).expect("echo");
        assert_eq!(e.refused, None);
        let sent = run(&mut s, 100, 2500, Some(a), Where::OnStands);
        let pulsed = sent
            .iter()
            .filter(|r| **r == Some(TestRequest::Throttle(PULSE)))
            .count();
        // 2 s at 10 ms a tick, give or take a tick; then Hold while still held.
        assert!((199..=201).contains(&pulsed), "{pulsed}");
        assert_eq!(sent.last(), Some(&Some(TestRequest::Hold)));
        // Again at once: resting.
        let e = s
            .message(a, Message::Throttle, 2500, &c, MAX)
            .expect("echo");
        assert_eq!(e.refused, Some(Refusal::Resting));
        // After the rest, yes.
        run(&mut s, 2500, 4200, Some(a), Where::OnStands);
        let e = s
            .message(a, Message::Throttle, 4200, &c, MAX)
            .expect("echo");
        assert_eq!(e.refused, None);
    }

    #[test]
    fn no_pulse_off_the_stands_or_without_go() {
        let mut s = bench();
        let a = s.open(0).expect("slot");
        let c = car(Where::OnTheGround, false);
        let e = s.message(a, Message::Throttle, 0, &c, MAX).expect("echo");
        assert_eq!(e.refused, Some(Refusal::NotOnStands));
        let mut line = String::new();
        write_echo_json(&mut line, &e).expect("fits");
        assert_eq!(
            line,
            "{\"echo\":1,\"from\":\"page 1\",\"did\":\"throttle\",\"at_ms\":0,\
             \"refused\":\"not_on_stands\"}"
        );
        // On stands but GO never held: the pulse ends at the first tick, nothing sent.
        let c = car(Where::OnStands, false);
        s.message(a, Message::Throttle, 10, &c, MAX);
        let sent = run(&mut s, 10, 100, None, Where::OnStands);
        assert!(sent
            .iter()
            .all(|r| !matches!(r, Some(TestRequest::Throttle(_)))));
        assert!(!s.pulsing());
    }

    #[test]
    fn a_quiet_page_is_closed_and_the_car_holds() {
        let mut s = bench();
        let a = s.open(0).expect("slot");
        run(&mut s, 0, 300, Some(a), Where::OnStands);
        assert!(s.controls().in_test());
        // The laptop closes: no message at all. Within 1 s the page is gone and the bench
        // leaves the test mode (the spine holds: throttle 0, brake on).
        let mut echoes = Vec::new();
        let mut sent = Vec::new();
        for now in (300..1500).step_by(10) {
            let c = car(Where::OnStands, s.controls().in_test());
            sent.push(s.tick(now, &c, |e| echoes.push(e)).test);
        }
        assert_eq!(s.pages(), 0);
        assert!(sent.contains(&Some(TestRequest::Exit)));
        assert!(!s.controls().in_test());
        assert!(!s.computer_held(1500));
        // GO had already lapsed (100 ms) before the page was closed: nothing was pressed.
        assert!(echoes.is_empty());
    }

    #[test]
    fn the_computer_waits_while_a_page_sends() {
        let mut s = bench();
        let a = s.open(0).expect("slot");
        let c = car(Where::OnStands, false);
        assert!(!s.computer_held(0));
        s.message(a, Message::Press(Press::Left), 0, &c, MAX);
        assert!(s.computer_held(500));
        assert!(s.computer_held(SENDING_MS));
        assert!(!s.computer_held(SENDING_MS + 1));
    }

    #[test]
    fn a_stop_from_the_computer_ends_every_press() {
        let mut s = bench();
        let a = s.open(0).expect("slot");
        // Nothing drives: the computer sends stops all along; the page still works.
        s.computer(false, 0);
        run(&mut s, 0, 100, Some(a), Where::OnStands);
        let c = car(Where::OnStands, true);
        s.message(a, Message::Throttle, 100, &c, MAX);
        assert_eq!(s.computer(false, 110), None);
        assert!(s.pulsing());
        // A driver asks to move (dropped by the board), then the stop zone stops it.
        assert_eq!(s.computer(true, 120), None);
        let e = s.computer(false, 130).expect("echo");
        assert_eq!((e.from.as_str(), e.did), ("computer", Did::ComputerStop));
        assert!(!s.pulsing());
        assert!(!s.controls().driving(130));
    }

    #[test]
    fn a_page_leaving_ends_every_press() {
        let mut s = bench();
        let a = s.open(0).expect("slot");
        let b = s.open(0).expect("slot");
        run(&mut s, 0, 100, Some(a), Where::OnStands);
        let e = s.close(b, 95).expect("echo: a press was on");
        assert_eq!(e.did, Did::Left);
        assert!(!s.controls().driving(95));
        assert_eq!(s.pages(), 1);
    }
}
