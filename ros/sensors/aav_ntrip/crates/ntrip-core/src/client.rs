//! The client: connect, run a session, wait, connect again, until told to stop.

use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use crate::backoff::Backoff;
use crate::credentials::Credentials;
use crate::request::Caster;
use crate::rtcm::Frame;
use crate::session::{run_session, SessionEnd, SessionSettings};

/// How the client behaves between sessions.
#[derive(Clone, Debug, PartialEq)]
pub struct ClientSettings {
    pub session: SessionSettings,
    /// The first wait after a failure.
    pub min_wait: Duration,
    /// The longest wait; also the wait after a refusal (wrong login or mountpoint).
    pub max_wait: Duration,
    /// How long a connection may take.
    pub connect_timeout: Duration,
    /// Each read's timeout: how often the session looks at the time and the stop flag.
    pub poll: Duration,
}

impl Default for ClientSettings {
    fn default() -> Self {
        Self {
            session: SessionSettings::default(),
            min_wait: Duration::from_secs(1),
            max_wait: Duration::from_secs(30),
            connect_timeout: Duration::from_secs(5),
            poll: Duration::from_millis(200),
        }
    }
}

/// What the client is doing, for the node's log.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ClientEvent {
    /// Connected; the request went out.
    Connected,
    /// The connection couldn't be made.
    ConnectFailed(String),
    /// A session ended.
    Ended(SessionEnd),
    /// Waiting this long before the next try.
    Waiting(Duration),
}

fn connect(caster: &Caster, settings: &ClientSettings) -> Result<TcpStream, String> {
    let addrs = (caster.host.as_str(), caster.port)
        .to_socket_addrs()
        .map_err(|e| format!("{}:{}: {e}", caster.host, caster.port))?;
    let mut last = format!("{}:{}: no address", caster.host, caster.port);
    for addr in addrs {
        match TcpStream::connect_timeout(&addr, settings.connect_timeout) {
            Ok(s) => {
                s.set_read_timeout(Some(settings.poll))
                    .and_then(|()| s.set_write_timeout(Some(settings.connect_timeout)))
                    .and_then(|()| s.set_nodelay(true))
                    .map_err(|e| e.to_string())?;
                return Ok(s);
            }
            Err(e) => last = format!("{addr}: {e}"),
        }
    }
    Err(last)
}

/// Sleeps `wait`, a little at a time, so a stop is seen within `poll`.
fn pause(wait: Duration, poll: Duration, stop: &AtomicBool) {
    let step = poll.max(Duration::from_millis(10));
    let mut left = wait;
    while !left.is_zero() && !stop.load(Ordering::Relaxed) {
        let nap = left.min(step);
        std::thread::sleep(nap);
        left -= nap;
    }
}

/// Runs the client until `stop` is set: every checked frame to `on_frame`, what happens
/// to `on_event`. A session that passed frames on resets the wait to `min_wait`.
pub fn run<G, F, E>(
    caster: &Caster,
    login: Option<&Credentials>,
    settings: &ClientSettings,
    stop: &AtomicBool,
    mut gga: G,
    mut on_frame: F,
    mut on_event: E,
) where
    G: FnMut() -> Option<String>,
    F: FnMut(Frame),
    E: FnMut(ClientEvent),
{
    let mut backoff = Backoff::new(settings.min_wait, settings.max_wait);
    while !stop.load(Ordering::Relaxed) {
        let wait = match connect(caster, settings) {
            Ok(mut stream) => {
                on_event(ClientEvent::Connected);
                let end = run_session(
                    &mut stream,
                    caster,
                    login,
                    &settings.session,
                    stop,
                    &mut gga,
                    &mut on_frame,
                );
                let _ = stream.shutdown(std::net::Shutdown::Both);
                if end == SessionEnd::Stopped {
                    on_event(ClientEvent::Ended(end));
                    return;
                }
                if end.frames() > 0 {
                    backoff.reset();
                }
                let wait = if end.is_refusal() {
                    backoff.give_up_wait()
                } else {
                    backoff.next_wait()
                };
                on_event(ClientEvent::Ended(end));
                wait
            }
            Err(why) => {
                on_event(ClientEvent::ConnectFailed(why));
                backoff.next_wait()
            }
        };
        on_event(ClientEvent::Waiting(wait));
        pause(wait, settings.poll, stop);
    }
}
