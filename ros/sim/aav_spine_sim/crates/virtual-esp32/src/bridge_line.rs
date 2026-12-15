//! The bridge's TCP line: one connection heard at a time, the newest winning.
//!
//! A serial line has one writer, and the board hears whoever writes now. Over TCP,
//! `legacy_uart_bridge` drops a connection and opens another when a write fails, and the
//! stand-in may still hold the old one with no word that it closed (half-open). Held
//! until that closed, the new one would wait in the backlog for ever and the car never
//! move (6 Dec, `sim_esp32`). So each poll takes any waiting connection first and drops
//! the one before: the Python stand-in's rule too (`aav_sim_models.esp32_link`).

use std::io::{self, ErrorKind};
use std::net::{TcpListener, TcpStream};

/// What [`BridgeLine::take_newest`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Taken {
    /// Nothing waiting: the line as it was.
    Nothing,
    /// The first connection since none.
    Connected,
    /// A newer connection, in place of the one held.
    Replaced,
}

/// The listening socket and the connection heard now.
#[derive(Debug)]
pub struct BridgeLine {
    listener: TcpListener,
    client: Option<TcpStream>,
}

impl BridgeLine {
    /// Listens on `listener` without waiting.
    ///
    /// # Errors
    ///
    /// An error when the listener cannot be made non-blocking.
    pub fn new(listener: TcpListener) -> io::Result<Self> {
        listener.set_nonblocking(true)?;
        Ok(Self {
            listener,
            client: None,
        })
    }

    /// Takes every waiting connection, keeping the last one taken.
    pub fn take_newest(&mut self) -> Taken {
        let mut taken = Taken::Nothing;
        loop {
            match self.listener.accept() {
                Ok((newer, _)) => {
                    if newer.set_nonblocking(true).is_err() {
                        continue;
                    }
                    taken = if self.client.replace(newer).is_some() {
                        Taken::Replaced
                    } else {
                        Taken::Connected
                    };
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                // WouldBlock: none waiting; another error: try again next poll.
                Err(_) => return taken,
            }
        }
    }

    /// The connection heard now, if any.
    pub fn client(&mut self) -> Option<&mut TcpStream> {
        self.client.as_mut()
    }

    /// Lets the connection go (it closed, or failed).
    pub fn drop_client(&mut self) {
        self.client = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::time::{Duration, Instant};

    fn line() -> (BridgeLine, std::net::SocketAddr) {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("addr");
        (BridgeLine::new(listener).expect("line"), addr)
    }

    /// Polls as the stand-in does until `want` bytes came, or 2 s.
    fn read_until(line: &mut BridgeLine, want: usize) -> Vec<u8> {
        let mut got = Vec::new();
        let mut buf = [0u8; 64];
        let end = Instant::now() + Duration::from_secs(2);
        while got.len() < want && Instant::now() < end {
            line.take_newest();
            if let Some(client) = line.client() {
                if let Ok(n) = client.read(&mut buf) {
                    got.extend_from_slice(&buf[..n]);
                }
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        got
    }

    #[test]
    fn a_newer_connection_wins_over_a_silent_old_one() {
        let (mut line, addr) = line();
        let _old = TcpStream::connect(addr).expect("old");
        let end = Instant::now() + Duration::from_secs(2);
        while line.take_newest() == Taken::Nothing && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(5));
        }
        let mut new = TcpStream::connect(addr).expect("new");
        new.write_all(b"frame").expect("write");
        assert_eq!(read_until(&mut line, 5), b"frame");
    }

    #[test]
    fn a_burst_of_reconnects_keeps_the_last() {
        let (mut line, addr) = line();
        let _first = TcpStream::connect(addr).expect("first");
        let _second = TcpStream::connect(addr).expect("second");
        let mut last = TcpStream::connect(addr).expect("last");
        last.write_all(b"last").expect("write");
        assert_eq!(read_until(&mut line, 4), b"last");
    }

    #[test]
    fn nothing_waiting_is_nothing() {
        let (mut line, _) = line();
        assert_eq!(line.take_newest(), Taken::Nothing);
        assert!(line.client().is_none());
    }
}
