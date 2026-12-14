//! One connection to a caster, from the request to the end of the stream, over anything
//! that reads and writes (a TCP socket on the car, bytes in memory in the tests).
//!
//! The stream should time out its reads (a fraction of a second): that is when the session
//! sends its position, looks for a stalled caster, and checks whether it should stop.

use std::io::{ErrorKind, Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use crate::chunked::Dechunker;
use crate::credentials::Credentials;
use crate::reply::{parse_reply, Reply};
use crate::request::{Caster, Version};
use crate::rtcm::{Frame, Framer};

/// How a session behaves.
#[derive(Clone, Debug, PartialEq)]
pub struct SessionSettings {
    /// How often to send the car's position (GGA). `None`: never.
    pub gga_interval: Option<Duration>,
    /// No bytes for this long, and the caster is taken as gone.
    pub stall_timeout: Duration,
}

impl Default for SessionSettings {
    fn default() -> Self {
        Self {
            gga_interval: Some(Duration::from_secs(10)),
            stall_timeout: Duration::from_secs(10),
        }
    }
}

/// Why a session ended.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SessionEnd {
    /// Asked to stop.
    Stopped,
    /// The caster closed the connection, after this many frames.
    Closed { frames: u64 },
    /// Nothing came for `stall_timeout`, after this many frames.
    Stalled { frames: u64 },
    /// No such mountpoint.
    Sourcetable,
    /// The login was refused.
    Unauthorized,
    /// Another refusal: the caster's first line.
    Refused(String),
    /// A reply or a chunk that couldn't be read.
    BadReply(String),
    /// The socket failed.
    Io(String),
}

impl SessionEnd {
    /// Frames passed on before the end.
    pub fn frames(&self) -> u64 {
        match self {
            Self::Closed { frames } | Self::Stalled { frames } => *frames,
            _ => 0,
        }
    }

    /// A refusal that trying again soon won't fix: wait the longest before the next try.
    pub fn is_refusal(&self) -> bool {
        matches!(
            self,
            Self::Sourcetable | Self::Unauthorized | Self::Refused(_)
        )
    }
}

impl std::fmt::Display for SessionEnd {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Stopped => write!(f, "stopped"),
            Self::Closed { frames } => {
                write!(f, "the caster closed the stream after {frames} frames")
            }
            Self::Stalled { frames } => {
                write!(f, "nothing from the caster (after {frames} frames)")
            }
            Self::Sourcetable => write!(f, "no such mountpoint: the caster sent its sourcetable"),
            Self::Unauthorized => write!(f, "the caster refused the login (401)"),
            Self::Refused(line) => write!(f, "the caster refused: {line}"),
            Self::BadReply(why) => write!(f, "an unreadable reply: {why}"),
            Self::Io(why) => write!(f, "the connection failed: {why}"),
        }
    }
}

enum Got {
    Bytes(usize),
    Nothing,
    Eof,
}

fn read_some<S: Read>(stream: &mut S, buf: &mut [u8]) -> Result<Got, SessionEnd> {
    match stream.read(buf) {
        Ok(0) => Ok(Got::Eof),
        Ok(n) => Ok(Got::Bytes(n)),
        Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
            Ok(Got::Nothing)
        }
        Err(e) if e.kind() == ErrorKind::Interrupted => Ok(Got::Nothing),
        Err(e) => Err(SessionEnd::Io(e.to_string())),
    }
}

fn send<S: Write>(stream: &mut S, text: &str) -> Result<(), SessionEnd> {
    stream
        .write_all(text.as_bytes())
        .and_then(|()| stream.flush())
        .map_err(|e| SessionEnd::Io(e.to_string()))
}

/// Runs one session: asks `caster` for its stream and hands each checked frame to
/// `on_frame` until the stream ends, stalls, or `stop` is set. `gga` gives the car's
/// position line when there is one.
pub fn run_session<S, G, F>(
    stream: &mut S,
    caster: &Caster,
    login: Option<&Credentials>,
    settings: &SessionSettings,
    stop: &AtomicBool,
    mut gga: G,
    mut on_frame: F,
) -> SessionEnd
where
    S: Read + Write,
    G: FnMut() -> Option<String>,
    F: FnMut(Frame),
{
    match session(
        stream,
        caster,
        login,
        settings,
        stop,
        &mut gga,
        &mut on_frame,
    ) {
        Ok(end) | Err(end) => end,
    }
}

fn session<S: Read + Write>(
    stream: &mut S,
    caster: &Caster,
    login: Option<&Credentials>,
    settings: &SessionSettings,
    stop: &AtomicBool,
    gga: &mut dyn FnMut() -> Option<String>,
    on_frame: &mut dyn FnMut(Frame),
) -> Result<SessionEnd, SessionEnd> {
    let first_gga = settings.gga_interval.and_then(|_| gga());
    send(stream, &caster.request(login, first_gga.as_deref()))?;

    // The reply's head.
    let mut buf = [0u8; 4096];
    let mut head = Vec::new();
    let mut heard = Instant::now();
    let (reply, body_start) = loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(SessionEnd::Stopped);
        }
        match read_some(stream, &mut buf)? {
            Got::Bytes(n) => {
                head.extend_from_slice(&buf[..n]);
                heard = Instant::now();
                if let Some(found) =
                    parse_reply(&head).map_err(|e| SessionEnd::BadReply(e.to_string()))?
                {
                    break found;
                }
            }
            Got::Eof => return Ok(SessionEnd::Closed { frames: 0 }),
            Got::Nothing if heard.elapsed() >= settings.stall_timeout => {
                return Ok(SessionEnd::Stalled { frames: 0 })
            }
            Got::Nothing => {}
        }
    };
    let chunked = match reply {
        Reply::Stream { chunked } => chunked,
        Reply::Sourcetable => return Ok(SessionEnd::Sourcetable),
        Reply::Unauthorized => return Ok(SessionEnd::Unauthorized),
        Reply::Refused(line) => return Ok(SessionEnd::Refused(line)),
    };

    let mut dechunker = chunked.then(Dechunker::new);
    let mut framer = Framer::new();
    let mut frames = 0u64;
    let mut body = Vec::new();
    let mut take = |bytes: &[u8], frames: &mut u64| -> Result<(), SessionEnd> {
        match dechunker.as_mut() {
            Some(d) => {
                body.clear();
                d.feed(bytes, &mut body)
                    .map_err(|e| SessionEnd::BadReply(e.to_string()))?;
                framer.push(&body);
            }
            None => framer.push(bytes),
        }
        for frame in framer.by_ref() {
            *frames += 1;
            on_frame(frame);
        }
        Ok(())
    };
    take(&head[body_start..], &mut frames)?;

    // NTRIP 1 has no header for it, so the position goes on the stream; NTRIP 2 casters
    // read it there too.
    let mut gga_sent = None;
    let mut send_gga = |stream: &mut S, sent: &mut Option<Instant>| -> Result<(), SessionEnd> {
        let Some(every) = settings.gga_interval else {
            return Ok(());
        };
        if sent.is_some_and(|t: Instant| t.elapsed() < every) {
            return Ok(());
        }
        let line = if sent.is_none() && caster.version == Version::V1 {
            first_gga.clone().or_else(&mut *gga)
        } else if sent.is_none() && first_gga.is_some() {
            // NTRIP 2 already had it in the request.
            *sent = Some(Instant::now());
            return Ok(());
        } else {
            gga()
        };
        if let Some(line) = line {
            send(stream, &line)?;
            *sent = Some(Instant::now());
        }
        Ok(())
    };
    loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(SessionEnd::Stopped);
        }
        send_gga(stream, &mut gga_sent)?;
        match read_some(stream, &mut buf)? {
            Got::Bytes(n) => {
                heard = Instant::now();
                take(&buf[..n], &mut frames)?;
            }
            Got::Eof => return Ok(SessionEnd::Closed { frames }),
            Got::Nothing if heard.elapsed() >= settings.stall_timeout => {
                return Ok(SessionEnd::Stalled { frames })
            }
            Got::Nothing => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    /// A caster in memory: its reply is read, the client's writes are kept.
    struct Fake {
        reply: Cursor<Vec<u8>>,
        written: Vec<u8>,
    }

    impl Read for Fake {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            // A few bytes at a time, as a network would cut them.
            let n = buf.len().min(7);
            self.reply.read(&mut buf[..n])
        }
    }

    impl Write for Fake {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.written.extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    fn caster(version: Version) -> Caster {
        Caster {
            host: "localhost".into(),
            port: 2101,
            mountpoint: "TEST".into(),
            version,
        }
    }

    fn frames() -> Vec<Frame> {
        vec![
            Frame::wrap(&[0x3E, 0xD0, 1, 2]).expect("frame"),
            Frame::wrap(&[0x43, 0x50, 3]).expect("frame"),
        ]
    }

    fn run(version: Version, reply: Vec<u8>) -> (SessionEnd, Vec<Frame>, String) {
        let mut fake = Fake {
            reply: Cursor::new(reply),
            written: Vec::new(),
        };
        let mut got = Vec::new();
        let end = run_session(
            &mut fake,
            &caster(version),
            Some(&Credentials::new("u", "p")),
            &SessionSettings::default(),
            &AtomicBool::new(false),
            || Some("$GPGGA,x*00\r\n".to_string()),
            |f| got.push(f),
        );
        (
            end,
            got,
            String::from_utf8_lossy(&fake.written).into_owned(),
        )
    }

    #[test]
    fn ntrip_1_stream_with_noise() {
        let mut reply = b"ICY 200 OK\r\n".to_vec();
        reply.extend_from_slice(b"junk");
        frames()
            .iter()
            .for_each(|f| reply.extend_from_slice(f.bytes()));
        let (end, got, written) = run(Version::V1, reply);
        assert_eq!(end, SessionEnd::Closed { frames: 2 });
        assert_eq!(got, frames());
        assert!(written.starts_with("GET /TEST HTTP/1.0\r\n"));
        // The position follows the request on the stream.
        assert!(written.ends_with("\r\n\r\n$GPGGA,x*00\r\n"), "{written:?}");
    }

    #[test]
    fn ntrip_2_chunked() {
        let mut data = Vec::new();
        frames()
            .iter()
            .for_each(|f| data.extend_from_slice(f.bytes()));
        let (a, b) = data.split_at(5);
        let mut reply = b"HTTP/1.1 200 OK\r\nContent-Type: gnss/data\r\n\
                          Transfer-Encoding: chunked\r\n\r\n"
            .to_vec();
        for part in [a, b] {
            reply.extend_from_slice(format!("{:x}\r\n", part.len()).as_bytes());
            reply.extend_from_slice(part);
            reply.extend_from_slice(b"\r\n");
        }
        reply.extend_from_slice(b"0\r\n\r\n");
        let (end, got, written) = run(Version::V2, reply);
        assert_eq!(end, SessionEnd::Closed { frames: 2 });
        assert_eq!(got, frames());
        // In the request's header, not again on the stream right away.
        assert!(written.contains("Ntrip-GGA: $GPGGA,x*00\r\n"));
        assert!(written.ends_with("\r\n\r\n"));
    }

    #[test]
    fn refusals() {
        let (end, got, _) = run(Version::V2, b"HTTP/1.1 401 Unauthorized\r\n\r\n".to_vec());
        assert_eq!((end.clone(), got.len()), (SessionEnd::Unauthorized, 0));
        assert!(end.is_refusal());
        let (end, _, _) = run(Version::V1, b"SOURCETABLE 200 OK\r\nSTR;A;\r\n".to_vec());
        assert_eq!(end, SessionEnd::Sourcetable);
        let (end, _, _) = run(Version::V1, b"ERROR - Bad Password\r\n\r\n".to_vec());
        assert_eq!(end, SessionEnd::Refused("ERROR - Bad Password".into()));
        let (end, _, _) = run(Version::V1, Vec::new());
        assert_eq!(end, SessionEnd::Closed { frames: 0 });
        assert!(!end.is_refusal());
    }
}
