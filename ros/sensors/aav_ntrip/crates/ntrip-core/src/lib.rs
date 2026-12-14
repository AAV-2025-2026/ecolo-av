//! An NTRIP client's logic, without ROS: RTK corrections from a caster on the internet.
//!
//! NTRIP ("Networked Transport of RTCM via Internet Protocol") is HTTP with a twist: the
//! client asks a caster for a mountpoint (one base station, or a virtual one near the
//! car), and the caster answers with an endless stream of RTCM 3 frames. A GPS receiver
//! that can do RTK mixes those frames with its own measurements and gets centimetres.
//!
//! | Module | Does |
//! |---|---|
//! | [`request`] | the request: NTRIP 1 (`HTTP/1.0`) or NTRIP 2 (`HTTP/1.1`), Basic login |
//! | [`reply`] | the caster's first lines: `ICY 200 OK`, `HTTP/1.1 200 OK`, a sourcetable, 401 |
//! | [`chunked`] | NTRIP 2's chunked transfer encoding, undone byte by byte |
//! | [`rtcm`] | RTCM 3 frames out of a byte stream, each checked with its CRC-24Q |
//! | [`gga`] | the `$GPGGA` line that tells a caster where the car is |
//! | [`backoff`] | how long to wait before the next try |
//! | [`credentials`] | the login, from environment variables or an untracked file |
//! | [`session`] | one connection, start to end, over any `Read + Write` |
//! | [`client`] | connect, run a session, wait, again, until told to stop |
//!
//! Nothing here logs the password: [`credentials::Credentials`]'s `Debug` hides it.

pub mod backoff;
pub mod base64;
pub mod chunked;
pub mod client;
pub mod credentials;
pub mod gga;
pub mod reply;
pub mod request;
pub mod rtcm;
pub mod session;

pub use backoff::Backoff;
pub use client::{run, ClientEvent, ClientSettings};
pub use credentials::{Credentials, CredentialsError};
pub use gga::{Gga, GgaQuality};
pub use reply::{parse_reply, Reply, ReplyError};
pub use request::{Caster, Version};
pub use rtcm::{crc24q, Frame, Framer};
pub use session::{SessionEnd, SessionSettings};
