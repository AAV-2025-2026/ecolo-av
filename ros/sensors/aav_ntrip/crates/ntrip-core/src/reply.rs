//! The caster's reply: does the stream start, and if not, why.
//!
//! | First line | Means |
//! |---|---|
//! | `ICY 200 OK` | NTRIP 1: the data follows at once |
//! | `HTTP/1.x 200 OK` + `Content-Type: gnss/data` | NTRIP 2: the data follows the headers |
//! | `SOURCETABLE 200 OK`, or 200 with `gnss/sourcetable` | no such mountpoint: the caster's list instead |
//! | `... 401 ...` | the login was refused |
//! | anything else | an error, said in its first line |

/// What the caster said.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Reply {
    /// Corrections follow. `chunked`: NTRIP 2's `Transfer-Encoding: chunked`.
    Stream { chunked: bool },
    /// The mountpoint isn't there: the caster sent its list of mountpoints.
    Sourcetable,
    /// 401: the user or the password is wrong, or the account has no access.
    Unauthorized,
    /// Any other answer: its first line.
    Refused(String),
}

/// A reply that can't be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ReplyError {
    /// The headers grew past [`MAX_HEAD`] bytes without ending.
    TooLong,
}

impl std::fmt::Display for ReplyError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::TooLong => write!(f, "the caster's reply headers never ended"),
        }
    }
}

impl std::error::Error for ReplyError {}

/// The longest head we wait for.
pub const MAX_HEAD: usize = 8192;

fn find(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|w| w == needle)
}

/// Reads the reply at the start of `buf`. `Ok(None)`: not all of it has come yet.
/// `Ok(Some((reply, n)))`: the reply, and where the body starts (`buf[n..]`).
///
/// # Errors
///
/// [`ReplyError::TooLong`] when the reply is longer than we accept.
pub fn parse_reply(buf: &[u8]) -> Result<Option<(Reply, usize)>, ReplyError> {
    let Some(line_end) = find(buf, b"\r\n") else {
        return if buf.len() > MAX_HEAD {
            Err(ReplyError::TooLong)
        } else {
            Ok(None)
        };
    };
    let line = String::from_utf8_lossy(&buf[..line_end]).trim().to_string();
    // NTRIP 1: the data starts on the next line. Anything else a caster puts there is
    // skipped by the RTCM framer, which only keeps frames whose CRC checks.
    if line.starts_with("ICY 200") {
        return Ok(Some((Reply::Stream { chunked: false }, line_end + 2)));
    }
    if line.starts_with("SOURCETABLE 200") {
        return Ok(Some((Reply::Sourcetable, line_end + 2)));
    }
    let Some(head_end) = find(buf, b"\r\n\r\n") else {
        return if buf.len() > MAX_HEAD {
            Err(ReplyError::TooLong)
        } else {
            Ok(None)
        };
    };
    let body = head_end + 4;
    let status = line.split_whitespace().nth(1).unwrap_or("");
    if !line.starts_with("HTTP/") {
        return Ok(Some((Reply::Refused(line), body)));
    }
    // No headers at all: the blank line is the status line's own end.
    let headers = buf.get(line_end + 2..head_end).unwrap_or_default();
    let headers = String::from_utf8_lossy(headers).to_ascii_lowercase();
    let header = |name: &str| {
        headers.lines().find_map(|h| {
            let (key, value) = h.split_once(':')?;
            (key.trim() == name).then(|| value.trim().to_string())
        })
    };
    let reply = match status {
        "200" if header("content-type").is_some_and(|t| t.contains("sourcetable")) => {
            Reply::Sourcetable
        }
        "200" => Reply::Stream {
            chunked: header("transfer-encoding").is_some_and(|t| t.contains("chunked")),
        },
        "401" => Reply::Unauthorized,
        _ => Reply::Refused(line),
    };
    Ok(Some((reply, body)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ntrip_1_ok() {
        let buf = b"ICY 200 OK\r\n\xD3\x00";
        assert_eq!(
            parse_reply(buf),
            Ok(Some((Reply::Stream { chunked: false }, 12)))
        );
    }

    #[test]
    fn ntrip_2_ok_chunked_and_not() {
        let buf = b"HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nContent-Type: gnss/data\r\n\
                    Transfer-Encoding: chunked\r\n\r\nAB";
        assert_eq!(
            parse_reply(buf),
            Ok(Some((Reply::Stream { chunked: true }, buf.len() - 2)))
        );
        let buf = b"HTTP/1.1 200 OK\r\nContent-Type: gnss/data\r\n\r\n";
        assert_eq!(
            parse_reply(buf),
            Ok(Some((Reply::Stream { chunked: false }, buf.len())))
        );
    }

    #[test]
    fn wrong_mountpoint_and_login() {
        assert_eq!(
            parse_reply(b"SOURCETABLE 200 OK\r\nSTR;...").map(|r| r.map(|(r, _)| r)),
            Ok(Some(Reply::Sourcetable))
        );
        let v2 = b"HTTP/1.1 200 OK\r\nContent-Type: gnss/sourcetable\r\n\r\nSTR;";
        assert_eq!(
            parse_reply(v2).map(|r| r.map(|(r, _)| r)),
            Ok(Some(Reply::Sourcetable))
        );
        let no = b"HTTP/1.0 401 Unauthorized\r\nWWW-Authenticate: Basic\r\n\r\n";
        assert_eq!(
            parse_reply(no).map(|r| r.map(|(r, _)| r)),
            Ok(Some(Reply::Unauthorized))
        );
        let busy = b"HTTP/1.1 503 Service Unavailable\r\n\r\n";
        assert_eq!(
            parse_reply(busy).map(|r| r.map(|(r, _)| r)),
            Ok(Some(Reply::Refused(
                "HTTP/1.1 503 Service Unavailable".into()
            )))
        );
    }

    #[test]
    fn waits_for_the_whole_head() {
        assert_eq!(parse_reply(b""), Ok(None));
        assert_eq!(parse_reply(b"ICY 20"), Ok(None));
        assert_eq!(
            parse_reply(b"HTTP/1.1 200 OK\r\nContent-Type: gn"),
            Ok(None)
        );
        assert_eq!(parse_reply(&[b'x'; MAX_HEAD + 1]), Err(ReplyError::TooLong));
    }
}
