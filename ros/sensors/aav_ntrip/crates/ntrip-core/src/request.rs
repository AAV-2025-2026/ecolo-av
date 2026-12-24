//! The request a client sends a caster: NTRIP 1 or NTRIP 2.
//!
//! | | NTRIP 1 (2004) | NTRIP 2 (RTCM 10410.1, 2009) |
//! |---|---|---|
//! | line | `GET /MOUNT HTTP/1.0` | `GET /MOUNT HTTP/1.1` |
//! | headers | `User-Agent: NTRIP ...` | `Host`, `Ntrip-Version: Ntrip/2.0`, `User-Agent` |
//! | reply | `ICY 200 OK`, then the data | `HTTP/1.1 200 OK`, headers, data (maybe chunked) |
//! | position | `$GPGGA` lines on the stream | `$GPGGA` lines on the stream, or `Ntrip-GGA` |

use crate::base64;
use crate::credentials::Credentials;

/// The User-Agent: NTRIP 1 casters want it to start with `NTRIP`.
pub const USER_AGENT: &str = "NTRIP aav_ntrip/0.1";

/// Which NTRIP the caster speaks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Version {
    /// NTRIP 1.0: plain `HTTP/1.0`, the reply `ICY 200 OK`. Every caster speaks it.
    V1,
    /// NTRIP 2.0: real HTTP/1.1, perhaps chunked.
    #[default]
    V2,
}

impl std::str::FromStr for Version {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, String> {
        match s.trim() {
            "1" | "1.0" | "v1" => Ok(Self::V1),
            "2" | "2.0" | "v2" => Ok(Self::V2),
            other => Err(format!("ntrip version {other:?}: 1 or 2")),
        }
    }
}

/// Where the corrections come from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Caster {
    pub host: String,
    pub port: u16,
    /// The base station, or the virtual one (VRS) the caster makes near the car.
    pub mountpoint: String,
    pub version: Version,
}

impl Caster {
    /// The request, ready to write: request line, headers, blank line.
    /// `gga` (NTRIP 2 only) goes in an `Ntrip-GGA` header, for casters that pick a base
    /// station before the stream starts.
    pub fn request(&self, login: Option<&Credentials>, gga: Option<&str>) -> String {
        let mount = self.mountpoint.trim_start_matches('/');
        let mut lines = Vec::new();
        match self.version {
            Version::V1 => {
                lines.push(format!("GET /{mount} HTTP/1.0"));
                lines.push(format!("User-Agent: {USER_AGENT}"));
            }
            Version::V2 => {
                lines.push(format!("GET /{mount} HTTP/1.1"));
                lines.push(format!("Host: {}:{}", self.host, self.port));
                lines.push("Ntrip-Version: Ntrip/2.0".to_string());
                lines.push(format!("User-Agent: {USER_AGENT}"));
                lines.push("Connection: close".to_string());
            }
        }
        if let Some(login) = login {
            let pair = format!("{}:{}", login.user(), login.password());
            lines.push(format!(
                "Authorization: Basic {}",
                base64::encode(pair.as_bytes())
            ));
        }
        if let (Version::V2, Some(gga)) = (self.version, gga) {
            lines.push(format!("Ntrip-GGA: {}", gga.trim_end()));
        }
        let mut text = lines.join("\r\n");
        text.push_str("\r\n\r\n");
        text
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn caster(version: Version) -> Caster {
        Caster {
            host: "caster.example".into(),
            port: 2101,
            mountpoint: "/BASE1".into(),
            version,
        }
    }

    #[test]
    fn ntrip_1_request() {
        let login = Credentials::new("Aladdin", "open sesame");
        assert_eq!(
            caster(Version::V1).request(Some(&login), Some("$GPGGA,ignored*00")),
            "GET /BASE1 HTTP/1.0\r\nUser-Agent: NTRIP aav_ntrip/0.1\r\n\
             Authorization: Basic QWxhZGRpbjpvcGVuIHNlc2FtZQ==\r\n\r\n"
        );
    }

    #[test]
    fn ntrip_2_request() {
        assert_eq!(
            caster(Version::V2).request(None, Some("$GPGGA,1*00\r\n")),
            "GET /BASE1 HTTP/1.1\r\nHost: caster.example:2101\r\nNtrip-Version: Ntrip/2.0\r\n\
             User-Agent: NTRIP aav_ntrip/0.1\r\nConnection: close\r\n\
             Ntrip-GGA: $GPGGA,1*00\r\n\r\n"
        );
    }

    #[test]
    fn versions_by_name() {
        assert_eq!("1".parse(), Ok(Version::V1));
        assert_eq!("2.0".parse(), Ok(Version::V2));
        assert!("3".parse::<Version>().is_err());
    }
}
