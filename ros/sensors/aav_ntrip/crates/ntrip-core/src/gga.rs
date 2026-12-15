//! The `$GPGGA` sentence (NMEA 0183) a client sends so the caster knows where the car is.
//!
//! A network caster (VRS) builds a virtual base station near that position; a caster with
//! many real stations picks the nearest. A single-station mountpoint ignores it.

/// The fix quality field: how good the position is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GgaQuality {
    /// A plain GPS fix.
    Gps,
    /// With differential corrections (SBAS or DGNSS).
    Differential,
    /// RTK, the ambiguities fixed: centimetres.
    RtkFixed,
    /// RTK, still converging: decimetres.
    RtkFloat,
}

impl GgaQuality {
    fn code(self) -> u8 {
        match self {
            Self::Gps => 1,
            Self::Differential => 2,
            Self::RtkFixed => 4,
            Self::RtkFloat => 5,
        }
    }
}

/// Seconds since midnight, UTC.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UtcSeconds(pub f64);

impl UtcSeconds {
    /// The UTC time of day from Unix time.
    pub fn from_unix(seconds: f64) -> Self {
        Self(seconds.rem_euclid(86_400.0))
    }
}

/// What goes in a GGA sentence. Degrees, metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gga {
    pub time: UtcSeconds,
    /// Degrees, north positive.
    pub latitude: f64,
    /// Degrees, east positive.
    pub longitude: f64,
    /// Metres. NavSatFix gives the height above the ellipsoid; casters only need it rough.
    pub altitude: f64,
    pub quality: GgaQuality,
    pub satellites: u8,
    pub hdop: f64,
}

/// The NMEA checksum: XOR of every byte between `$` and `*`.
pub fn checksum(body: &str) -> u8 {
    body.bytes().fold(0, |c, b| c ^ b)
}

fn angle(degrees: f64, width: usize) -> String {
    // ddmm.mmmmm (latitude) or dddmm.mmmmm (longitude), minutes to 1e-5 (about 2 cm).
    let a = degrees.abs();
    let mut whole = a.trunc();
    let mut minutes = ((a - whole) * 60.0 * 1e5).round() / 1e5;
    if minutes >= 60.0 {
        whole += 1.0;
        minutes -= 60.0;
    }
    format!("{:0width$}{:08.5}", whole as u32, minutes)
}

impl Gga {
    /// The sentence, `$GPGGA,...*CS\r\n`. `None` for a position that isn't one (NaN,
    /// out of range).
    pub fn sentence(&self) -> Option<String> {
        let ok = self.latitude.abs() <= 90.0
            && self.longitude.abs() <= 180.0
            && self.altitude.is_finite()
            && self.time.0.is_finite();
        if !ok {
            return None;
        }
        // Rounded to hundredths before splitting, so 59.999 s never prints as "60.00".
        let centis = (self.time.0 * 100.0).round() as u64 % 8_640_000;
        let (h, m, s) = (centis / 360_000, centis / 6000 % 60, centis % 6000);
        let body = format!(
            "GPGGA,{h:02}{m:02}{:02}.{:02},{},{},{},{},{},{:02},{:.1},{:.1},M,0.0,M,,",
            s / 100,
            s % 100,
            angle(self.latitude, 2),
            if self.latitude < 0.0 { 'S' } else { 'N' },
            angle(self.longitude, 3),
            if self.longitude < 0.0 { 'W' } else { 'E' },
            self.quality.code(),
            self.satellites,
            self.hdop,
            self.altitude,
        );
        Some(format!("${body}*{:02X}\r\n", checksum(&body)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksum_of_a_known_sentence() {
        // A widely quoted GGA example and its checksum.
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
        assert_eq!(checksum(body), 0x47);
    }

    #[test]
    fn carleton() {
        let g = Gga {
            time: UtcSeconds(12.0 * 3600.0 + 34.0 * 60.0 + 56.789),
            latitude: 45.386_7,
            longitude: -75.696_1,
            altitude: 63.25,
            quality: GgaQuality::Gps,
            satellites: 12,
            hdop: 0.9,
        };
        let s = g.sentence().expect("a position");
        let body = "GPGGA,123456.79,4523.20200,N,07541.76600,W,1,12,0.9,63.2,M,0.0,M,,";
        assert_eq!(s, format!("${body}*{:02X}\r\n", checksum(body)));
    }

    #[test]
    fn edges() {
        let g = Gga {
            time: UtcSeconds::from_unix(86_399.999),
            latitude: -0.999_999_999,
            longitude: 179.999_999_999,
            altitude: 0.0,
            quality: GgaQuality::RtkFixed,
            satellites: 7,
            hdop: 1.0,
        };
        let s = g.sentence().expect("a position");
        assert!(
            s.starts_with("$GPGGA,000000.00,0100.00000,S,18000.00000,E,4,07,"),
            "{s}"
        );
        assert!(Gga {
            latitude: f64::NAN,
            ..g
        }
        .sentence()
        .is_none());
        assert!(Gga {
            longitude: 181.0,
            ..g
        }
        .sentence()
        .is_none());
    }
}
